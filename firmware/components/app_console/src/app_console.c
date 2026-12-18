#include "app_console.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "base_controller.h"
#include "esp_console.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "net.h"
#include "robot_hal.h"
#include "ros_bridge.h"
#include "sdkconfig.h"

static const char *TAG = "console";

static const char *link_name(void)
{
    ros_bridge_stats_t rs;
    ros_bridge_get_stats(&rs);
    return ros_link_state_name(rs.state);
}

static int cmd_status(int argc, char **argv)
{
    base_status_t s;
    base_controller_get_status(&s);
    ros_bridge_stats_t rs;
    ros_bridge_get_stats(&rs);
    char ip[16], agent[40];
    uint16_t port;
    net_get_ip(ip, sizeof(ip));
    net_get_agent(agent, sizeof(agent), &port);

    printf("state      %s  faults=0x%02lx  backend=%s  uptime=%lus\n", safety_state_name(s.state),
           (unsigned long)s.faults, s.backend, (unsigned long)(s.uptime_ms / 1000));
    printf("pose       x=%.3f m  y=%.3f m  th=%.1f deg  dist=%.2f m\n", s.x, s.y, s.theta * 180.0 / M_PI, s.distance);
    printf("twist      v=%.3f m/s  w=%.3f rad/s   cmd v=%.3f w=%.3f (age %lu ms%s)\n", s.v, s.w, s.cmd_v, s.cmd_w,
           (unsigned long)s.cmd_age_ms, s.cmd_limited ? ", limited" : "");
    printf("wheels     L ref=%6.2f est=%6.2f rad/s u=%5.2f V | R ref=%6.2f est=%6.2f rad/s u=%5.2f V\n",
           s.wheel_ref[0], s.wheel_vel[0], s.wheel_volt[0], s.wheel_ref[1], s.wheel_vel[1], s.wheel_volt[1]);
    printf("loop       %lu cycles  period %ld..%ld us  jitter %.2f us rms  exec avg %.1f / max %lu us\n",
           (unsigned long)s.cycles, (long)s.period_min_us, (long)s.period_max_us, s.jitter_rms_us, s.exec_avg_us,
           (unsigned long)s.exec_max_us);
    printf("           overruns=%lu  missed=%lu  cmds=%lu rejected=%lu  timer ISR on core %d\n", (unsigned long)s.overruns,
           (unsigned long)s.missed, (unsigned long)s.cmd_count, (unsigned long)s.cmd_rejected, s.timer_isr_core);
    printf("network    wifi=%s ssid=\"%s\" ip=%s rssi=%d dBm reconnects=%lu\n",
           net_is_connected() ? "up" : "down", net_get_ssid(), ip, net_get_rssi(),
           (unsigned long)net_disconnect_count());
    printf("ros        %s  agent=%s:%u  sessions=%lu  cmd_vel msgs=%lu  pub errors=%lu  clock %s\n",
           link_name(), agent, port, (unsigned long)rs.sessions, (unsigned long)rs.cmd_msgs,
           (unsigned long)rs.publish_errors, rs.time_synced ? "synced" : "unsynced");
    printf("link       agent rtt %lu ms (max %lu ms this session), quick pings missed %lu of %lu, "
           "slow-link probes %lu (%lu missed), setup retries %lu\n",
           (unsigned long)rs.rtt_last_ms, (unsigned long)rs.rtt_max_ms, (unsigned long)rs.ping_fails,
           (unsigned long)rs.pings, (unsigned long)rs.probes, (unsigned long)rs.probe_fails,
           (unsigned long)rs.create_retries);
    printf("memory     free heap %lu B, min ever %lu B\n", (unsigned long)esp_get_free_heap_size(),
           (unsigned long)esp_get_minimum_free_heap_size());
    return 0;
}

/*
 * Saving settings writes flash, and a flash write on core 0 stalls core 1
 * (the control loop) for up to ~1 ms. Only allow it while stationary.
 */
static bool stationary_or_refuse(void)
{
    base_status_t s;
    base_controller_get_status(&s);
    if (s.state == SAFETY_ACTIVE || s.state == SAFETY_STOPPING) {
        printf("refused: robot is moving (settings are saved to flash, which pauses the control loop)\n");
        return false;
    }
    return true;
}

static int cmd_wifi(int argc, char **argv)
{
    if (argc == 1) {
        net_print_credentials_check();
        return 0;
    }
    if (argc > 3) {
        printf("usage: wifi <ssid> [password] | wifi --ssid <ssid>   (quote values containing spaces)\n");
        return 1;
    }
    if (!stationary_or_refuse()) {
        return 1;
    }
    if (argc == 3 && strcmp(argv[1], "--ssid") == 0) {
        const esp_err_t e = net_set_ssid_keep_password(argv[2]);
        printf("%s\n", e == ESP_OK ? "OK" : esp_err_to_name(e));
        return e == ESP_OK ? 0 : 1;
    }
    /* The password is never printed or logged. */
    const esp_err_t err = net_set_wifi(argv[1], argc == 3 ? argv[2] : "");
    if (err == ESP_ERR_INVALID_ARG) {
        printf("rejected: SSID must be 1-32 bytes, password empty or 8-63 characters\n");
    } else {
        printf("%s\n", err == ESP_OK ? "OK" : esp_err_to_name(err));
    }
    return err == ESP_OK ? 0 : 1;
}

static int cmd_agent(int argc, char **argv)
{
    if (argc < 2 || argc > 3) {
        char ip[40];
        uint16_t port;
        net_get_agent(ip, sizeof(ip), &port);
        printf("agent %s:%u\nusage: agent <ip> [port]\n", ip, port);
        return argc == 1 ? 0 : 1;
    }
    if (!stationary_or_refuse()) {
        return 1;
    }
    const long port = argc == 3 ? strtol(argv[2], NULL, 10) : CONFIG_NET_DEFAULT_AGENT_PORT;
    if (port <= 0 || port > 65535) {
        printf("bad port\n");
        return 1;
    }
    const esp_err_t err = net_set_agent(argv[1], (uint16_t)port);
    printf("%s\n", err == ESP_OK ? "OK" : esp_err_to_name(err));
    return err == ESP_OK ? 0 : 1;
}

/* Re-send a command at 20 Hz for `ms` (well inside the command timeout). */
static void hold_cmd(float v, float w, uint32_t ms)
{
    const TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(ms);
    while ((int32_t)(end - xTaskGetTickCount()) > 0) {
        base_controller_set_cmd(v, w);
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

static int cmd_drive(int argc, char **argv)
{
    if (argc < 3) {
        printf("usage: drive <v m/s> <w rad/s> [seconds=2]\n");
        return 1;
    }
    const float v = strtof(argv[1], NULL), w = strtof(argv[2], NULL);
    const float secs = argc > 3 ? strtof(argv[3], NULL) : 2.0f;
    if (!(secs > 0.0f && secs <= 60.0f)) {
        printf("seconds must be in (0, 60]\n");
        return 1;
    }
    hold_cmd(v, w, (uint32_t)(secs * 1000.0f));
    printf("done (robot stops after the %d ms command timeout)\n", CONFIG_BASE_CMD_TIMEOUT_MS);
    return 0;
}

static int cmd_estop(int argc, char **argv)
{
    if (argc != 2 || (strcmp(argv[1], "on") && strcmp(argv[1], "off"))) {
        printf("usage: estop on|off\n");
        return 1;
    }
    base_controller_set_estop(strcmp(argv[1], "on") == 0);
    return 0;
}

static int cmd_gains(int argc, char **argv)
{
    base_gains_t g;
    base_controller_get_gains(&g);
    if (argc == 4) {
        g.kp = strtof(argv[1], NULL);
        g.ki = strtof(argv[2], NULL);
        g.kd = strtof(argv[3], NULL);
        base_controller_set_gains(&g);
    } else if (argc != 1) {
        printf("usage: gains [kp ki kd]\n");
        return 1;
    }
    printf("kp=%.3f ki=%.3f kd=%.4f\n", g.kp, g.ki, g.kd);
    return 0;
}

static int cmd_load(int argc, char **argv)
{
    if (argc != 3) {
        printf("usage: load <left N*m> <right N*m>   (simulation disturbance)\n");
        return 1;
    }
    robot_hal_sim_set_load(strtof(argv[1], NULL), strtof(argv[2], NULL));
    return 0;
}

/*
 * Step response: command both wheels to `rad_s` from rest and record the
 * control loop at 1 kHz. Prints CSV between #TRACE_BEGIN/#TRACE_END markers,
 * parsed by tools/step_plot.py.
 */
static int cmd_step(int argc, char **argv)
{
    if (argc < 2) {
        printf("usage: step <wheel rad/s> [ms=600]\n");
        return 1;
    }
    const float target = strtof(argv[1], NULL);
    long ms = argc > 2 ? strtol(argv[2], NULL, 10) : 600;
    if (ms < 50 || ms > 1500) {
        printf("ms must be 50..1500\n");
        return 1;
    }
    base_status_t s;
    base_controller_get_status(&s);
    if (fabsf(s.wheel_vel[0]) > 0.3f || fabsf(s.wheel_vel[1]) > 0.3f) {
        printf("robot must be at rest\n");
        return 1;
    }
    const esp_err_t err = base_controller_trace_start((size_t)ms, 1);
    if (err != ESP_OK) {
        printf("trace: %s\n", esp_err_to_name(err));
        return 1;
    }
    const float v = target * CONFIG_BASE_WHEEL_RADIUS_UM * 1e-6f;
    hold_cmd(v, 0.0f, (uint32_t)ms + 50);

    const trace_sample_t *buf;
    size_t n;
    while (!base_controller_trace_done(&buf, &n)) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    printf("#TRACE_BEGIN target=%.3f\n", target);
    printf("t_ms,ref_l,vel_l,volt_l,ref_r,vel_r,volt_r\n");
    const float t0 = n ? buf[0].t_ms : 0.0f;
    for (size_t i = 0; i < n; i++) {
        const trace_sample_t *t = &buf[i];
        printf("%.0f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", t->t_ms - t0, t->ref[0], t->vel[0], t->volt[0], t->ref[1],
               t->vel[1], t->volt[1]);
    }
    printf("#TRACE_END\n");
    base_controller_trace_free();
    return 0;
}

static int cmd_reset(int argc, char **argv)
{
    if (argc != 2) {
        printf("usage: reset odom|stats|fault\n");
        return 1;
    }
    if (!strcmp(argv[1], "odom")) {
        base_controller_reset_odom();
    } else if (!strcmp(argv[1], "stats")) {
        base_controller_reset_stats();
    } else if (!strcmp(argv[1], "fault")) {
        base_controller_clear_fault();
    } else {
        printf("unknown: %s\n", argv[1]);
        return 1;
    }
    return 0;
}

static int cmd_scan(int argc, char **argv)
{
    return net_scan_print();
}

static int cmd_reboot(int argc, char **argv)
{
    esp_restart();
    return 0;
}

esp_err_t app_console_start(void)
{
    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_cfg = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_cfg.prompt = "diffbot>";
    repl_cfg.max_cmdline_length = 160;
    repl_cfg.task_stack_size = 6144;
    repl_cfg.task_core_id = 0; /* core 1 belongs to the control loop */
    const esp_console_dev_uart_config_t uart_cfg = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&uart_cfg, &repl_cfg, &repl));

    const esp_console_cmd_t cmds[] = {
        {.command = "status", .help = "Show robot, real-time, network and ROS status", .func = cmd_status},
        {.command = "wifi", .help = "Store Wi-Fi credentials in flash and connect", .hint = "[<ssid> [password] | --ssid <ssid>]", .func = cmd_wifi},
        {.command = "agent", .help = "Show/set the micro-ROS agent address", .hint = "[<ip> [port]]", .func = cmd_agent},
        {.command = "drive", .help = "Drive without ROS for a while", .hint = "<v> <w> [seconds]", .func = cmd_drive},
        {.command = "step", .help = "Record a wheel-speed step response as CSV", .hint = "<rad/s> [ms]", .func = cmd_step},
        {.command = "estop", .help = "Assert/release the e-stop (BOOT button toggles too)", .hint = "on|off", .func = cmd_estop},
        {.command = "gains", .help = "Show/set wheel PID gains live", .hint = "[kp ki kd]", .func = cmd_gains},
        {.command = "load", .help = "Apply a load torque to the simulated wheels", .hint = "<left> <right>", .func = cmd_load},
        {.command = "reset", .help = "Reset odometry, timing stats, or clear a fault", .hint = "odom|stats|fault", .func = cmd_reset},
        {.command = "scan", .help = "List the Wi-Fi networks the robot can hear", .func = cmd_scan},
        {.command = "reboot", .help = "Restart the ESP32", .func = cmd_reboot},
    };
    for (size_t i = 0; i < sizeof(cmds) / sizeof(cmds[0]); i++) {
        ESP_ERROR_CHECK(esp_console_cmd_register(&cmds[i]));
    }
    ESP_ERROR_CHECK(esp_console_register_help_command());
    ESP_LOGI(TAG, "console ready, type 'help'");
    return esp_console_start_repl(repl);
}
