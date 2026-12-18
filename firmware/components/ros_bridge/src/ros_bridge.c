#include "ros_bridge.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "base_controller.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "net.h"
#include "sdkconfig.h"

#include <diagnostic_msgs/msg/diagnostic_array.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/joint_state.h>
#include <std_msgs/msg/bool.h>
#include <tf2_msgs/msg/tf_message.h>

static const char *TAG = "ros";

#define CHECK_RC(expr)                                                                 \
    do {                                                                               \
        rcl_ret_t _rc = (expr);                                                        \
        if (_rc != RCL_RET_OK) {                                                       \
            ESP_LOGE(TAG, "%s failed: %d (line %d)", #expr, (int)_rc, __LINE__);       \
            rcl_reset_error();                                                         \
            return false;                                                              \
        }                                                                              \
    } while (0)

/*
 * Entity creation over a lossy link. Each create is a reliable request/reply
 * with a timeout; one burst of lost packets used to fail the step, and the
 * whole session (node, every publisher and subscriber) was thrown away and
 * rebuilt from scratch, which failed again at some other step. Instead:
 * give each step time for the reliable stream to retransmit, and retry a
 * failed step in the same session. rclc zero-initialises the entity before
 * each attempt, and an entity the agent did create (reply lost) is cleaned
 * up with the session.
 */
#define ENTITY_CREATION_TIMEOUT_MS 3000
#define ENTITY_CREATION_ATTEMPTS 3
#define CREATE_RC(expr)                                                                \
    do {                                                                               \
        rcl_ret_t _rc = RCL_RET_ERROR;                                                 \
        for (int _try = 1; _try <= ENTITY_CREATION_ATTEMPTS; _try++) {                 \
            _rc = (expr);                                                              \
            if (_rc == RCL_RET_OK) {                                                   \
                break;                                                                 \
            }                                                                          \
            rcl_reset_error();                                                         \
            s_stats.create_retries++;                                                  \
            ESP_LOGW(TAG, "line %d: attempt %d/%d failed (%d)", __LINE__, _try,        \
                     ENTITY_CREATION_ATTEMPTS, (int)_rc);                              \
        }                                                                              \
        if (_rc != RCL_RET_OK) {                                                       \
            ESP_LOGE(TAG, "%s failed: %d (line %d)", #expr, (int)_rc, __LINE__);       \
            return false;                                                              \
        }                                                                              \
    } while (0)

/* ---- entities ------------------------------------------------------------ */
static rcl_allocator_t s_alloc;
static rclc_support_t s_support;
static rcl_node_t s_node;
static rcl_publisher_t s_pub_odom, s_pub_tf, s_pub_joints, s_pub_diag;
static rcl_subscription_t s_sub_cmd, s_sub_estop;
static rcl_timer_t s_timer_fast, s_timer_diag;
static rclc_executor_t s_exec;

/* ---- messages (statically backed: no heap use after start) ---------------- */
static nav_msgs__msg__Odometry s_odom;
static geometry_msgs__msg__TransformStamped s_tf_item;
static tf2_msgs__msg__TFMessage s_tf;
static sensor_msgs__msg__JointState s_joints;
static rosidl_runtime_c__String s_joint_names[2];
static double s_joint_pos[2], s_joint_vel[2], s_joint_eff[2];
static geometry_msgs__msg__Twist s_cmd_in;
static std_msgs__msg__Bool s_estop_in;

#define DIAG_KV 16
#define DIAG_VAL_LEN 24
static diagnostic_msgs__msg__DiagnosticArray s_diag;
static diagnostic_msgs__msg__DiagnosticStatus s_diag_status;
static diagnostic_msgs__msg__KeyValue s_kv[DIAG_KV];
static char s_kv_val[DIAG_KV][DIAG_VAL_LEN];
static char s_diag_msg[48];

static ros_bridge_stats_t s_stats;
static int64_t s_last_sync_ms;

/* ---- helpers ------------------------------------------------------------- */

static void set_str(rosidl_runtime_c__String *s, const char *text)
{
    /* Points at static storage; never passed to *__fini. */
    s->data = (char *)text;
    s->size = strlen(text);
    s->capacity = s->size + 1;
}

static void stamp(builtin_interfaces__msg__Time *t)
{
    const int64_t ns = rmw_uros_epoch_nanos();
    t->sec = (int32_t)(ns / 1000000000LL);
    t->nanosec = (uint32_t)(ns % 1000000000LL);
}

static void init_messages(void)
{
    /* Odometry */
    set_str(&s_odom.header.frame_id, "odom");
    set_str(&s_odom.child_frame_id, "base_link");
    /* Diagonal covariances (x, y, z, roll, pitch, yaw). Planar robot: z/roll/pitch unobserved. */
    const double pose_cov[6] = {1e-3, 1e-3, 1e6, 1e6, 1e6, 1e-2};
    const double twist_cov[6] = {1e-4, 1e-4, 1e6, 1e6, 1e6, 1e-3};
    for (int i = 0; i < 6; i++) {
        s_odom.pose.covariance[i * 7] = pose_cov[i];
        s_odom.twist.covariance[i * 7] = twist_cov[i];
    }

    /* TF */
    set_str(&s_tf_item.header.frame_id, "odom");
    set_str(&s_tf_item.child_frame_id, "base_link");
    s_tf.transforms.data = &s_tf_item;
    s_tf.transforms.size = 1;
    s_tf.transforms.capacity = 1;

    /* Joint states */
    set_str(&s_joint_names[0], "left_wheel_joint");
    set_str(&s_joint_names[1], "right_wheel_joint");
    s_joints.name.data = s_joint_names;
    s_joints.name.size = s_joints.name.capacity = 2;
    s_joints.position.data = s_joint_pos;
    s_joints.position.size = s_joints.position.capacity = 2;
    s_joints.velocity.data = s_joint_vel;
    s_joints.velocity.size = s_joints.velocity.capacity = 2;
    s_joints.effort.data = s_joint_eff; /* used for applied voltage */
    s_joints.effort.size = s_joints.effort.capacity = 2;
    set_str(&s_joints.header.frame_id, "base_link");

    /* Diagnostics */
    static const char *keys[DIAG_KV] = {
        "state",          "faults",          "backend",        "loop_jitter_rms_us", "loop_period_max_us",
        "exec_avg_us",    "exec_max_us",     "overruns",       "missed_ticks",       "cmd_age_ms",
        "wifi_rssi_dbm",  "wifi_reconnects", "free_heap",      "uptime_s",           "agent_rtt_ms",
        "agent_ping_fails",
    };
    for (int i = 0; i < DIAG_KV; i++) {
        set_str(&s_kv[i].key, keys[i]);
        s_kv[i].value.data = s_kv_val[i];
        s_kv[i].value.capacity = DIAG_VAL_LEN;
        s_kv[i].value.size = 0;
    }
    s_diag_status.values.data = s_kv;
    s_diag_status.values.size = s_diag_status.values.capacity = DIAG_KV;
    set_str(&s_diag_status.name, "base_controller: drive base");
    set_str(&s_diag_status.hardware_id, "esp32-diffbot");
    s_diag_status.message.data = s_diag_msg;
    s_diag_status.message.capacity = sizeof(s_diag_msg);
    s_diag.status.data = &s_diag_status;
    s_diag.status.size = s_diag.status.capacity = 1;
}

/* Blocking reliable publish: an error means the agent never acknowledged it. */
static void publish(rcl_publisher_t *pub, const void *msg)
{
    if (rcl_publish(pub, msg, NULL) != RCL_RET_OK) {
        s_stats.publish_errors++;
        rcl_reset_error();
    }
}

/*
 * Non-blocking reliable publish (session timeout 0, see create_entities).
 * rmw_microros ANDs "queued" with "acknowledged within the timeout", so with a
 * zero timeout it reports RMW_RET_ERROR for every message that was sent but not
 * yet acked. That is not a failure; link loss is caught by the agent pings.
 */
static void publish_nowait(rcl_publisher_t *pub, const void *msg)
{
    (void)!rcl_publish(pub, msg, NULL);
    rcl_reset_error();
}

/* ---- callbacks (run in the micro-ROS task) ------------------------------- */

static void on_cmd_vel(const void *msg)
{
    const geometry_msgs__msg__Twist *t = msg;
    base_controller_set_cmd((float)t->linear.x, (float)t->angular.z);
    s_stats.cmd_msgs++;
}

static void on_estop(const void *msg)
{
    const std_msgs__msg__Bool *b = msg;
    base_controller_set_estop(b->data);
}

/* Start of the last telemetry tick: the gap until the next one is when a ping may run. */
static int64_t s_last_tick_us;

static void on_fast_timer(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)last_call_time;
    if (!timer) {
        return;
    }
    s_last_tick_us = esp_timer_get_time();
    base_status_t st;
    base_controller_get_status(&st);

    builtin_interfaces__msg__Time now;
    stamp(&now);
    const double qz = sin(st.theta * 0.5), qw = cos(st.theta * 0.5);

    s_odom.header.stamp = now;
    s_odom.pose.pose.position.x = st.x;
    s_odom.pose.pose.position.y = st.y;
    s_odom.pose.pose.orientation.z = qz;
    s_odom.pose.pose.orientation.w = qw;
    s_odom.twist.twist.linear.x = st.v;
    s_odom.twist.twist.angular.z = st.w;
    publish_nowait(&s_pub_odom, &s_odom);

    s_tf_item.header.stamp = now;
    s_tf_item.transform.translation.x = st.x;
    s_tf_item.transform.translation.y = st.y;
    s_tf_item.transform.rotation.z = qz;
    s_tf_item.transform.rotation.w = qw;
    publish_nowait(&s_pub_tf, &s_tf);

    s_joints.header.stamp = now;
    for (int i = 0; i < 2; i++) {
        s_joint_pos[i] = st.wheel_pos[i];
        s_joint_vel[i] = st.wheel_vel[i];
        s_joint_eff[i] = st.wheel_volt[i];
    }
    publish_nowait(&s_pub_joints, &s_joints);
}

static void kv(int i, const char *fmt, double v)
{
    s_kv[i].value.size = (size_t)snprintf(s_kv_val[i], DIAG_VAL_LEN, fmt, v);
}

static void on_diag_timer(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)last_call_time;
    if (!timer) {
        return;
    }
    base_status_t st;
    base_controller_get_status(&st);

    s_diag.header.stamp.sec = 0;
    stamp(&s_diag.header.stamp);
    if (st.state == SAFETY_FAULT) {
        s_diag_status.level = diagnostic_msgs__msg__DiagnosticStatus__ERROR;
    } else if (st.state == SAFETY_ESTOP || st.overruns > 0) {
        s_diag_status.level = diagnostic_msgs__msg__DiagnosticStatus__WARN;
    } else {
        s_diag_status.level = diagnostic_msgs__msg__DiagnosticStatus__OK;
    }
    s_diag_status.message.size = (size_t)snprintf(s_diag_msg, sizeof(s_diag_msg), "%s", safety_state_name(st.state));

    s_kv[0].value.size = (size_t)snprintf(s_kv_val[0], DIAG_VAL_LEN, "%s", safety_state_name(st.state));
    s_kv[1].value.size = (size_t)snprintf(s_kv_val[1], DIAG_VAL_LEN, "0x%02lx", (unsigned long)st.faults);
    s_kv[2].value.size = (size_t)snprintf(s_kv_val[2], DIAG_VAL_LEN, "%s", st.backend);
    kv(3, "%.2f", st.jitter_rms_us);
    kv(4, "%.0f", st.period_max_us);
    kv(5, "%.1f", st.exec_avg_us);
    kv(6, "%.0f", st.exec_max_us);
    kv(7, "%.0f", st.overruns);
    kv(8, "%.0f", st.missed);
    kv(9, "%.0f", st.cmd_age_ms);
    kv(10, "%.0f", net_get_rssi());
    kv(11, "%.0f", net_disconnect_count());
    kv(12, "%.0f", esp_get_free_heap_size());
    kv(13, "%.0f", st.uptime_ms / 1000.0);
    kv(14, "%.0f", (double)s_stats.rtt_last_ms);
    kv(15, "%.0f", (double)s_stats.ping_fails);
    publish(&s_pub_diag, &s_diag);

    /* Re-sync the clock every minute (ESP32 RTC drifts ~tens of ppm), or
     * every 5 s while the last attempt failed. */
    const int64_t now_ms = st.uptime_ms;
    if (now_ms - s_last_sync_ms > (s_stats.time_synced ? 60000 : 5000)) {
        s_stats.time_synced = rmw_uros_sync_session(200) == RMW_RET_OK;
        s_last_sync_ms = now_ms;
    }
}

/* ---- session lifecycle ----------------------------------------------------- */

static bool create_entities(rcl_init_options_t *init_options)
{
    CHECK_RC(rclc_support_init_with_options(&s_support, 0, NULL, init_options, &s_alloc));
    (void)rmw_uros_set_context_entity_creation_session_timeout(rcl_context_get_rmw_context(&s_support.context),
                                                               ENTITY_CREATION_TIMEOUT_MS);
    CREATE_RC(rclc_node_init_default(&s_node, "base_controller", "", &s_support));

    CREATE_RC(rclc_publisher_init_default(&s_pub_odom, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"));
    CREATE_RC(rclc_publisher_init_default(&s_pub_tf, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(tf2_msgs, msg, TFMessage), "/tf"));
    CREATE_RC(rclc_publisher_init_default(&s_pub_joints, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "joint_states"));
    CREATE_RC(rclc_publisher_init_default(&s_pub_diag, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(diagnostic_msgs, msg, DiagnosticArray), "/diagnostics"));

    /*
     * The telemetry topics stay RELIABLE so default-QoS subscribers (RViz,
     * robot_state_publisher, tf2 listeners) can match them, but a reliable
     * micro-ROS publish blocks until the agent acknowledges it (up to
     * RMW_UXRCE_PUBLISH_RELIABLE_TIMEOUT). Three blocking round trips per
     * tick over Wi-Fi capped /odom at ~6 Hz instead of 20 Hz. With a zero
     * session timeout, rcl_publish only queues into the reliable stream; acks
     * and retransmissions are handled by the executor's session runs.
     * These topics are published with publish_nowait().
     */
    (void)rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&s_pub_odom), 0);
    (void)rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&s_pub_tf), 0);
    (void)rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&s_pub_joints), 0);

    CREATE_RC(rclc_subscription_init_best_effort(&s_sub_cmd, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
    CREATE_RC(rclc_subscription_init_default(&s_sub_estop, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "estop"));

    CHECK_RC(rclc_timer_init_default2(&s_timer_fast, &s_support, RCL_MS_TO_NS(1000 / CONFIG_ROS_ODOM_RATE_HZ), on_fast_timer, true));
    CHECK_RC(rclc_timer_init_default2(&s_timer_diag, &s_support, RCL_MS_TO_NS(1000), on_diag_timer, true));

    s_exec = rclc_executor_get_zero_initialized_executor();
    CHECK_RC(rclc_executor_init(&s_exec, &s_support.context, 4, &s_alloc));
    CHECK_RC(rclc_executor_add_subscription(&s_exec, &s_sub_cmd, &s_cmd_in, on_cmd_vel, ON_NEW_DATA));
    CHECK_RC(rclc_executor_add_subscription(&s_exec, &s_sub_estop, &s_estop_in, on_estop, ON_NEW_DATA));
    CHECK_RC(rclc_executor_add_timer(&s_exec, &s_timer_fast));
    CHECK_RC(rclc_executor_add_timer(&s_exec, &s_timer_diag));

    /* Agent and ESP32 clocks: stamp messages in ROS (epoch) time. */
    s_stats.time_synced = rmw_uros_sync_session(1000) == RMW_RET_OK;
    s_last_sync_ms = 0;
    return true;
}

static void destroy_entities(void)
{
    rmw_context_t *rmw_ctx = rcl_context_get_rmw_context(&s_support.context);
    /* The agent is gone: don't wait for it to acknowledge each deletion. */
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_ctx, 0);

    /* Best-effort teardown: a dead session makes some of these fail, which is expected. */
    rcl_ret_t rc = RCL_RET_OK;
    rc |= rclc_executor_fini(&s_exec);
    rc |= rcl_timer_fini(&s_timer_fast);
    rc |= rcl_timer_fini(&s_timer_diag);
    rc |= rcl_subscription_fini(&s_sub_cmd, &s_node);
    rc |= rcl_subscription_fini(&s_sub_estop, &s_node);
    rc |= rcl_publisher_fini(&s_pub_odom, &s_node);
    rc |= rcl_publisher_fini(&s_pub_tf, &s_node);
    rc |= rcl_publisher_fini(&s_pub_joints, &s_node);
    rc |= rcl_publisher_fini(&s_pub_diag, &s_node);
    rc |= rcl_node_fini(&s_node);
    rc |= rclc_support_fini(&s_support);
    if (rc != RCL_RET_OK) {
        ESP_LOGD(TAG, "teardown reported errors (expected after a lost session)");
    }
    rcl_reset_error();
}

static bool agent_reachable(rcl_init_options_t *opts, int timeout_ms, int attempts)
{
    rmw_init_options_t *rmw_opts = rcl_init_options_get_rmw_init_options(opts);
    return rmw_uros_ping_agent_options(timeout_ms, (uint8_t)attempts, rmw_opts) == RMW_RET_OK;
}

static void ros_task(void *arg)
{
    s_alloc = rcl_get_default_allocator();
    init_messages();

    for (;;) {
        if (!net_is_connected()) {
            s_stats.state = ROS_LINK_NO_WIFI;
            net_wait_connected(1000);
            continue;
        }
        s_stats.state = ROS_LINK_WAITING_AGENT;

        char ip[40], port[8];
        uint16_t port_num;
        net_get_agent(ip, sizeof(ip), &port_num);
        snprintf(port, sizeof(port), "%u", port_num);

        rcl_init_options_t opts = rcl_get_zero_initialized_init_options();
        if (rcl_init_options_init(&opts, s_alloc) != RCL_RET_OK ||
            rmw_uros_options_set_udp_address(ip, port, rcl_init_options_get_rmw_init_options(&opts)) != RMW_RET_OK) {
            rcl_reset_error();
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        /* Random client key: a rebooted ESP32 gets a fresh session on the agent. */
        rmw_uros_options_set_client_key(esp_random(), rcl_init_options_get_rmw_init_options(&opts));

        if (!agent_reachable(&opts, 200, 1)) {
            (void)!rcl_init_options_fini(&opts); /* nothing to recover on failure */
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        ESP_LOGI(TAG, "agent %s:%s reachable, creating node", ip, port);
        const bool ok = create_entities(&opts);
        (void)!rcl_init_options_fini(&opts); /* nothing to recover on failure */
        if (!ok) {
            destroy_entities();
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        s_stats.state = ROS_LINK_CONNECTED;
        s_stats.sessions++;
        ESP_LOGI(TAG, "connected to ROS 2 (session %lu, clock %s)", (unsigned long)s_stats.sessions,
                 s_stats.time_synced ? "synced" : "NOT synced");

        /*
         * Link supervision. A ping blocks this task, so no executor timer can
         * fire while it waits. It used to wait up to 250 ms once a second, and
         * every timed-out ping cost the 20 Hz telemetry 5 ticks (/odom averaged
         * 17 Hz, with 250-300 ms holes in the robot's own stamps).
         *
         * Now a quick ping runs in the gap after a telemetry tick and gives up
         * before the next one is due (up to 40 ms at the default 20 Hz, less
         * whatever publishing the tick took), so it never delays a tick.
         *
         * On a mesh Wi-Fi link (ICMP median 25 ms, p90 75 ms) many quick pings
         * miss their window, and the misses come in bursts: only when nothing has answered for 2 s does the bridge send
         * full-length 250 ms probes, once a second. Those can cost ticks, but
         * only while the link is actually degraded.
         *
         * The session is declared lost only after 10 probes in a row go
         * unanswered (as robust as the old once-a-second 250 ms ping), with a
         * 30 s silence limit as a backstop. Tearing a
         * session down is the expensive part: rebuilding it takes ~20 reliable
         * request/reply round trips, and on a lossy link the rebuild itself kept
         * failing. Riding out the gap keeps the session; the reliable streams
         * resume when packets flow. Motion safety does not depend on this: the
         * control loop stops the wheels on its own 300 ms command timeout.
         *
         * While a ping waits, incoming data (e.g. /cmd_vel) is still read into
         * the rmw buffers, so commands are delayed, not lost.
         */
        enum {
            QUICK_PING_MS = 40,
            QUICK_PING_PERIOD_MS = 500 / CONFIG_ROS_ODOM_RATE_HZ, /* every gap: they cost nothing */
            PROBE_AFTER_MS = 2000,
            PROBE_MS = 250,
            PROBE_PERIOD_MS = 1000,
            LOST_AFTER_PROBES = 10,
            LOST_AFTER_SILENT_MS = 30000,
        };
        uint32_t probe_streak = 0; /* full-length probes unanswered in a row */
        TickType_t last_ping = xTaskGetTickCount();
        TickType_t last_answer = last_ping;
        s_stats.rtt_max_ms = 0;
        while (probe_streak < LOST_AFTER_PROBES &&
               xTaskGetTickCount() - last_answer < pdMS_TO_TICKS(LOST_AFTER_SILENT_MS)) {
            rclc_executor_spin_some(&s_exec, RCL_MS_TO_NS(5));
            const TickType_t now = xTaskGetTickCount();
            /* Time left before the next telemetry tick, less a 5 ms margin. */
            const int gap_ms = 1000 / CONFIG_ROS_ODOM_RATE_HZ - 5 -
                               (int)((esp_timer_get_time() - s_last_tick_us) / 1000);
            const bool degraded = now - last_answer >= pdMS_TO_TICKS(PROBE_AFTER_MS);
            const TickType_t period = pdMS_TO_TICKS(degraded ? PROBE_PERIOD_MS : QUICK_PING_PERIOD_MS);
            /* Probes do not wait for a gap: above ~40 Hz there is none. */
            if ((degraded || gap_ms >= 15) && now - last_ping >= period) {
                last_ping = now;
                if (degraded) {
                    s_stats.probes++;
                } else {
                    s_stats.pings++;
                }
                const int64_t t0 = esp_timer_get_time();
                const int timeout_ms = degraded ? PROBE_MS : (gap_ms < QUICK_PING_MS ? gap_ms : QUICK_PING_MS);
                if (rmw_uros_ping_agent(timeout_ms, 1) == RMW_RET_OK) {
                    last_answer = xTaskGetTickCount();
                    probe_streak = 0;
                    s_stats.rtt_last_ms = (uint32_t)((esp_timer_get_time() - t0) / 1000);
                    if (s_stats.rtt_last_ms > s_stats.rtt_max_ms) {
                        s_stats.rtt_max_ms = s_stats.rtt_last_ms;
                    }
                } else if (degraded) {
                    s_stats.probe_fails++;
                    probe_streak++;
                } else {
                    s_stats.ping_fails++;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(2));
        }

        ESP_LOGW(TAG, "agent lost, tearing down session");
        destroy_entities();
        s_stats.state = ROS_LINK_WAITING_AGENT;
    }
}

esp_err_t ros_bridge_start(void)
{
    const BaseType_t ok = xTaskCreatePinnedToCore(ros_task, "micro_ros", CONFIG_ROS_TASK_STACK, NULL,
                                                  CONFIG_ROS_TASK_PRIORITY, NULL, 0);
    return ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

void ros_bridge_get_stats(ros_bridge_stats_t *out)
{
    *out = s_stats;
}

const char *ros_link_state_name(ros_link_state_t s)
{
    switch (s) {
    case ROS_LINK_NO_WIFI: return "no-wifi";
    case ROS_LINK_WAITING_AGENT: return "waiting-for-agent";
    case ROS_LINK_CONNECTED: return "connected";
    default: return "?";
    }
}
