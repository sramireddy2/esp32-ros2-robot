#include "base_controller.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "diff_drive.h"
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "robot_hal.h"
#include "sdkconfig.h"
#include "wheel_controller.h"

static const char *TAG = "base";

#define PERIOD_US 1000
#define DT (PERIOD_US * 1e-6f)
#define EXEC_BUDGET_US 800          /* leave 20% of the period as margin */
#define OVERRUN_FAULT_COUNT 20      /* consecutive overruns before FAULT */
#define STOPPED_RAD_S 0.3f
#define BUTTON_DEBOUNCE_MS 20

/* ---- task-private state (only the control task touches these) ---------- */
static TaskHandle_t s_task;
static volatile int8_t s_isr_core = -1;
static SemaphoreHandle_t s_started;
static StaticSemaphore_t s_started_buf;
static esp_err_t s_start_err;
static gptimer_handle_t s_timer;
static diff_drive_geom_t s_geom;
static wheel_ctrl_t s_wheel[2];
static odom_state_t s_odom;
static safety_fsm_t s_safety;
static int32_t s_prev_ticks[2];
static double s_angle[2];
static double s_rad_per_tick;
static float s_max_v;

/* ---- shared state, protected by s_lock ---------------------------------- */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static struct {
    float v, w;
    uint32_t count;
    bool fresh;
    int estop;        /* 0 = no request, 1 = assert, -1 = release */
    bool clear_fault;
    bool reset_odom;
    bool reset_stats;
    bool gains_pending;
    base_gains_t gains;
} s_inbox;

static base_status_t s_status;
static base_gains_t s_gains;

static struct {
    trace_sample_t *buf;
    size_t len, pos;
    uint32_t decimation, skip;
    volatile bool active, done;
} s_trace;

/* ---- timing statistics (task-private, copied into status) ---------------- */
static struct {
    uint32_t cycles;
    int32_t period_min, period_max;
    double jitter_sq_sum;
    uint32_t jitter_n;
    uint32_t exec_max;
    double exec_sum;
    uint32_t overruns, overrun_streak, missed;
} s_stats;

static void stats_reset(void)
{
    memset(&s_stats, 0, sizeof(s_stats));
    s_stats.period_min = INT32_MAX;
    s_stats.period_max = 0;
}

/* ------------------------------------------------------------------------- */

static bool IRAM_ATTR on_timer(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *ctx)
{
    BaseType_t woken = pdFALSE;
    s_isr_core = (int8_t)xPortGetCoreID();
    vTaskNotifyGiveFromISR(s_task, &woken);
    return woken == pdTRUE;
}

static bool button_pressed_edge(uint32_t now_ms)
{
#if CONFIG_BASE_ESTOP_BUTTON_GPIO >= 0
    static int stable = 1, last_raw = 1;
    static uint32_t changed_ms;
    const int raw = gpio_get_level(CONFIG_BASE_ESTOP_BUTTON_GPIO);
    if (raw != last_raw) {
        last_raw = raw;
        changed_ms = now_ms;
    } else if (raw != stable && (uint32_t)(now_ms - changed_ms) >= BUTTON_DEBOUNCE_MS) {
        stable = raw;
        return stable == 0; /* active low: falling edge = press */
    }
#endif
    return false;
}

static void process_inbox(uint32_t now_ms)
{
    float v = 0, w = 0;
    bool fresh, clear_fault, reset_odom, reset_stats, gains_pending;
    int estop;
    base_gains_t gains;

    taskENTER_CRITICAL(&s_lock);
    fresh = s_inbox.fresh;
    v = s_inbox.v;
    w = s_inbox.w;
    estop = s_inbox.estop;
    clear_fault = s_inbox.clear_fault;
    reset_odom = s_inbox.reset_odom;
    reset_stats = s_inbox.reset_stats;
    gains_pending = s_inbox.gains_pending;
    gains = s_inbox.gains;
    s_inbox.fresh = false;
    s_inbox.estop = 0;
    s_inbox.clear_fault = s_inbox.reset_odom = s_inbox.reset_stats = s_inbox.gains_pending = false;
    taskEXIT_CRITICAL(&s_lock);

    if (estop) {
        safety_set_estop(&s_safety, estop > 0);
    }
    if (clear_fault && safety_clear_fault(&s_safety)) {
        stats_reset();
    }
    if (reset_odom) {
        odom_reset(&s_odom);
    }
    if (reset_stats) {
        stats_reset();
    }
    if (gains_pending) {
        for (int i = 0; i < 2; i++) {
            pid_set_gains(&s_wheel[i].pid, gains.kp, gains.ki, gains.kd);
        }
        s_gains = gains;
    }
    if (fresh) {
        if (safety_on_cmd(&s_safety, now_ms)) {
            s_status.cmd_v = v;
            s_status.cmd_w = w;
        } else {
            s_status.cmd_rejected++;
        }
    }
}

static void trace_record(uint32_t now_ms)
{
    if (!s_trace.active) {
        return;
    }
    if (s_trace.skip++ % s_trace.decimation) {
        return;
    }
    trace_sample_t *t = &s_trace.buf[s_trace.pos++];
    t->t_ms = (float)now_ms;
    for (int i = 0; i < 2; i++) {
        t->ref[i] = s_wheel[i].ref;
        t->vel[i] = s_wheel[i].omega;
        t->volt[i] = s_wheel[i].u;
    }
    if (s_trace.pos >= s_trace.len) {
        s_trace.active = false;
        s_trace.done = true;
    }
}

/*
 * Runs on the control task, i.e. on core 1. ESP-IDF allocates an interrupt on
 * the core that registers it: when app_main (core 0) set this timer up, every
 * 1 kHz wake-up was serviced on core 0, queued behind the Wi-Fi driver's
 * interrupts and critical sections, and then had to cross to core 1. That was
 * the remaining wake-up jitter under network load.
 */
static esp_err_t control_timer_start(void)
{
    const gptimer_config_t tcfg = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,
    };
    ESP_RETURN_ON_ERROR(gptimer_new_timer(&tcfg, &s_timer), TAG, "timer");
    const gptimer_event_callbacks_t cbs = {.on_alarm = on_timer};
    ESP_RETURN_ON_ERROR(gptimer_register_event_callbacks(s_timer, &cbs, NULL), TAG, "cb");
    const gptimer_alarm_config_t alarm = {
        .alarm_count = PERIOD_US,
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    ESP_RETURN_ON_ERROR(gptimer_set_alarm_action(s_timer, &alarm), TAG, "alarm");
    ESP_RETURN_ON_ERROR(gptimer_enable(s_timer), TAG, "enable");
    return gptimer_start(s_timer);
}

static void control_task(void *arg)
{
    s_start_err = control_timer_start();
    xSemaphoreGive(s_started);
    if (s_start_err != ESP_OK) {
        vTaskDelete(NULL);
    }
    /* Wait for the first tick before arming the deadline checks. */
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    int64_t last_start_us = 0;
    for (;;) {
        /* 5 ms timeout: if the timer ever stops we still feed the safety logic. */
        const uint32_t n = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));
        const int64_t t0 = esp_timer_get_time();
        const uint32_t now_ms = (uint32_t)(t0 / 1000);

        if (n == 0) {
            robot_hal_disable();
            safety_raise_fault(&s_safety, SAFETY_FAULT_CONTROL_OVERRUN);
            esp_task_wdt_reset();
            continue;
        }
        if (n > 1) {
            s_stats.missed += n - 1;
        }
        if (last_start_us) {
            const int32_t period = (int32_t)(t0 - last_start_us);
            const double j = (double)(period - PERIOD_US);
            s_stats.period_min = period < s_stats.period_min ? period : s_stats.period_min;
            s_stats.period_max = period > s_stats.period_max ? period : s_stats.period_max;
            s_stats.jitter_sq_sum += j * j;
            s_stats.jitter_n++;
        }
        last_start_us = t0;

        /* 1. plant (sim only) + sensors */
        robot_hal_sim_step(DT);
        int32_t ticks[2];
        if (robot_hal_read_encoders(&ticks[0], &ticks[1]) != ESP_OK) {
            safety_raise_fault(&s_safety, SAFETY_FAULT_ENCODER);
            ticks[0] = s_prev_ticks[0];
            ticks[1] = s_prev_ticks[1];
        }
        double dphi[2];
        for (int i = 0; i < 2; i++) {
            /* int32 difference is wrap-safe; per-period deltas are tiny. */
            const int32_t d = (int32_t)((uint32_t)ticks[i] - (uint32_t)s_prev_ticks[i]);
            s_prev_ticks[i] = ticks[i];
            dphi[i] = d * s_rad_per_tick;
            s_angle[i] += dphi[i];
            wheel_ctrl_estimate(&s_wheel[i], s_angle[i], DT);
        }

        /* 2. odometry */
        odom_update(&s_odom, &s_geom, dphi[0], dphi[1], s_wheel[0].omega, s_wheel[1].omega);

        /* 3. inputs + safety */
        process_inbox(now_ms);
        if (button_pressed_edge(now_ms)) {
            /* No logging in this task: a UART log line costs milliseconds.
             * State changes are logged by the low-priority status task. */
            safety_set_estop(&s_safety, s_safety.state != SAFETY_ESTOP);
        }
        const bool stopped = fabsf(s_wheel[0].omega) < STOPPED_RAD_S && fabsf(s_wheel[1].omega) < STOPPED_RAD_S &&
                             s_wheel[0].ref == 0.0f && s_wheel[1].ref == 0.0f;
        safety_tick(&s_safety, now_ms, stopped);

        /* 4. control */
        float target[2] = {0.0f, 0.0f};
        if (safety_follow_cmd(&s_safety)) {
            const float v = fmaxf(-s_max_v, fminf(s_max_v, s_status.cmd_v));
            const float scale = diff_drive_inverse(&s_geom, v, s_status.cmd_w, &target[0], &target[1]);
            s_status.cmd_limited = scale < 1.0f || v != s_status.cmd_v;
        }
        const float vbat = robot_hal_battery_voltage();
        if (safety_outputs_enabled(&s_safety)) {
            const float u0 = wheel_ctrl_compute(&s_wheel[0], target[0], vbat, DT);
            const float u1 = wheel_ctrl_compute(&s_wheel[1], target[1], vbat, DT);
            robot_hal_set_voltage(u0, u1);
        } else {
            robot_hal_disable();
            for (int i = 0; i < 2; i++) {
                pid_reset(&s_wheel[i].pid);
                s_wheel[i].ref = 0.0f;
                s_wheel[i].u = 0.0f;
            }
        }

        trace_record(now_ms);

        /* 5. deadline monitoring */
        const uint32_t exec = (uint32_t)(esp_timer_get_time() - t0);
        s_stats.cycles++;
        s_stats.exec_sum += exec;
        s_stats.exec_max = exec > s_stats.exec_max ? exec : s_stats.exec_max;
        if (exec > EXEC_BUDGET_US || n > 1) {
            s_stats.overruns++;
            if (++s_stats.overrun_streak >= OVERRUN_FAULT_COUNT) {
                safety_raise_fault(&s_safety, SAFETY_FAULT_CONTROL_OVERRUN);
            }
        } else {
            s_stats.overrun_streak = 0;
        }

        /* 6. publish snapshot */
        taskENTER_CRITICAL(&s_lock);
        s_status.state = s_safety.state;
        s_status.faults = s_safety.faults;
        s_status.uptime_ms = now_ms;
        s_status.x = s_odom.x;
        s_status.y = s_odom.y;
        s_status.theta = s_odom.theta;
        s_status.v = s_odom.v;
        s_status.w = s_odom.w;
        s_status.distance = s_odom.distance;
        for (int i = 0; i < 2; i++) {
            s_status.wheel_pos[i] = s_angle[i];
            s_status.wheel_vel[i] = s_wheel[i].omega;
            s_status.wheel_ref[i] = s_wheel[i].ref;
            s_status.wheel_volt[i] = s_wheel[i].u;
        }
        s_status.cmd_age_ms = now_ms - s_safety.last_cmd_ms;
        s_status.cmd_count = s_inbox.count;
        s_status.cycles = s_stats.cycles;
        s_status.timer_isr_core = s_isr_core;
        s_status.period_min_us = s_stats.period_min == INT32_MAX ? 0 : s_stats.period_min;
        s_status.period_max_us = s_stats.period_max;
        s_status.jitter_rms_us = s_stats.jitter_n ? (float)sqrt(s_stats.jitter_sq_sum / s_stats.jitter_n) : 0.0f;
        s_status.exec_max_us = s_stats.exec_max;
        s_status.exec_avg_us = s_stats.cycles ? (float)(s_stats.exec_sum / s_stats.cycles) : 0.0f;
        s_status.overruns = s_stats.overruns;
        s_status.missed = s_stats.missed;
        s_status.vbat = vbat;
        taskEXIT_CRITICAL(&s_lock);

        esp_task_wdt_reset();
    }
}

esp_err_t base_controller_start(void)
{
    ESP_RETURN_ON_ERROR(robot_hal_init(), TAG, "hal");

    s_geom.wheel_radius = CONFIG_BASE_WHEEL_RADIUS_UM * 1e-6f;
    s_geom.track_width = CONFIG_BASE_TRACK_WIDTH_MM * 1e-3f;
    s_geom.max_wheel_speed = CONFIG_BASE_MAX_WHEEL_SPEED_RAD_S;
    s_max_v = CONFIG_BASE_MAX_LINEAR_SPEED_MM_S * 1e-3f;
    s_rad_per_tick = 2.0 * M_PI / robot_hal_ticks_per_rev();

    const safety_config_t safety_cfg = {.cmd_timeout_ms = CONFIG_BASE_CMD_TIMEOUT_MS};
    safety_init(&s_safety, &safety_cfg);
    odom_reset(&s_odom);
    stats_reset();

    const wheel_ctrl_config_t wc = wheel_ctrl_default_config();
    robot_hal_read_encoders(&s_prev_ticks[0], &s_prev_ticks[1]);
    for (int i = 0; i < 2; i++) {
        s_angle[i] = 0.0;
        wheel_ctrl_init(&s_wheel[i], &wc);
        wheel_ctrl_reset(&s_wheel[i], 0.0);
    }
    s_gains = (base_gains_t){wc.pid.kp, wc.pid.ki, wc.pid.kd};
    s_status.backend = robot_hal_backend_name();
    robot_hal_disable();

#if CONFIG_BASE_ESTOP_BUTTON_GPIO >= 0
    const gpio_config_t btn = {
        .pin_bit_mask = 1ULL << CONFIG_BASE_ESTOP_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&btn), TAG, "button");
#endif

    /* Highest application priority, pinned to the core without the Wi-Fi stack.
     * The task starts the control timer itself so its interrupt lands on core 1. */
    s_started = xSemaphoreCreateBinaryStatic(&s_started_buf);
    const BaseType_t ok = xTaskCreatePinnedToCore(control_task, "control", 4096, NULL,
                                                  CONFIG_BASE_CONTROL_TASK_PRIORITY, &s_task, 1);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "task");
    ESP_RETURN_ON_FALSE(xSemaphoreTake(s_started, pdMS_TO_TICKS(1000)) == pdTRUE, ESP_ERR_TIMEOUT, TAG, "timer start");
    ESP_RETURN_ON_ERROR(s_start_err, TAG, "timer");

    ESP_LOGI(TAG, "control loop running at %d Hz on core 1 (backend: %s, r=%.4f m, track=%.3f m)",
             1000000 / PERIOD_US, s_status.backend, s_geom.wheel_radius, s_geom.track_width);
    return ESP_OK;
}

/* ---- public API (any task) --------------------------------------------- */

void base_controller_set_cmd(float v, float w)
{
    if (!isfinite(v) || !isfinite(w)) {
        return;
    }
    taskENTER_CRITICAL(&s_lock);
    s_inbox.v = v;
    s_inbox.w = w;
    s_inbox.fresh = true;
    s_inbox.count++;
    taskEXIT_CRITICAL(&s_lock);
}

void base_controller_set_estop(bool asserted)
{
    taskENTER_CRITICAL(&s_lock);
    s_inbox.estop = asserted ? 1 : -1;
    taskEXIT_CRITICAL(&s_lock);
}

void base_controller_clear_fault(void)
{
    taskENTER_CRITICAL(&s_lock);
    s_inbox.clear_fault = true;
    taskEXIT_CRITICAL(&s_lock);
}

void base_controller_reset_odom(void)
{
    taskENTER_CRITICAL(&s_lock);
    s_inbox.reset_odom = true;
    taskEXIT_CRITICAL(&s_lock);
}

void base_controller_reset_stats(void)
{
    taskENTER_CRITICAL(&s_lock);
    s_inbox.reset_stats = true;
    taskEXIT_CRITICAL(&s_lock);
}

void base_controller_get_status(base_status_t *out)
{
    taskENTER_CRITICAL(&s_lock);
    *out = s_status;
    taskEXIT_CRITICAL(&s_lock);
}

void base_controller_set_gains(const base_gains_t *g)
{
    taskENTER_CRITICAL(&s_lock);
    s_inbox.gains = *g;
    s_inbox.gains_pending = true;
    taskEXIT_CRITICAL(&s_lock);
}

void base_controller_get_gains(base_gains_t *g)
{
    taskENTER_CRITICAL(&s_lock);
    *g = s_inbox.gains_pending ? s_inbox.gains : s_gains;
    taskEXIT_CRITICAL(&s_lock);
}

esp_err_t base_controller_trace_start(size_t samples, uint32_t decimation)
{
    if (s_trace.active) {
        return ESP_ERR_INVALID_STATE;
    }
    base_controller_trace_free();
    s_trace.buf = heap_caps_malloc(samples * sizeof(trace_sample_t), MALLOC_CAP_8BIT);
    if (!s_trace.buf) {
        return ESP_ERR_NO_MEM;
    }
    s_trace.len = samples;
    s_trace.pos = 0;
    s_trace.decimation = decimation ? decimation : 1;
    s_trace.skip = 0;
    s_trace.done = false;
    __atomic_store_n(&s_trace.active, true, __ATOMIC_RELEASE);
    return ESP_OK;
}

bool base_controller_trace_done(const trace_sample_t **buf, size_t *n)
{
    if (!__atomic_load_n(&s_trace.done, __ATOMIC_ACQUIRE)) {
        return false;
    }
    *buf = s_trace.buf;
    *n = s_trace.pos;
    return true;
}

void base_controller_trace_free(void)
{
    if (s_trace.active) {
        return;
    }
    free(s_trace.buf);
    s_trace.buf = NULL;
    s_trace.done = false;
    s_trace.pos = s_trace.len = 0;
}
