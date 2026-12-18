/*
 * Drive-base controller: the hard real-time part of the firmware.
 *
 * A GPTimer interrupt releases the control task every 1 ms. The task runs on
 * core 1 (core 0 carries Wi-Fi/lwIP and micro-ROS) and does, every period:
 *   encoders -> speed estimation -> odometry -> safety FSM -> wheel PID -> PWM
 *
 * Other tasks interact only through this API. Inputs go through a small
 * spinlock-protected inbox, outputs through a status snapshot copied under the
 * same lock, so the control task never blocks on another task.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "safety_fsm.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* state */
    safety_state_t state;
    uint32_t faults;
    uint32_t uptime_ms;

    /* odometry (odom -> base_link) */
    double x, y, theta;
    float v, w;          /* estimated body twist */
    double distance;     /* m travelled */

    /* wheels: [0] left, [1] right */
    double wheel_pos[2]; /* rad */
    float wheel_vel[2];  /* rad/s, estimated */
    float wheel_ref[2];  /* rad/s, slew-limited reference */
    float wheel_volt[2]; /* V applied */

    /* command input */
    float cmd_v, cmd_w;
    uint32_t cmd_age_ms;
    uint32_t cmd_count;
    uint32_t cmd_rejected;
    bool cmd_limited;    /* last command was scaled down by the wheel speed limit */

    /* real-time health */
    uint32_t cycles;
    int32_t period_min_us, period_max_us;
    float jitter_rms_us; /* RMS of (period - 1000 us) */
    int8_t timer_isr_core; /* core servicing the control-timer interrupt (-1 before the first tick) */
    uint32_t exec_max_us;
    float exec_avg_us;
    uint32_t overruns;   /* periods whose computation exceeded the budget */
    uint32_t missed;     /* timer ticks the task did not get to run for */

    float vbat;
    const char *backend;
} base_status_t;

typedef struct {
    float kp, ki, kd;
} base_gains_t;

esp_err_t base_controller_start(void);

/* Body velocity command (m/s, rad/s). Callable from any task. */
void base_controller_set_cmd(float v, float w);

void base_controller_set_estop(bool asserted);
void base_controller_clear_fault(void);
void base_controller_reset_odom(void);
void base_controller_reset_stats(void);

void base_controller_get_status(base_status_t *out);

void base_controller_set_gains(const base_gains_t *g);
void base_controller_get_gains(base_gains_t *g);

/*
 * Trace capture for step-response plots: records `samples` control periods
 * (every `decimation`-th one) of [ref, est, volt] for both wheels.
 */
typedef struct {
    float t_ms;
    float ref[2];
    float vel[2];
    float volt[2];
} trace_sample_t;

esp_err_t base_controller_trace_start(size_t samples, uint32_t decimation);
/* Returns true when the capture is complete; buf and n then stay valid until trace_free(). */
bool base_controller_trace_done(const trace_sample_t **buf, size_t *n);
void base_controller_trace_free(void);

#ifdef __cplusplus
}
#endif
