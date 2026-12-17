/*
 * PID controller with feed-forward, derivative-on-measurement, a first-order
 * derivative filter and conditional-integration anti-windup.
 *
 * Pure C99, no platform dependencies: compiled into the firmware and into the
 * host unit tests.
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float kp;
    float ki;
    float kd;
    float out_min;     /* output saturation, e.g. -Vbat */
    float out_max;     /* output saturation, e.g. +Vbat */
    float i_limit;     /* |integrator contribution| clamp, <= 0 disables */
    float d_cutoff_hz; /* derivative low-pass cutoff, <= 0 disables filter */
} pid_config_t;

typedef struct {
    pid_config_t cfg;
    float integ;      /* integrator contribution (already multiplied by ki) */
    float prev_meas;
    float d_filt;     /* filtered d(measurement)/dt */
    bool has_prev;
    bool saturated;   /* last output hit a limit */
} pid_ctrl_t;

void pid_init(pid_ctrl_t *pid, const pid_config_t *cfg);
void pid_reset(pid_ctrl_t *pid);
void pid_set_gains(pid_ctrl_t *pid, float kp, float ki, float kd);

/*
 * One controller step.
 *   setpoint, measurement : same units (e.g. rad/s)
 *   feedforward           : added to the output before saturation
 *   dt                    : step in seconds (> 0)
 * Returns the saturated output.
 */
float pid_update(pid_ctrl_t *pid, float setpoint, float measurement, float feedforward, float dt);

#ifdef __cplusplus
}
#endif
