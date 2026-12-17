/*
 * Encoder velocity estimator: a second-order tracking loop (type-2 PLL).
 *
 * Differentiating quantised encoder counts at 1 kHz gives a very noisy speed
 * (e.g. 2 ticks one cycle, 3 the next). The tracking loop follows the measured
 * angle with a model (theta' = omega) and corrects it with a PI on the angle
 * error, so the speed estimate is smooth, has zero steady-state lag on ramps,
 * and its bandwidth is an explicit design parameter.
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float kp;      /* 2 * zeta * wn */
    float ki;      /* wn^2          */
    double theta;  /* estimated angle, rad (double: no drift over many turns) */
    float omega;   /* estimated speed, rad/s */
    bool initialised;
} vel_est_t;

/* bandwidth_hz: natural frequency of the loop; damping: zeta (0.7..1.0). */
void vel_est_init(vel_est_t *est, float bandwidth_hz, float damping);
void vel_est_reset(vel_est_t *est, double theta_meas);

/* Feed one measured angle (rad); returns the speed estimate (rad/s). */
float vel_est_update(vel_est_t *est, double theta_meas, float dt);

#ifdef __cplusplus
}
#endif
