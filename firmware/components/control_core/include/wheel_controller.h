/*
 * Per-wheel speed control law, shared by the firmware and the host tests:
 *
 *   target --[slew limit]--> ref --+--> [feed-forward: ke*ref + ka*ref' + friction]--+
 *                                  |                                       v
 *                                  +--> [PID] <-- omega_est <-- [PLL] <-- encoder angle
 *                                                    |
 *                                                    +--> voltage, clamped to +/- Vbat
 *
 * The model-based feed-forward does most of the work (fast tracking); the PI
 * only corrects model error and load disturbances, so it can be tuned for
 * disturbance rejection without large overshoot on command steps.
 */
#pragma once

#include "pid.h"
#include "velocity_estimator.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float ke_ff;        /* V per rad/s of reference */
    float friction_ff;  /* V added in the direction of motion (Coulomb comp.) */
    float ka_ff;        /* V per rad/s^2 of reference acceleration (inertia: J*R/kt) */
    float max_accel;    /* rad/s^2 reference slew limit, <= 0 disables */
    float est_bw_hz;    /* velocity estimator bandwidth */
    float est_damping;
    pid_config_t pid;   /* out_min/out_max are overridden by +/- vbat each step */
} wheel_ctrl_config_t;

typedef struct {
    wheel_ctrl_config_t cfg;
    pid_ctrl_t pid;
    vel_est_t est;
    float ref;    /* slew-limited reference, rad/s */
    float omega;  /* estimated speed, rad/s */
    float u;      /* last output voltage */
} wheel_ctrl_t;

/* Defaults matched to dc_motor_default_params() (nominal, not exact, values). */
wheel_ctrl_config_t wheel_ctrl_default_config(void);

void wheel_ctrl_init(wheel_ctrl_t *w, const wheel_ctrl_config_t *cfg);

/* Reset controller state; the estimator is re-seeded at the current angle. */
void wheel_ctrl_reset(wheel_ctrl_t *w, double theta);

/* Update the speed estimate from the measured wheel angle (rad). */
float wheel_ctrl_estimate(wheel_ctrl_t *w, double theta, float dt);

/* Compute the motor voltage for a speed target (rad/s). Call after estimate(). */
float wheel_ctrl_compute(wheel_ctrl_t *w, float target, float vbat, float dt);

#ifdef __cplusplus
}
#endif
