#include "wheel_controller.h"

#include <math.h>

#include "slew.h"

wheel_ctrl_config_t wheel_ctrl_default_config(void)
{
    const wheel_ctrl_config_t c = {
        .ke_ff = 0.17f,
        .friction_ff = 0.12f,
        .ka_ff = 0.025f,
        .max_accel = 60.0f, /* ~2 m/s^2 at the rim for r = 32.5 mm */
        .est_bw_hz = 30.0f,
        .est_damping = 0.9f,
        .pid = {
            .kp = 0.8f,
            .ki = 10.0f,
            .kd = 0.0f,
            .out_min = -7.4f,
            .out_max = 7.4f,
            .i_limit = 3.0f,
            .d_cutoff_hz = 0.0f,
        },
    };
    return c;
}

void wheel_ctrl_init(wheel_ctrl_t *w, const wheel_ctrl_config_t *cfg)
{
    w->cfg = *cfg;
    pid_init(&w->pid, &cfg->pid);
    vel_est_init(&w->est, cfg->est_bw_hz, cfg->est_damping);
    w->ref = 0.0f;
    w->omega = 0.0f;
    w->u = 0.0f;
}

void wheel_ctrl_reset(wheel_ctrl_t *w, double theta)
{
    pid_reset(&w->pid);
    vel_est_reset(&w->est, theta);
    w->ref = 0.0f;
    w->omega = 0.0f;
    w->u = 0.0f;
}

float wheel_ctrl_estimate(wheel_ctrl_t *w, double theta, float dt)
{
    w->omega = vel_est_update(&w->est, theta, dt);
    return w->omega;
}

float wheel_ctrl_compute(wheel_ctrl_t *w, float target, float vbat, float dt)
{
    const float prev_ref = w->ref;
    w->ref = slew_step(w->ref, target, w->cfg.max_accel, dt);

    float ff = w->cfg.ke_ff * w->ref;
    /* Inertia feed-forward. Only meaningful with a bounded (slew-limited)
     * reference; an unlimited step would ask for an infinite acceleration. */
    if (w->cfg.max_accel > 0.0f) {
        ff += w->cfg.ka_ff * (w->ref - prev_ref) / dt;
    }
    if (fabsf(w->ref) > 0.05f) {
        ff += copysignf(w->cfg.friction_ff, w->ref);
    }

    w->pid.cfg.out_min = -vbat;
    w->pid.cfg.out_max = vbat;
    w->u = pid_update(&w->pid, w->ref, w->omega, ff, dt);
    return w->u;
}
