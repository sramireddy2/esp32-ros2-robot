#include "pid.h"

#include <math.h>
#include <stddef.h>

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void pid_init(pid_ctrl_t *pid, const pid_config_t *cfg)
{
    pid->cfg = *cfg;
    pid_reset(pid);
}

void pid_reset(pid_ctrl_t *pid)
{
    pid->integ = 0.0f;
    pid->prev_meas = 0.0f;
    pid->d_filt = 0.0f;
    pid->has_prev = false;
    pid->saturated = false;
}

void pid_set_gains(pid_ctrl_t *pid, float kp, float ki, float kd)
{
    /* Keep the integrator's contribution continuous across a ki change
     * (bumpless retune): integ stores ki * integral(e), so nothing to rescale. */
    pid->cfg.kp = kp;
    pid->cfg.ki = ki;
    pid->cfg.kd = kd;
}

float pid_update(pid_ctrl_t *pid, float setpoint, float measurement, float feedforward, float dt)
{
    const pid_config_t *c = &pid->cfg;
    if (dt <= 0.0f) {
        return clampf(feedforward, c->out_min, c->out_max);
    }

    const float err = setpoint - measurement;
    const float p = c->kp * err;

    /* Derivative on measurement: no "derivative kick" on setpoint steps. */
    float d = 0.0f;
    if (c->kd != 0.0f && pid->has_prev) {
        const float raw = -(measurement - pid->prev_meas) / dt;
        if (c->d_cutoff_hz > 0.0f) {
            const float wc = 2.0f * (float)M_PI * c->d_cutoff_hz * dt;
            const float alpha = wc / (1.0f + wc);
            pid->d_filt += alpha * (raw - pid->d_filt);
        } else {
            pid->d_filt = raw;
        }
        d = c->kd * pid->d_filt;
    }
    pid->prev_meas = measurement;
    pid->has_prev = true;

    /* Conditional integration: only accept the new integrator value if it does
     * not push an already-saturated output further into saturation. */
    float integ_new = pid->integ + c->ki * err * dt;
    if (c->i_limit > 0.0f) {
        integ_new = clampf(integ_new, -c->i_limit, c->i_limit);
    }
    const float unsat = feedforward + p + integ_new + d;
    const bool winding_up = (unsat > c->out_max && err > 0.0f) || (unsat < c->out_min && err < 0.0f);
    if (!winding_up) {
        pid->integ = integ_new;
    }

    const float out_raw = feedforward + p + pid->integ + d;
    const float out = clampf(out_raw, c->out_min, c->out_max);
    pid->saturated = (out != out_raw);
    return out;
}
