#include "dc_motor_model.h"

#include <math.h>

dc_motor_params_t dc_motor_default_params(void)
{
    /* No-load speed ~ 7.4 V / 0.17 = 43 rad/s (~415 rpm), stall torque ~0.21 N*m,
     * mechanical time constant J*R/(kt*ke) ~ 0.17 s. */
    const dc_motor_params_t p = {
        .R = 6.0f,
        .ke = 0.17f,
        .kt = 0.17f,
        .J = 0.0008f,
        .b = 0.0002f,
        .tau_c = 0.004f,
    };
    return p;
}

void dc_motor_init(dc_motor_t *m, const dc_motor_params_t *p)
{
    m->p = *p;
    m->theta = 0.0;
    m->omega = 0.0f;
    m->current = 0.0f;
}

/* One explicit sub-step; dt must be well below the electrical-mechanical time
 * constant (it is: 0.25 ms vs ~170 ms). */
static void substep(dc_motor_t *m, float voltage, float load_torque, float dt)
{
    const dc_motor_params_t *p = &m->p;
    const float w = m->omega;
    const float i = (voltage - p->ke * w) / p->R;
    const float tau_drive = p->kt * i - load_torque;
    m->current = i;

    const float stopped_eps = 1e-3f;
    if (fabsf(w) < stopped_eps) {
        /* Stiction: stays stopped unless the drive torque beats Coulomb friction. */
        if (fabsf(tau_drive) <= p->tau_c) {
            m->omega = 0.0f;
            return;
        }
        const float tau_f = copysignf(p->tau_c, tau_drive);
        m->omega = (tau_drive - tau_f) / p->J * dt;
        m->theta += 0.5 * (double)m->omega * dt;
        return;
    }

    const float tau_f = copysignf(p->tau_c, w);
    const float alpha = (tau_drive - tau_f - p->b * w) / p->J;
    float w_new = w + alpha * dt;
    /* Friction can stop the wheel but never reverse it within a step. */
    if ((w > 0.0f && w_new < 0.0f && tau_drive <= p->tau_c) ||
        (w < 0.0f && w_new > 0.0f && tau_drive >= -p->tau_c)) {
        w_new = 0.0f;
    }
    m->theta += 0.5 * (double)(w + w_new) * dt;
    m->omega = w_new;
}

void dc_motor_step(dc_motor_t *m, float voltage, float load_torque, float dt)
{
    const int n = 4;
    const float h = dt / (float)n;
    for (int k = 0; k < n; k++) {
        substep(m, voltage, load_torque, h);
    }
}
