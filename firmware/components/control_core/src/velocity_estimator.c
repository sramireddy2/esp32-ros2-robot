#include "velocity_estimator.h"

#include <math.h>

void vel_est_init(vel_est_t *est, float bandwidth_hz, float damping)
{
    const float wn = 2.0f * (float)M_PI * bandwidth_hz;
    est->kp = 2.0f * damping * wn;
    est->ki = wn * wn;
    est->theta = 0.0;
    est->omega = 0.0f;
    est->initialised = false;
}

void vel_est_reset(vel_est_t *est, double theta_meas)
{
    est->theta = theta_meas;
    est->omega = 0.0f;
    est->initialised = true;
}

float vel_est_update(vel_est_t *est, double theta_meas, float dt)
{
    if (!est->initialised) {
        vel_est_reset(est, theta_meas);
        return 0.0f;
    }
    const float err = (float)(theta_meas - est->theta);
    est->omega += est->ki * err * dt;
    est->theta += (double)((est->omega + est->kp * err) * dt);
    return est->omega;
}
