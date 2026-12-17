/*
 * SIM backend: two DC motor models integrated on-target at the control rate.
 * The right motor is deliberately 6% weaker than the left one, like real
 * motors from the same batch: open-loop the robot would curve, closed-loop
 * it drives straight. Encoder angles are quantised to whole ticks.
 */
#include "sdkconfig.h"

#if CONFIG_ROBOT_HAL_SIM

#include <math.h>

#include "dc_motor_model.h"
#include "esp_log.h"
#include "robot_hal.h"

static const char *TAG = "hal_sim";

static dc_motor_t s_motor[2];
static float s_voltage[2];
static volatile float s_load[2];
static float s_vbat;
static float s_tpr;

esp_err_t robot_hal_init(void)
{
    const dc_motor_params_t left = dc_motor_default_params();
    dc_motor_params_t right = left;
    right.kt *= 0.94f;
    right.ke *= 0.94f;
    dc_motor_init(&s_motor[HAL_WHEEL_LEFT], &left);
    dc_motor_init(&s_motor[HAL_WHEEL_RIGHT], &right);
    s_vbat = (float)CONFIG_ROBOT_BATTERY_MV / 1000.0f;
    s_tpr = (float)CONFIG_ROBOT_ENCODER_TICKS_PER_REV;
    ESP_LOGI(TAG, "simulated drive base: %.1f V, %.0f ticks/rev, right motor -6%%", s_vbat, s_tpr);
    return ESP_OK;
}

void robot_hal_sim_step(float dt)
{
    for (int i = 0; i < 2; i++) {
        dc_motor_step(&s_motor[i], s_voltage[i], s_load[i], dt);
    }
}

static int32_t ticks_of(const dc_motor_t *m)
{
    return (int32_t)floor(m->theta * (double)s_tpr / (2.0 * M_PI));
}

esp_err_t robot_hal_read_encoders(int32_t *left, int32_t *right)
{
    *left = ticks_of(&s_motor[HAL_WHEEL_LEFT]);
    *right = ticks_of(&s_motor[HAL_WHEEL_RIGHT]);
    return ESP_OK;
}

static float clamp_v(float v)
{
    return v > s_vbat ? s_vbat : (v < -s_vbat ? -s_vbat : v);
}

esp_err_t robot_hal_set_voltage(float left, float right)
{
    s_voltage[HAL_WHEEL_LEFT] = clamp_v(left);
    s_voltage[HAL_WHEEL_RIGHT] = clamp_v(right);
    return ESP_OK;
}

esp_err_t robot_hal_disable(void)
{
    /* Coast. In the model an open circuit means no current: approximate it as
     * the back-EMF voltage so that i = 0. */
    s_voltage[HAL_WHEEL_LEFT] = s_motor[HAL_WHEEL_LEFT].p.ke * s_motor[HAL_WHEEL_LEFT].omega;
    s_voltage[HAL_WHEEL_RIGHT] = s_motor[HAL_WHEEL_RIGHT].p.ke * s_motor[HAL_WHEEL_RIGHT].omega;
    return ESP_OK;
}

float robot_hal_battery_voltage(void)
{
    return s_vbat;
}

float robot_hal_ticks_per_rev(void)
{
    return s_tpr;
}

const char *robot_hal_backend_name(void)
{
    return "sim";
}

void robot_hal_sim_set_load(float left_nm, float right_nm)
{
    s_load[HAL_WHEEL_LEFT] = left_nm;
    s_load[HAL_WHEEL_RIGHT] = right_nm;
}

void robot_hal_sim_get_truth(float *omega_l, float *omega_r, float *current_l, float *current_r)
{
    *omega_l = s_motor[HAL_WHEEL_LEFT].omega;
    *omega_r = s_motor[HAL_WHEEL_RIGHT].omega;
    *current_l = s_motor[HAL_WHEEL_LEFT].current;
    *current_r = s_motor[HAL_WHEEL_RIGHT].current;
}

#endif /* CONFIG_ROBOT_HAL_SIM */
