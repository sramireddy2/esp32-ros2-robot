/*
 * Hardware abstraction for the drive base: two motors + two quadrature encoders.
 *
 * Two backends, selected in menuconfig (Robot HAL -> Backend):
 *   - SIM: on-target plant simulation. The control loop, timing, networking and
 *          safety logic all run for real on the ESP32; only the motors/wheels
 *          are replaced by a physics model (control_core/dc_motor_model).
 *   - HW:  TB6612FNG dual H-bridge (LEDC PWM + direction GPIOs) and two
 *          quadrature encoders on the PCNT peripheral.
 *
 * All functions are called only from the control task (single owner), except
 * the robot_hal_sim_* setters which are lock-free scalar writes.
 */
#pragma once

#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { HAL_WHEEL_LEFT = 0, HAL_WHEEL_RIGHT = 1 } hal_wheel_t;

esp_err_t robot_hal_init(void);

/* SIM backend: advance the plant by dt using the last applied voltages.
 * No-op on real hardware. Call once at the start of every control period. */
void robot_hal_sim_step(float dt);

/* Accumulated encoder counts, positive = wheel rolling forward. */
esp_err_t robot_hal_read_encoders(int32_t *left, int32_t *right);

/* Signed motor voltages; clamped to the battery voltage. */
esp_err_t robot_hal_set_voltage(float left, float right);

/* Outputs off (coast) — used for e-stop / faults. */
esp_err_t robot_hal_disable(void);

float robot_hal_battery_voltage(void);
float robot_hal_ticks_per_rev(void);
const char *robot_hal_backend_name(void);

/* Simulation-only fault injection / disturbances (ignored on HW). */
void robot_hal_sim_set_load(float left_nm, float right_nm);
void robot_hal_sim_get_truth(float *omega_l, float *omega_r, float *current_l, float *current_r);

#ifdef __cplusplus
}
#endif
