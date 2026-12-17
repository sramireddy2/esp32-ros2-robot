/*
 * Brushed DC gear-motor + wheel plant model, referred to the wheel shaft.
 *
 *   i      = (V - ke * w) / R                 (inductance neglected: L/R << J R / (kt ke))
 *   J dw/dt = kt * i - b * w - tau_c * sgn(w) - tau_load
 *
 * Includes Coulomb friction with stiction (the wheel stays stopped until the
 * motor torque overcomes tau_c), which is what makes low-speed control hard on
 * real robots. Used by the on-target simulation backend and by the host tests.
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float R;     /* winding resistance, ohm */
    float ke;    /* back-EMF constant at the wheel, V/(rad/s) */
    float kt;    /* torque constant at the wheel, N*m/A */
    float J;     /* inertia seen by the wheel (rotor*N^2 + wheel + share of robot mass), kg*m^2 */
    float b;     /* viscous friction, N*m/(rad/s) */
    float tau_c; /* Coulomb friction, N*m */
} dc_motor_params_t;

typedef struct {
    dc_motor_params_t p;
    double theta;  /* wheel angle, rad */
    float omega;   /* wheel speed, rad/s */
    float current; /* A */
} dc_motor_t;

/* Parameters of a typical 12 V-class 1:30 gear motor run from a 2S pack. */
dc_motor_params_t dc_motor_default_params(void);

void dc_motor_init(dc_motor_t *m, const dc_motor_params_t *p);

/* Advance the model by dt seconds with terminal voltage V and external load torque. */
void dc_motor_step(dc_motor_t *m, float voltage, float load_torque, float dt);

#ifdef __cplusplus
}
#endif
