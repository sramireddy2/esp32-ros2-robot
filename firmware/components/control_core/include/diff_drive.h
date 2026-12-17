/*
 * Differential-drive kinematics and wheel odometry.
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float wheel_radius;    /* m */
    float track_width;     /* m, distance between wheel contact points */
    float max_wheel_speed; /* rad/s, |omega| limit per wheel */
} diff_drive_geom_t;

/*
 * Body twist (v [m/s], w [rad/s]) -> wheel speeds [rad/s].
 * If a wheel would exceed max_wheel_speed, BOTH wheels are scaled by the same
 * factor, which preserves the path curvature (the robot slows down along the
 * commanded arc instead of turning less).
 * Returns the scale factor applied (1.0 = no limiting).
 */
float diff_drive_inverse(const diff_drive_geom_t *g, float v, float w, float *wl, float *wr);

/* Wheel speeds [rad/s] -> body twist. */
void diff_drive_forward(const diff_drive_geom_t *g, float wl, float wr, float *v, float *w);

typedef struct {
    double x;     /* m   (double: float loses mm resolution after ~10 m at 1 kHz) */
    double y;     /* m   */
    double theta; /* rad, normalised to (-pi, pi] */
    float v;      /* m/s   (from the wheel speed estimates) */
    float w;      /* rad/s */
    double distance; /* total path length travelled, m */
} odom_state_t;

void odom_reset(odom_state_t *o);

/*
 * Integrate one step of wheel rotation (dphi_l/dphi_r in rad, since last call)
 * using the midpoint (2nd-order Runge-Kutta) heading, and set the body twist
 * from the filtered wheel speeds wl/wr.
 */
void odom_update(odom_state_t *o, const diff_drive_geom_t *g,
                 double dphi_l, double dphi_r, float wl, float wr);

/* Normalise an angle to (-pi, pi]. */
double wrap_angle(double a);

#ifdef __cplusplus
}
#endif
