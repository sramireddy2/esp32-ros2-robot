/* Unit tests for the individual control_core blocks. */
#include <math.h>

#include "dc_motor_model.h"
#include "diff_drive.h"
#include "pid.h"
#include "safety_fsm.h"
#include "slew.h"
#include "test_harness.h"
#include "velocity_estimator.h"

/* ---------------------------------------------------------------- PID */

static pid_config_t pid_cfg(float kp, float ki, float kd)
{
    pid_config_t c = {
        .kp = kp, .ki = ki, .kd = kd,
        .out_min = -10.0f, .out_max = 10.0f,
        .i_limit = 0.0f, .d_cutoff_hz = 0.0f,
    };
    return c;
}

static void test_pid_proportional(void)
{
    pid_ctrl_t p;
    pid_config_t c = pid_cfg(2.0f, 0.0f, 0.0f);
    pid_init(&p, &c);
    CHECK_NEAR(pid_update(&p, 1.0f, 0.0f, 0.0f, 0.001f), 2.0f, 1e-6);
    CHECK_NEAR(pid_update(&p, 1.0f, 0.5f, 0.25f, 0.001f), 1.25f, 1e-6); /* + feedforward */
}

static void test_pid_integrates(void)
{
    pid_ctrl_t p;
    pid_config_t c = pid_cfg(0.0f, 10.0f, 0.0f);
    pid_init(&p, &c);
    float u = 0.0f;
    for (int i = 0; i < 100; i++) {
        u = pid_update(&p, 1.0f, 0.0f, 0.0f, 0.001f); /* 0.1 s of error 1 */
    }
    CHECK_NEAR(u, 1.0f, 1e-4);
}

static void test_pid_saturates(void)
{
    pid_ctrl_t p;
    pid_config_t c = pid_cfg(100.0f, 0.0f, 0.0f);
    pid_init(&p, &c);
    CHECK_NEAR(pid_update(&p, 1.0f, 0.0f, 0.0f, 0.001f), 10.0f, 1e-6);
    CHECK(p.saturated);
    CHECK_NEAR(pid_update(&p, -1.0f, 0.0f, 0.0f, 0.001f), -10.0f, 1e-6);
}

static void test_pid_anti_windup(void)
{
    /* Saturated for a long time: the integrator must not wind up, so the
     * output leaves saturation as soon as the error changes sign. */
    pid_ctrl_t p;
    pid_config_t c = pid_cfg(1.0f, 50.0f, 0.0f);
    pid_init(&p, &c);
    for (int i = 0; i < 5000; i++) {
        pid_update(&p, 100.0f, 0.0f, 0.0f, 0.001f);
    }
    CHECK(p.integ <= 10.0f + 1e-3f);
    const float u = pid_update(&p, 0.0f, 1.0f, 0.0f, 0.001f); /* error now -1 */
    CHECK(u < 10.0f);
}

static void test_pid_no_derivative_kick(void)
{
    pid_ctrl_t p;
    pid_config_t c = pid_cfg(0.0f, 0.0f, 1.0f);
    pid_init(&p, &c);
    pid_update(&p, 0.0f, 0.0f, 0.0f, 0.001f);
    /* Setpoint step with constant measurement -> no derivative action. */
    CHECK_NEAR(pid_update(&p, 5.0f, 0.0f, 0.0f, 0.001f), 0.0f, 1e-6);
    /* Measurement moving up -> negative derivative action. */
    CHECK(pid_update(&p, 5.0f, 0.001f, 0.0f, 0.001f) < 0.0f);
}

void run_pid_tests(void)
{
    RUN_TEST(test_pid_proportional);
    RUN_TEST(test_pid_integrates);
    RUN_TEST(test_pid_saturates);
    RUN_TEST(test_pid_anti_windup);
    RUN_TEST(test_pid_no_derivative_kick);
}

/* -------------------------------------------------------- estimator */

static void test_estimator_tracks_quantised_ramp(void)
{
    /* Wheel at a constant 10 rad/s, 1320 ticks/rev encoder, sampled at 1 kHz. */
    const double tpr = 1320.0, k = 2.0 * M_PI / tpr, dt = 0.001, w = 10.0;
    vel_est_t e;
    vel_est_init(&e, 30.0f, 0.9f);
    double max_err = 0.0;
    for (int i = 0; i < 1000; i++) {
        const double theta = w * i * dt;
        const double ticks = floor(theta / k);
        const float est = vel_est_update(&e, ticks * k, (float)dt);
        if (i > 300) { /* after convergence */
            max_err = fmax(max_err, fabs(est - w));
        }
    }
    /* Raw differencing would give 9.52 or 14.28 rad/s (2 or 3 ticks/ms). */
    CHECK(max_err < 0.5);
}

static void test_estimator_zero_at_rest(void)
{
    vel_est_t e;
    vel_est_init(&e, 30.0f, 0.9f);
    float est = 1.0f;
    for (int i = 0; i < 500; i++) {
        est = vel_est_update(&e, 1.234, 0.001f);
    }
    CHECK_NEAR(est, 0.0f, 1e-4);
}

void run_estimator_tests(void)
{
    RUN_TEST(test_estimator_tracks_quantised_ramp);
    RUN_TEST(test_estimator_zero_at_rest);
}

/* ----------------------------------------------------- diff drive */

static const diff_drive_geom_t GEOM = {.wheel_radius = 0.0325f, .track_width = 0.17f, .max_wheel_speed = 35.0f};

static void test_inverse_forward_roundtrip(void)
{
    float wl, wr, v, w;
    diff_drive_inverse(&GEOM, 0.3f, 0.8f, &wl, &wr);
    CHECK(wr > wl);
    diff_drive_forward(&GEOM, wl, wr, &v, &w);
    CHECK_NEAR(v, 0.3f, 1e-5);
    CHECK_NEAR(w, 0.8f, 1e-5);
}

static void test_inverse_preserves_curvature_when_limited(void)
{
    float wl, wr, v, w;
    const float scale = diff_drive_inverse(&GEOM, 3.0f, 2.0f, &wl, &wr);
    CHECK(scale < 1.0f);
    CHECK(fmaxf(fabsf(wl), fabsf(wr)) <= GEOM.max_wheel_speed + 1e-4f);
    diff_drive_forward(&GEOM, wl, wr, &v, &w);
    CHECK_NEAR(w / v, 2.0f / 3.0f, 1e-4); /* same curvature */
}

static void test_odometry_straight_and_circle(void)
{
    odom_state_t o;
    odom_reset(&o);
    /* 1 m straight: both wheels turn 1/r rad, integrated in 1000 steps. */
    const double dphi = (1.0 / GEOM.wheel_radius) / 1000.0;
    for (int i = 0; i < 1000; i++) {
        odom_update(&o, &GEOM, dphi, dphi, 0.0f, 0.0f);
    }
    CHECK_NEAR(o.x, 1.0, 1e-9);
    CHECK_NEAR(o.y, 0.0, 1e-9);
    CHECK_NEAR(o.theta, 0.0, 1e-9);

    /* Full circle of radius R: must come back to the start (midpoint rule). */
    odom_reset(&o);
    const double R = 0.5, half = GEOM.track_width / 2.0;
    const int n = 20000;
    const double arc = 2.0 * M_PI / n;
    const double dl = (R - half) * arc / GEOM.wheel_radius;
    const double dr = (R + half) * arc / GEOM.wheel_radius;
    double max_r_err = 0.0;
    for (int i = 0; i < n; i++) {
        odom_update(&o, &GEOM, dl, dr, 0.0f, 0.0f);
        /* centre of the circle is (0, R) */
        max_r_err = fmax(max_r_err, fabs(hypot(o.x, o.y - R) - R));
    }
    CHECK_NEAR(o.x, 0.0, 1e-6);
    CHECK_NEAR(o.y, 0.0, 1e-6);
    CHECK_NEAR(o.theta, 0.0, 1e-6);
    CHECK(max_r_err < 1e-6);
}

static void test_wrap_angle(void)
{
    CHECK_NEAR(wrap_angle(3.0 * M_PI), M_PI, 1e-12);
    CHECK_NEAR(wrap_angle(-M_PI), M_PI, 1e-12);
    CHECK_NEAR(wrap_angle(-0.5), -0.5, 1e-12);
}

static void test_slew(void)
{
    CHECK_NEAR(slew_step(0.0f, 10.0f, 100.0f, 0.01f), 1.0f, 1e-6);
    CHECK_NEAR(slew_step(0.0f, -10.0f, 100.0f, 0.01f), -1.0f, 1e-6);
    CHECK_NEAR(slew_step(9.5f, 10.0f, 100.0f, 0.01f), 10.0f, 1e-6);
}

void run_diff_drive_tests(void)
{
    RUN_TEST(test_inverse_forward_roundtrip);
    RUN_TEST(test_inverse_preserves_curvature_when_limited);
    RUN_TEST(test_odometry_straight_and_circle);
    RUN_TEST(test_wrap_angle);
    RUN_TEST(test_slew);
}

/* ---------------------------------------------------- motor model */

static void test_motor_no_load_speed(void)
{
    dc_motor_params_t p = dc_motor_default_params();
    dc_motor_t m;
    dc_motor_init(&m, &p);
    for (int i = 0; i < 3000; i++) {
        dc_motor_step(&m, 7.4f, 0.0f, 0.001f);
    }
    /* Steady state: kt*(V - ke*w)/R = b*w + tau_c */
    const double w_ss = (p.kt * 7.4 / p.R - p.tau_c) / (p.b + p.kt * p.ke / p.R);
    CHECK_NEAR(m.omega, w_ss, 0.05);
}

static void test_motor_stiction(void)
{
    dc_motor_params_t p = dc_motor_default_params();
    dc_motor_t m;
    dc_motor_init(&m, &p);
    /* kt*V/R = 0.17*0.1/6 = 0.0028 N*m < tau_c = 0.004: must not move. */
    for (int i = 0; i < 1000; i++) {
        dc_motor_step(&m, 0.1f, 0.0f, 0.001f);
    }
    CHECK_NEAR(m.omega, 0.0f, 1e-9);
    CHECK_NEAR(m.theta, 0.0, 1e-12);
}

static void test_motor_coasts_to_stop(void)
{
    dc_motor_params_t p = dc_motor_default_params();
    dc_motor_t m;
    dc_motor_init(&m, &p);
    m.omega = 20.0f;
    /* Short-circuit braking (V = 0) must stop it and never reverse it. */
    float min_w = 1e9f;
    for (int i = 0; i < 3000; i++) {
        dc_motor_step(&m, 0.0f, 0.0f, 0.001f);
        min_w = fminf(min_w, m.omega);
    }
    CHECK_NEAR(m.omega, 0.0f, 1e-6);
    CHECK(min_w >= 0.0f);
}

void run_motor_model_tests(void)
{
    RUN_TEST(test_motor_no_load_speed);
    RUN_TEST(test_motor_stiction);
    RUN_TEST(test_motor_coasts_to_stop);
}

/* --------------------------------------------------------- safety */

static safety_fsm_t new_fsm(void)
{
    safety_fsm_t s;
    const safety_config_t c = {.cmd_timeout_ms = 300};
    safety_init(&s, &c);
    return s;
}

static void test_safety_cmd_timeout_then_stop(void)
{
    safety_fsm_t s = new_fsm();
    CHECK(s.state == SAFETY_IDLE);
    CHECK(!safety_outputs_enabled(&s));
    CHECK(safety_on_cmd(&s, 1000));
    CHECK(s.state == SAFETY_ACTIVE);
    safety_tick(&s, 1300, false);
    CHECK(s.state == SAFETY_ACTIVE); /* exactly at the limit: still ok */
    safety_tick(&s, 1301, false);
    CHECK(s.state == SAFETY_STOPPING);
    CHECK(safety_outputs_enabled(&s)); /* actively braking */
    CHECK(!safety_follow_cmd(&s));
    safety_tick(&s, 1400, true);
    CHECK(s.state == SAFETY_IDLE);
}

static void test_safety_cmd_resumes_from_stopping(void)
{
    safety_fsm_t s = new_fsm();
    safety_on_cmd(&s, 0);
    safety_tick(&s, 500, false);
    CHECK(s.state == SAFETY_STOPPING);
    CHECK(safety_on_cmd(&s, 510));
    CHECK(s.state == SAFETY_ACTIVE);
}

static void test_safety_estop_latches_and_rejects_cmds(void)
{
    safety_fsm_t s = new_fsm();
    safety_on_cmd(&s, 0);
    safety_set_estop(&s, true);
    CHECK(s.state == SAFETY_ESTOP);
    CHECK(!safety_outputs_enabled(&s));
    CHECK(!safety_on_cmd(&s, 10));
    safety_tick(&s, 10000, true);
    CHECK(s.state == SAFETY_ESTOP); /* latched */
    safety_set_estop(&s, false);
    CHECK(s.state == SAFETY_IDLE); /* not ACTIVE: needs a new command */
}

static void test_safety_fault_during_estop(void)
{
    safety_fsm_t s = new_fsm();
    safety_set_estop(&s, true);
    safety_raise_fault(&s, SAFETY_FAULT_ENCODER);
    CHECK(s.state == SAFETY_ESTOP);
    safety_set_estop(&s, false);
    CHECK(s.state == SAFETY_FAULT);
    CHECK(!safety_on_cmd(&s, 0));
    CHECK(safety_clear_fault(&s));
    CHECK(s.state == SAFETY_IDLE);
}

static void test_safety_timeout_wraps(void)
{
    safety_fsm_t s = new_fsm();
    safety_on_cmd(&s, 0xFFFFFF00u);
    safety_tick(&s, 0x00000010u, false); /* 0x110 = 272 ms later, across wrap */
    CHECK(s.state == SAFETY_ACTIVE);
    safety_tick(&s, 0x00000100u, false); /* 512 ms later */
    CHECK(s.state == SAFETY_STOPPING);
}

void run_safety_tests(void)
{
    RUN_TEST(test_safety_cmd_timeout_then_stop);
    RUN_TEST(test_safety_cmd_resumes_from_stopping);
    RUN_TEST(test_safety_estop_latches_and_rejects_cmds);
    RUN_TEST(test_safety_fault_during_estop);
    RUN_TEST(test_safety_timeout_wraps);
}
