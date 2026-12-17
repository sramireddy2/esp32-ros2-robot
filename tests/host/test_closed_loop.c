/*
 * Closed-loop tests: the real wheel controller (estimator + PID + feed-forward)
 * against the DC motor plant, with a quantised encoder, at the firmware's
 * 1 kHz rate. These are the performance requirements of the speed loop.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "dc_motor_model.h"
#include "test_harness.h"
#include "wheel_controller.h"

#define DT 0.001f
#define TPR 1320.0 /* encoder ticks per wheel revolution */
#define VBAT 7.4f

typedef struct {
    dc_motor_t motor;
    wheel_ctrl_t ctrl;
} loop_t;

static double encoder_angle(const dc_motor_t *m)
{
    const double k = 2.0 * M_PI / TPR;
    return floor(m->theta / k) * k;
}

static void loop_init(loop_t *l, float kt_scale, float max_accel)
{
    dc_motor_params_t p = dc_motor_default_params();
    p.kt *= kt_scale; /* model mismatch: weaker/stronger motor than nominal */
    dc_motor_init(&l->motor, &p);
    wheel_ctrl_config_t c = wheel_ctrl_default_config();
    c.max_accel = max_accel;
    wheel_ctrl_init(&l->ctrl, &c);
    wheel_ctrl_reset(&l->ctrl, 0.0);
}

/* One 1 kHz control period: sample -> estimate -> control -> plant. */
static void loop_step(loop_t *l, float target, float load)
{
    wheel_ctrl_estimate(&l->ctrl, encoder_angle(&l->motor), DT);
    const float u = wheel_ctrl_compute(&l->ctrl, target, VBAT, DT);
    dc_motor_step(&l->motor, u, load, DT);
}

typedef struct {
    float overshoot_pct;
    float rise_ms;     /* 10% -> 90% */
    float settle_ms;   /* time to stay within +/-2% */
    float ss_err_pct;  /* mean error over the last 200 ms */
} step_metrics_t;

static step_metrics_t step_response(float target, float kt_scale, int verbose)
{
    loop_t l;
    loop_init(&l, kt_scale, 0.0f); /* no slew limit: raw step */
    const int n = 1500;
    float peak = 0.0f;
    int t10 = -1, t90 = -1, last_outside = 0;
    double ss_sum = 0.0;
    for (int i = 0; i < n; i++) {
        loop_step(&l, target, 0.0f);
        const float w = l.motor.omega; /* true speed, not the estimate */
        peak = fmaxf(peak, w);
        if (t10 < 0 && w >= 0.1f * target) t10 = i;
        if (t90 < 0 && w >= 0.9f * target) t90 = i;
        if (fabsf(w - target) > 0.02f * target) last_outside = i;
        if (i >= n - 200) ss_sum += w;
        if (verbose && i % 25 == 0) printf("      t=%4d ms  w=%7.3f  u=%6.3f\n", i, w, l.ctrl.u);
    }
    step_metrics_t m = {
        .overshoot_pct = 100.0f * (peak - target) / target,
        .rise_ms = (float)(t90 - t10),
        .settle_ms = (float)last_outside,
        .ss_err_pct = (float)(100.0 * fabs(ss_sum / 200.0 - target) / target),
    };
    return m;
}

static void report(const char *name, step_metrics_t m)
{
    printf("    %-28s overshoot %5.1f%%  rise %4.0f ms  settle %4.0f ms  ss err %.2f%%\n",
           name, m.overshoot_pct, m.rise_ms, m.settle_ms, m.ss_err_pct);
}

static void test_step_nominal(void)
{
    const step_metrics_t m = step_response(15.0f, 1.0f, getenv("VERBOSE") != NULL);
    report("step 15 rad/s, nominal", m);
    CHECK(m.overshoot_pct < 10.0f);
    CHECK(m.rise_ms < 120.0f);
    CHECK(m.settle_ms < 400.0f);
    CHECK(m.ss_err_pct < 1.0f);
}

static void test_step_with_model_mismatch(void)
{
    /* Feed-forward is now 20% wrong: the integrator must remove the error. */
    const step_metrics_t weak = step_response(15.0f, 0.8f, 0);
    const step_metrics_t strong = step_response(15.0f, 1.2f, 0);
    report("step 15 rad/s, motor -20%", weak);
    report("step 15 rad/s, motor +20%", strong);
    CHECK(weak.ss_err_pct < 1.0f);
    CHECK(strong.ss_err_pct < 1.0f);
    CHECK(strong.overshoot_pct < 15.0f);
}

static void test_low_speed_through_stiction(void)
{
    /* 1 rad/s (~3 cm/s) is where friction dominates. */
    const step_metrics_t m = step_response(1.0f, 1.0f, 0);
    report("step 1 rad/s (stiction)", m);
    CHECK(m.ss_err_pct < 3.0f);
}

static void test_load_disturbance_rejection(void)
{
    loop_t l;
    loop_init(&l, 1.0f, 0.0f);
    const float target = 15.0f, load = 0.05f; /* ~25% of stall torque */
    for (int i = 0; i < 1000; i++) {
        loop_step(&l, target, 0.0f);
    }
    float min_w = 1e9f;
    int recovered_ms = -1;
    for (int i = 0; i < 1000; i++) {
        loop_step(&l, target, load);
        min_w = fminf(min_w, l.motor.omega);
        if (recovered_ms < 0 && i > 5 && fabsf(l.motor.omega - target) < 0.02f * target) {
            recovered_ms = i;
        }
    }
    const float dip_pct = 100.0f * (target - min_w) / target;
    printf("    %-28s dip %.1f%%  back within 2%% after %d ms\n", "load step 0.05 N*m", dip_pct, recovered_ms);
    CHECK(recovered_ms > 0 && recovered_ms < 300);
    CHECK_NEAR(l.motor.omega, target, 0.02f * target);
}

static void test_slew_limited_reference(void)
{
    loop_t l;
    loop_init(&l, 1.0f, 60.0f);
    float max_track_err = 0.0f;
    for (int i = 0; i < 600; i++) {
        loop_step(&l, 15.0f, 0.0f);
        if (i > 20) {
            max_track_err = fmaxf(max_track_err, fabsf(l.motor.omega - l.ctrl.ref));
        }
    }
    printf("    %-28s max |w - ref| = %.3f rad/s\n", "60 rad/s^2 ramp tracking", max_track_err);
    CHECK(max_track_err < 1.0f);
}

void run_closed_loop_tests(void)
{
    RUN_TEST(test_step_nominal);
    RUN_TEST(test_step_with_model_mismatch);
    RUN_TEST(test_low_speed_through_stiction);
    RUN_TEST(test_load_disturbance_rejection);
    RUN_TEST(test_slew_limited_reference);
}
