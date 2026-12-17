/* Minimal dependency-free unit test harness. */
#pragma once

#include <math.h>
#include <stdio.h>

extern int g_tests_run;
extern int g_tests_failed;
extern int g_current_failed;

#define CHECK(cond)                                                                    \
    do {                                                                               \
        if (!(cond)) {                                                                 \
            printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                 \
            g_current_failed = 1;                                                      \
        }                                                                              \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                          \
    do {                                                                               \
        double _a = (double)(a), _b = (double)(b), _t = (double)(tol);                 \
        if (!(fabs(_a - _b) <= _t)) {                                                  \
            printf("    FAIL %s:%d: %s = %.6g, expected %.6g +/- %.3g\n", __FILE__,    \
                   __LINE__, #a, _a, _b, _t);                                          \
            g_current_failed = 1;                                                      \
        }                                                                              \
    } while (0)

#define RUN_TEST(fn)                                                                   \
    do {                                                                               \
        g_current_failed = 0;                                                          \
        fn();                                                                          \
        g_tests_run++;                                                                 \
        if (g_current_failed) {                                                        \
            g_tests_failed++;                                                          \
            printf("[FAIL] %s\n", #fn);                                                \
        } else {                                                                       \
            printf("[ ok ] %s\n", #fn);                                                \
        }                                                                              \
    } while (0)
