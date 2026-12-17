#include <stdio.h>

#include "test_harness.h"

int g_tests_run = 0;
int g_tests_failed = 0;
int g_current_failed = 0;

void run_pid_tests(void);
void run_estimator_tests(void);
void run_diff_drive_tests(void);
void run_motor_model_tests(void);
void run_safety_tests(void);
void run_closed_loop_tests(void);

int main(void)
{
    run_pid_tests();
    run_estimator_tests();
    run_diff_drive_tests();
    run_motor_model_tests();
    run_safety_tests();
    run_closed_loop_tests();

    printf("\n%d tests, %d failed\n", g_tests_run, g_tests_failed);
    return g_tests_failed ? 1 : 0;
}
