/*
 * Serial console (UART0, 115200): provisioning, diagnostics and bench tests
 * without ROS. Type `help` for the command list.
 */
#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t app_console_start(void);

#ifdef __cplusplus
}
#endif
