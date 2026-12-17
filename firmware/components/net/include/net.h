/*
 * Wi-Fi station + persistent network settings.
 *
 * Credentials and the micro-ROS agent address live in NVS, provisioned at
 * runtime over the serial console (tools/provision.py) — never compiled into
 * the firmware or committed to the repository.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t net_init(void);

bool net_is_provisioned(void);
bool net_is_connected(void);
/* Blocks until an IP is obtained or the timeout (ms) expires. */
bool net_wait_connected(uint32_t timeout_ms);

esp_err_t net_set_wifi(const char *ssid, const char *password);
/* Change only the stored SSID (e.g. to fix whitespace); the password stays on the device. */
esp_err_t net_set_ssid_keep_password(const char *ssid);

esp_err_t net_set_agent(const char *ip, uint16_t port);
void net_get_agent(char *ip, size_t ip_len, uint16_t *port);

/* Diagnostics */
void net_get_ip(char *buf, size_t len);
int net_get_rssi(void); /* dBm, 0 if not connected */
uint32_t net_disconnect_count(void);
const char *net_get_ssid(void);

/* Scan and print visible access points (console diagnostics). */
int net_scan_print(void);

/* Print the stored SSID and whether the stored password is valid (never the password). */
void net_print_credentials_check(void);

#ifdef __cplusplus
}
#endif
