#include "net.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/timers.h"
#include "nvs.h"
#include "sdkconfig.h"

static const char *TAG = "net";

#define NVS_NS "net"
#define BIT_CONNECTED BIT0
#define BACKOFF_MIN_MS 500
#define BACKOFF_MAX_MS 10000

static EventGroupHandle_t s_events;
static esp_netif_t *s_netif;
static TimerHandle_t s_retry_timer;
static uint32_t s_backoff_ms = BACKOFF_MIN_MS;
static uint32_t s_disconnects;
static bool s_provisioned;
static volatile bool s_scanning; /* suppress auto-reconnect while scanning */
static char s_ssid[33];

static char s_agent_ip[40] = CONFIG_NET_DEFAULT_AGENT_IP;
static uint16_t s_agent_port = CONFIG_NET_DEFAULT_AGENT_PORT;

/*
 * Security settings shared by boot-time and runtime configuration.
 * sae_pwe_h2e must be set explicitly: a zero-initialised config means
 * WPA3_SAE_PWE_UNSPECIFIED (hunt-and-peck only), and WPA3 routers that require
 * hash-to-element (common on Wi-Fi 6E/7 mesh systems) are then filtered out of
 * the scan and reported as "no AP found" (reason 201).
 */
static void sta_config_defaults(wifi_config_t *wc)
{
    wc->sta.threshold.authmode = WIFI_AUTH_WPA2_PSK; /* WPA2 or better */
    wc->sta.pmf_cfg.capable = true;                  /* required for WPA3 */
    wc->sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
    /* Mesh and multi-AP networks: the default fast scan joins the FIRST access
     * point that answers, which can be a distant node with a lossy backhaul.
     * Scan every channel and join the strongest one instead. */
    wc->sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    wc->sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
}

static const char *reason_hint(int reason)
{
    switch (reason) {
    case WIFI_REASON_NO_AP_FOUND: return "network not found (name? 2.4 GHz?)";
    case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY: return "network found, security not supported";
    case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD: return "network security below WPA2";
    case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
    case WIFI_REASON_HANDSHAKE_TIMEOUT: return "handshake failed (wrong password?)";
    case WIFI_REASON_AUTH_FAIL: return "authentication failed (wrong password?)";
    case WIFI_REASON_BEACON_TIMEOUT: return "lost the access point";
    default: return "";
    }
}

static void retry_cb(TimerHandle_t t)
{
    esp_wifi_connect();
}

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        if (s_provisioned) {
            esp_wifi_connect();
        }
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *d = data;
        xEventGroupClearBits(s_events, BIT_CONNECTED);
        if (s_scanning) {
            return;
        }
        s_disconnects++;
        ESP_LOGW(TAG, "disconnected (reason %d: %s), retry in %lu ms", d->reason, reason_hint(d->reason),
                 (unsigned long)s_backoff_ms);
        /* Exponential backoff, from a timer: never block the event loop. */
        xTimerChangePeriod(s_retry_timer, pdMS_TO_TICKS(s_backoff_ms), 0);
        xTimerStart(s_retry_timer, 0);
        s_backoff_ms = s_backoff_ms * 2 > BACKOFF_MAX_MS ? BACKOFF_MAX_MS : s_backoff_ms * 2;
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = data;
        ESP_LOGI(TAG, "connected to \"%s\", ip " IPSTR, s_ssid, IP2STR(&e->ip_info.ip));
        s_backoff_ms = BACKOFF_MIN_MS;
        xEventGroupSetBits(s_events, BIT_CONNECTED);
    }
}

static void load_settings(wifi_config_t *wc)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    size_t len = sizeof(wc->sta.ssid);
    if (nvs_get_str(h, "ssid", (char *)wc->sta.ssid, &len) == ESP_OK && len > 1) {
        len = sizeof(wc->sta.password);
        if (nvs_get_str(h, "pass", (char *)wc->sta.password, &len) != ESP_OK) {
            wc->sta.password[0] = 0;
        }
        s_provisioned = true;
        strlcpy(s_ssid, (const char *)wc->sta.ssid, sizeof(s_ssid));
    }
    len = sizeof(s_agent_ip);
    nvs_get_str(h, "agent_ip", s_agent_ip, &len);
    nvs_get_u16(h, "agent_port", &s_agent_port);
    nvs_close(h);
}

esp_err_t net_init(void)
{
    s_events = xEventGroupCreate();
    s_retry_timer = xTimerCreate("wifi_retry", pdMS_TO_TICKS(BACKOFF_MIN_MS), pdFALSE, NULL, retry_cb);

    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "netif");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG, "event loop");
    s_netif = esp_netif_create_default_wifi_sta();
    esp_netif_set_hostname(s_netif, "diffbot-base");

    const wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&init), TAG, "wifi init");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL), TAG, "h1");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL), TAG, "h2");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "storage");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "mode");

    wifi_config_t wc = {0};
    sta_config_defaults(&wc);
    load_settings(&wc);
    if (wc.sta.password[0] == 0) {
        wc.sta.threshold.authmode = WIFI_AUTH_OPEN;
    }
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_STA, &wc), TAG, "config");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "start");

    /* Modem sleep adds up to ~100 ms of latency per packet (DTIM wake-ups).
     * A robot's command link cannot afford that. */
    ESP_RETURN_ON_ERROR(esp_wifi_set_ps(WIFI_PS_NONE), TAG, "ps");

    if (!s_provisioned) {
        ESP_LOGW(TAG, "no Wi-Fi credentials stored: run tools/provision.py (or `wifi <ssid> <pass>` in the console)");
    }
    ESP_LOGI(TAG, "micro-ROS agent: %s:%u", s_agent_ip, s_agent_port);
    return ESP_OK;
}

bool net_is_provisioned(void)
{
    return s_provisioned;
}

bool net_is_connected(void)
{
    return s_events && (xEventGroupGetBits(s_events) & BIT_CONNECTED);
}

bool net_wait_connected(uint32_t timeout_ms)
{
    return xEventGroupWaitBits(s_events, BIT_CONNECTED, pdFALSE, pdTRUE, pdMS_TO_TICKS(timeout_ms)) & BIT_CONNECTED;
}

esp_err_t net_set_wifi(const char *ssid, const char *password)
{
    const size_t pl = password ? strlen(password) : 0;
    if (!ssid || strlen(ssid) == 0 || strlen(ssid) > 32 || pl > 63 || (pl > 0 && pl < 8)) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t h;
    ESP_RETURN_ON_ERROR(nvs_open(NVS_NS, NVS_READWRITE, &h), TAG, "nvs");
    esp_err_t err = nvs_set_str(h, "ssid", ssid);
    if (err == ESP_OK) {
        err = nvs_set_str(h, "pass", password ? password : "");
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    ESP_RETURN_ON_ERROR(err, TAG, "save");

    wifi_config_t wc = {0};
    strlcpy((char *)wc.sta.ssid, ssid, sizeof(wc.sta.ssid));
    strlcpy((char *)wc.sta.password, password ? password : "", sizeof(wc.sta.password));
    sta_config_defaults(&wc);
    if (!(password && password[0])) {
        wc.sta.threshold.authmode = WIFI_AUTH_OPEN;
    }
    strlcpy(s_ssid, ssid, sizeof(s_ssid));
    s_provisioned = true;
    s_backoff_ms = BACKOFF_MIN_MS;

    esp_wifi_disconnect();
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_STA, &wc), TAG, "config");
    ESP_LOGI(TAG, "Wi-Fi credentials saved for \"%s\", connecting", s_ssid);
    return esp_wifi_connect();
}

esp_err_t net_set_ssid_keep_password(const char *ssid)
{
    wifi_config_t wc = {0};
    load_settings(&wc);
    if (!s_provisioned) {
        return ESP_ERR_INVALID_STATE;
    }
    char pass[sizeof(wc.sta.password) + 1] = {0};
    memcpy(pass, wc.sta.password, sizeof(wc.sta.password));
    const esp_err_t err = net_set_wifi(ssid, pass);
    memset(pass, 0, sizeof(pass));
    memset(&wc, 0, sizeof(wc));
    return err;
}

esp_err_t net_set_agent(const char *ip, uint16_t port)
{
    if (!ip || strlen(ip) >= sizeof(s_agent_ip) || port == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t h;
    ESP_RETURN_ON_ERROR(nvs_open(NVS_NS, NVS_READWRITE, &h), TAG, "nvs");
    esp_err_t err = nvs_set_str(h, "agent_ip", ip);
    if (err == ESP_OK) {
        err = nvs_set_u16(h, "agent_port", port);
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err == ESP_OK) {
        strlcpy(s_agent_ip, ip, sizeof(s_agent_ip));
        s_agent_port = port;
        ESP_LOGI(TAG, "micro-ROS agent set to %s:%u (applies on next (re)connect)", s_agent_ip, s_agent_port);
    }
    return err;
}

void net_get_agent(char *ip, size_t ip_len, uint16_t *port)
{
    strlcpy(ip, s_agent_ip, ip_len);
    *port = s_agent_port;
}

void net_get_ip(char *buf, size_t len)
{
    esp_netif_ip_info_t info = {0};
    if (s_netif && esp_netif_get_ip_info(s_netif, &info) == ESP_OK) {
        snprintf(buf, len, IPSTR, IP2STR(&info.ip));
    } else {
        strlcpy(buf, "0.0.0.0", len);
    }
}

int net_get_rssi(void)
{
    wifi_ap_record_t ap;
    if (net_is_connected() && esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        return ap.rssi;
    }
    return 0;
}

uint32_t net_disconnect_count(void)
{
    return s_disconnects;
}

static const char *auth_name(wifi_auth_mode_t m)
{
    switch (m) {
    case WIFI_AUTH_OPEN: return "open";
    case WIFI_AUTH_WEP: return "WEP";
    case WIFI_AUTH_WPA_PSK: return "WPA";
    case WIFI_AUTH_WPA2_PSK: return "WPA2";
    case WIFI_AUTH_WPA_WPA2_PSK: return "WPA/WPA2";
    case WIFI_AUTH_WPA3_PSK: return "WPA3";
    case WIFI_AUTH_WPA2_WPA3_PSK: return "WPA2/WPA3";
    case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2-Ent";
    case WIFI_AUTH_WPA3_ENTERPRISE: return "WPA3-Ent";
    default: return "other";
    }
}

/* "name" with quotes; bytes outside printable ASCII (and \\, ") escaped as \\xNN. */
static void quote_ssid(const uint8_t *ssid, char *out, size_t out_len)
{
    size_t o = 0;
    out[o++] = '"';
    for (size_t i = 0; i < 32 && ssid[i] && o + 6 < out_len; i++) {
        const uint8_t c = ssid[i];
        if (c >= 0x20 && c < 0x7f && c != '"' && c != '\\') {
            out[o++] = (char)c;
        } else {
            o += (size_t)snprintf(out + o, out_len - o, "\\x%02x", c);
        }
    }
    out[o++] = '"';
    out[o] = 0;
}

void net_print_credentials_check(void)
{
    /* Never prints the password: only whether it is usable for WPA2/WPA3. */
    wifi_config_t wc = {0};
    load_settings(&wc);
    const char *ssid = (const char *)wc.sta.ssid;
    const char *pw = (const char *)wc.sta.password;
    const size_t sl = strnlen(ssid, sizeof(wc.sta.ssid));
    const size_t pl = strnlen(pw, sizeof(wc.sta.password));
    char name[4 * 32 + 3];
    quote_ssid(wc.sta.ssid, name, sizeof(name));
    printf("ssid %s (%u bytes:", name, (unsigned)sl);
    for (size_t i = 0; i < sl; i++) {
        printf(" %02x", (unsigned char)ssid[i]);
    }
    printf(")\n");
    bool ws_edge = pl > 0 && (pw[0] == ' ' || pw[pl - 1] == ' ' || pw[pl - 1] == '\r' || pw[pl - 1] == '\n');
    bool non_ascii = false;
    for (size_t i = 0; i < pl; i++) {
        non_ascii |= (unsigned char)pw[i] < 0x20 || (unsigned char)pw[i] > 0x7e;
    }
    const char *verdict = pl == 0 ? "empty (open network only)"
                          : pl < 8  ? "TOO SHORT: WPA2/WPA3 passwords are 8-63 characters"
                          : pl <= 63 ? "length OK"
                                     : "64-char raw PSK";
    printf("password %s%s%s\n", verdict, ws_edge ? ", WARNING: starts/ends with whitespace" : "",
           non_ascii ? ", WARNING: contains non-printable or non-ASCII characters" : "");
}

int net_scan_print(void)
{
    /* A scan is refused while the station is (re)connecting: pause the retry loop. */
    s_scanning = true;
    xTimerStop(s_retry_timer, 0);
    esp_wifi_disconnect();
    vTaskDelay(pdMS_TO_TICKS(300));
    xTimerStop(s_retry_timer, 0);

    wifi_scan_config_t cfg = {.show_hidden = true};
    esp_err_t err = esp_wifi_scan_start(&cfg, true);
    if (err != ESP_OK) {
        printf("scan failed: %s\n", esp_err_to_name(err));
    } else {
        uint16_t n = 0;
        esp_wifi_scan_get_ap_num(&n);
        uint16_t max = n > 30 ? 30 : n;
        wifi_ap_record_t *aps = calloc(max ? max : 1, sizeof(*aps));
        if (aps && esp_wifi_scan_get_ap_records(&max, aps) == ESP_OK) {
            printf("%-36s %-17s ch  rssi  security   phy\n", "SSID (quoted, \\xNN = unusual byte)", "BSSID");
            for (int i = 0; i < max; i++) {
                const wifi_ap_record_t *a = &aps[i];
                char name[4 * 32 + 3];
                quote_ssid(a->ssid, name, sizeof(name));
                printf("%-36s %02x:%02x:%02x:%02x:%02x:%02x %2d %5d  %-10s %s%s%s%s\n",
                       a->ssid[0] ? name : "<hidden>", a->bssid[0], a->bssid[1], a->bssid[2],
                       a->bssid[3], a->bssid[4], a->bssid[5], a->primary, a->rssi, auth_name(a->authmode),
                       a->phy_11b ? "b" : "", a->phy_11g ? "g" : "", a->phy_11n ? "n" : "", a->phy_11ax ? "ax" : "");
            }
            printf("%u networks heard\n", (unsigned)n);
        }
        free(aps);
    }
    /* Resume connecting. */
    s_scanning = false;
    s_backoff_ms = BACKOFF_MIN_MS;
    if (s_provisioned) {
        esp_wifi_connect();
    }
    return err == ESP_OK ? 0 : 1;
}

const char *net_get_ssid(void)
{
    return s_ssid;
}
