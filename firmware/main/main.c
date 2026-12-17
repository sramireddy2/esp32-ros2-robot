/*
 * diffbot-base: ESP32 drive-base controller for ROS 2.
 *
 *   core 1: control task (1 kHz, GPTimer-driven)      -> base_controller
 *   core 0: Wi-Fi/lwIP, micro-ROS node, console, status
 */
#include "app_console.h"
#include "base_controller.h"
#include "driver/gpio.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "net.h"
#include "nvs_flash.h"
#include "ros_bridge.h"
#include "sdkconfig.h"

static const char *TAG = "main";

/* LED patterns, 20 slots of 50 ms = 1 s; bit i = LED on in slot i. */
static uint32_t led_pattern(safety_state_t st, ros_link_state_t link)
{
    switch (st) {
    case SAFETY_FAULT: return 0x55555;  /* 10 Hz flicker */
    case SAFETY_ESTOP: return 0x0000F;  /* short flash   */
    case SAFETY_ACTIVE:
    case SAFETY_STOPPING: return 0xFFFFF; /* solid        */
    default: break;
    }
    return link == ROS_LINK_CONNECTED ? 0x003FF /* 1 Hz, 50% */ : 0x00003; /* blip */
}

/*
 * Rollback guard: an OTA image boots in PENDING_VERIFY state; it is only
 * marked valid once the control loop has run cleanly for a while, otherwise
 * the bootloader rolls back to the previous image on the next reset.
 *
 * Flash access on core 0 makes ESP-IDF stall core 1 (cache disable + IPC),
 * i.e. it freezes the control loop for up to ~1 ms. So the OTA state is read
 * once at boot, before the loop starts, and the confirmation write is only
 * done while the robot is not moving.
 */
static bool s_pending_verify;

static void read_image_state_at_boot(void)
{
    esp_ota_img_states_t state;
    const esp_partition_t *running = esp_ota_get_running_partition();
    s_pending_verify = esp_ota_get_state_partition(running, &state) == ESP_OK && state == ESP_OTA_IMG_PENDING_VERIFY;
    if (s_pending_verify) {
        ESP_LOGW(TAG, "new firmware image: self-test running, will roll back unless healthy");
    }
}

static void confirm_image_if_healthy(const base_status_t *s)
{
    const bool stationary = s->state == SAFETY_IDLE || s->state == SAFETY_ESTOP || s->state == SAFETY_FAULT;
    if (!s_pending_verify || s->uptime_ms < 10000 || !stationary) {
        return;
    }
    s_pending_verify = false;
    if (s->state != SAFETY_FAULT && s->missed == 0) {
        ESP_LOGI(TAG, "self-test passed, marking firmware image valid");
        esp_ota_mark_app_valid_cancel_rollback();
    } else {
        ESP_LOGE(TAG, "self-test failed, rolling back");
        esp_ota_mark_app_invalid_rollback_and_reboot();
    }
}

static void status_task(void *arg)
{
#if CONFIG_MAIN_STATUS_LED_GPIO >= 0
    gpio_reset_pin(CONFIG_MAIN_STATUS_LED_GPIO);
    gpio_set_direction(CONFIG_MAIN_STATUS_LED_GPIO, GPIO_MODE_OUTPUT);
#endif
    safety_state_t last_state = SAFETY_IDLE;
    uint32_t last_faults = 0;
    int slot = 0;
    for (;;) {
        base_status_t s;
        base_controller_get_status(&s);
        ros_bridge_stats_t rs;
        ros_bridge_get_stats(&rs);

        /* The control task never logs (UART output costs ms); report here. */
        if (s.state != last_state || s.faults != last_faults) {
            ESP_LOGI(TAG, "safety: %s -> %s (faults 0x%02lx)", safety_state_name(last_state),
                     safety_state_name(s.state), (unsigned long)s.faults);
            last_state = s.state;
            last_faults = s.faults;
        }
        confirm_image_if_healthy(&s);

#if CONFIG_MAIN_STATUS_LED_GPIO >= 0
        gpio_set_level(CONFIG_MAIN_STATUS_LED_GPIO, (led_pattern(s.state, rs.state) >> slot) & 1);
#endif
        slot = (slot + 1) % 20;
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void app_main(void)
{
    const esp_app_desc_t *app = esp_app_get_description();
    ESP_LOGI(TAG, "%s %s (IDF %s)", app->project_name, app->version, app->idf_ver);

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    read_image_state_at_boot();

    /* Control first: the robot is safe (outputs off, IDLE) before any network exists. */
    ESP_ERROR_CHECK(base_controller_start());
    ESP_ERROR_CHECK(net_init());
    ESP_ERROR_CHECK(ros_bridge_start());
    xTaskCreatePinnedToCore(status_task, "status", 3072, NULL, 2, NULL, 0);
    ESP_ERROR_CHECK(app_console_start());
}
