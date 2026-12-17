/*
 * HW backend: TB6612FNG dual H-bridge + quadrature encoders.
 *
 *   PWMx  <- LEDC channel, 20 kHz (above hearing), 10-bit
 *   xIN1/xIN2 <- GPIO direction (1/0 fwd, 0/1 rev, 0/0 coast)
 *   STBY  <- GPIO, low = all outputs off (used for e-stop)
 *   encoders -> PCNT units in 4x quadrature mode with glitch filter; the
 *               16-bit hardware counter is extended in software via watch
 *               points at the limits (accum_count).
 */
#include "sdkconfig.h"

#if CONFIG_ROBOT_HAL_HW

#include <math.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/pulse_cnt.h"
#include "esp_check.h"
#include "esp_log.h"
#include "robot_hal.h"

static const char *TAG = "hal_hw";

#define PWM_FREQ_HZ 20000
#define PWM_RES LEDC_TIMER_10_BIT
#define PWM_MAX ((1 << 10) - 1)
#define PCNT_LIMIT 30000

typedef struct {
    int pwm_gpio, in1_gpio, in2_gpio, enc_a_gpio, enc_b_gpio;
    ledc_channel_t ledc_ch;
    bool invert;
    pcnt_unit_handle_t pcnt;
} wheel_hw_t;

static wheel_hw_t s_wheel[2] = {
    [HAL_WHEEL_LEFT] = {
        .pwm_gpio = CONFIG_ROBOT_HW_LEFT_PWM_GPIO,
        .in1_gpio = CONFIG_ROBOT_HW_LEFT_IN1_GPIO,
        .in2_gpio = CONFIG_ROBOT_HW_LEFT_IN2_GPIO,
        .enc_a_gpio = CONFIG_ROBOT_HW_LEFT_ENC_A_GPIO,
        .enc_b_gpio = CONFIG_ROBOT_HW_LEFT_ENC_B_GPIO,
        .ledc_ch = LEDC_CHANNEL_0,
        .invert = false,
    },
    /* Mirror-mounted motor: forward for the robot is reverse for the motor. */
    [HAL_WHEEL_RIGHT] = {
        .pwm_gpio = CONFIG_ROBOT_HW_RIGHT_PWM_GPIO,
        .in1_gpio = CONFIG_ROBOT_HW_RIGHT_IN1_GPIO,
        .in2_gpio = CONFIG_ROBOT_HW_RIGHT_IN2_GPIO,
        .enc_a_gpio = CONFIG_ROBOT_HW_RIGHT_ENC_A_GPIO,
        .enc_b_gpio = CONFIG_ROBOT_HW_RIGHT_ENC_B_GPIO,
        .ledc_ch = LEDC_CHANNEL_1,
        .invert = true,
    },
};

static float s_vbat;

static esp_err_t init_encoder(wheel_hw_t *w)
{
    const pcnt_unit_config_t unit_cfg = {
        .low_limit = -PCNT_LIMIT,
        .high_limit = PCNT_LIMIT,
        .flags.accum_count = true,
    };
    ESP_RETURN_ON_ERROR(pcnt_new_unit(&unit_cfg, &w->pcnt), TAG, "pcnt unit");
    const pcnt_glitch_filter_config_t filter = {.max_glitch_ns = 1000};
    ESP_RETURN_ON_ERROR(pcnt_unit_set_glitch_filter(w->pcnt, &filter), TAG, "filter");

    /* Two channels -> count every edge of A and B (4x decoding). */
    const pcnt_chan_config_t ch_a_cfg = {.edge_gpio_num = w->enc_a_gpio, .level_gpio_num = w->enc_b_gpio};
    const pcnt_chan_config_t ch_b_cfg = {.edge_gpio_num = w->enc_b_gpio, .level_gpio_num = w->enc_a_gpio};
    pcnt_channel_handle_t ch_a, ch_b;
    ESP_RETURN_ON_ERROR(pcnt_new_channel(w->pcnt, &ch_a_cfg, &ch_a), TAG, "chan a");
    ESP_RETURN_ON_ERROR(pcnt_new_channel(w->pcnt, &ch_b_cfg, &ch_b), TAG, "chan b");
    pcnt_channel_set_edge_action(ch_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(ch_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_channel_set_edge_action(ch_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(ch_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(w->pcnt, PCNT_LIMIT), TAG, "wp+");
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(w->pcnt, -PCNT_LIMIT), TAG, "wp-");
    ESP_RETURN_ON_ERROR(pcnt_unit_enable(w->pcnt), TAG, "enable");
    ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(w->pcnt), TAG, "clear");
    return pcnt_unit_start(w->pcnt);
}

static esp_err_t init_motor(wheel_hw_t *w)
{
    const gpio_config_t io = {
        .pin_bit_mask = (1ULL << w->in1_gpio) | (1ULL << w->in2_gpio),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io), TAG, "dir gpio");
    gpio_set_level(w->in1_gpio, 0);
    gpio_set_level(w->in2_gpio, 0);

    const ledc_channel_config_t ch = {
        .gpio_num = w->pwm_gpio,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = w->ledc_ch,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
    };
    return ledc_channel_config(&ch);
}

esp_err_t robot_hal_init(void)
{
    s_vbat = (float)CONFIG_ROBOT_BATTERY_MV / 1000.0f;

    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = PWM_RES,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer), TAG, "ledc timer");

    const gpio_config_t stby = {.pin_bit_mask = 1ULL << CONFIG_ROBOT_HW_STBY_GPIO, .mode = GPIO_MODE_OUTPUT};
    ESP_RETURN_ON_ERROR(gpio_config(&stby), TAG, "stby");
    gpio_set_level(CONFIG_ROBOT_HW_STBY_GPIO, 0);

    for (int i = 0; i < 2; i++) {
        ESP_RETURN_ON_ERROR(init_motor(&s_wheel[i]), TAG, "motor %d", i);
        ESP_RETURN_ON_ERROR(init_encoder(&s_wheel[i]), TAG, "encoder %d", i);
    }
    ESP_LOGI(TAG, "TB6612 + PCNT encoders ready, %.1f V, %d ticks/rev", s_vbat, CONFIG_ROBOT_ENCODER_TICKS_PER_REV);
    return ESP_OK;
}

void robot_hal_sim_step(float dt)
{
    (void)dt;
}

esp_err_t robot_hal_read_encoders(int32_t *left, int32_t *right)
{
    int counts[2];
    for (int i = 0; i < 2; i++) {
        ESP_RETURN_ON_ERROR(pcnt_unit_get_count(s_wheel[i].pcnt, &counts[i]), TAG, "count");
        if (s_wheel[i].invert) {
            counts[i] = -counts[i];
        }
    }
    *left = counts[HAL_WHEEL_LEFT];
    *right = counts[HAL_WHEEL_RIGHT];
    return ESP_OK;
}

static void drive_one(wheel_hw_t *w, float volts)
{
    if (w->invert) {
        volts = -volts;
    }
    float duty = fabsf(volts) / s_vbat;
    if (duty > 1.0f) {
        duty = 1.0f;
    }
    gpio_set_level(w->in1_gpio, volts > 0.0f);
    gpio_set_level(w->in2_gpio, volts < 0.0f);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, w->ledc_ch, (uint32_t)(duty * PWM_MAX + 0.5f));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, w->ledc_ch);
}

esp_err_t robot_hal_set_voltage(float left, float right)
{
    gpio_set_level(CONFIG_ROBOT_HW_STBY_GPIO, 1);
    drive_one(&s_wheel[HAL_WHEEL_LEFT], left);
    drive_one(&s_wheel[HAL_WHEEL_RIGHT], right);
    return ESP_OK;
}

esp_err_t robot_hal_disable(void)
{
    gpio_set_level(CONFIG_ROBOT_HW_STBY_GPIO, 0);
    for (int i = 0; i < 2; i++) {
        drive_one(&s_wheel[i], 0.0f);
    }
    return ESP_OK;
}

float robot_hal_battery_voltage(void)
{
    /* TODO(hw): measure through a divider on an ADC1 pin. */
    return s_vbat;
}

float robot_hal_ticks_per_rev(void)
{
    return (float)CONFIG_ROBOT_ENCODER_TICKS_PER_REV;
}

const char *robot_hal_backend_name(void)
{
    return "tb6612";
}

void robot_hal_sim_set_load(float left_nm, float right_nm)
{
    (void)left_nm;
    (void)right_nm;
}

void robot_hal_sim_get_truth(float *omega_l, float *omega_r, float *current_l, float *current_r)
{
    *omega_l = *omega_r = *current_l = *current_r = NAN;
}

#endif /* CONFIG_ROBOT_HAL_HW */
