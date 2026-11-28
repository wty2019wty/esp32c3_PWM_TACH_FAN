/**
 * @file fan_pwm.c
 * @brief 4 线风扇 PWM 输出驱动（LEDC 实现）
 *
 * 4 线风扇的 PWM 输入为高电平有效：占空比越高，风扇转速越高。
 * 采用 25kHz 开关频率，避开可听噪声频段，同时符合 Intel 风扇规范。
 */
#include "fan_pwm.h"

#include "fan_cfg.h"
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "fan_pwm";

/* 使用 LEDC 低俗模式（ESP32-C3 只有低速模式） */
#define FAN_LEDC_MODE       LEDC_LOW_SPEED_MODE
#define FAN_LEDC_TIMER      LEDC_TIMER_0
#define FAN_LEDC_CHANNEL    LEDC_CHANNEL_0

static volatile float s_duty_pct = 0.0f;

esp_err_t fan_pwm_init(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode      = FAN_LEDC_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num       = FAN_LEDC_TIMER,
        .freq_hz         = FAN_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };

    esp_err_t err = ledc_timer_config(&timer_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LEDC 定时器配置失败: %s", esp_err_to_name(err));
        return err;
    }

    ledc_channel_config_t ch_cfg = {
        .gpio_num   = FAN_PWM_GPIO,
        .speed_mode = FAN_LEDC_MODE,
        .channel    = FAN_LEDC_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = FAN_LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };

    err = ledc_channel_config(&ch_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LEDC 通道配置失败: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "PWM 已就绪: GPIO%d, %d Hz, %d 位分辨率",
             FAN_PWM_GPIO, FAN_PWM_FREQ_HZ, FAN_PWM_DUTY_BITS);
    return ESP_OK;
}

void fan_pwm_set_duty(float percent)
{
    if (percent < 0.0f) {
        percent = 0.0f;
    } else if (percent > 100.0f) {
        percent = 100.0f;
    }

    s_duty_pct = percent;

    uint32_t duty = (uint32_t)(percent * (float)FAN_PWM_DUTY_MAX / 100.0f + 0.5f);
    if (duty > FAN_PWM_DUTY_MAX) {
        duty = FAN_PWM_DUTY_MAX;
    }

    /* 线程安全版本，可在任意任务中调用 */
    ledc_set_duty_and_update(FAN_LEDC_MODE, FAN_LEDC_CHANNEL, duty, 0);
}

float fan_pwm_get_duty(void)
{
    return s_duty_pct;
}
