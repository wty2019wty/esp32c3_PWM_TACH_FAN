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

#include <math.h>

static const char *TAG = "fan_pwm";

/* 使用 LEDC 低速模式（ESP32-C3 只有低速模式） */
#define FAN_LEDC_MODE       LEDC_LOW_SPEED_MODE
#define FAN_LEDC_TIMER      LEDC_TIMER_0
#define FAN_LEDC_CHANNEL    LEDC_CHANNEL_0

/* 由 FAN_PWM_DUTY_BITS 推导 LEDC 分辨率，避免宏与硬件配置脱钩 */
#if FAN_PWM_DUTY_BITS == 8
#define FAN_LEDC_RESOLUTION  LEDC_TIMER_8_BIT
#elif FAN_PWM_DUTY_BITS == 9
#define FAN_LEDC_RESOLUTION  LEDC_TIMER_9_BIT
#elif FAN_PWM_DUTY_BITS == 10
#define FAN_LEDC_RESOLUTION  LEDC_TIMER_10_BIT
#elif FAN_PWM_DUTY_BITS == 11
#define FAN_LEDC_RESOLUTION  LEDC_TIMER_11_BIT
#elif FAN_PWM_DUTY_BITS == 12
#define FAN_LEDC_RESOLUTION  LEDC_TIMER_12_BIT
#elif FAN_PWM_DUTY_BITS == 13
#define FAN_LEDC_RESOLUTION  LEDC_TIMER_13_BIT
#elif FAN_PWM_DUTY_BITS == 14
#define FAN_LEDC_RESOLUTION  LEDC_TIMER_14_BIT
#else
#error "FAN_PWM_DUTY_BITS 必须为 8 ~ 14"
#endif

static volatile float s_duty_pct = 0.0f;

esp_err_t fan_pwm_init(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode      = FAN_LEDC_MODE,
        .duty_resolution = FAN_LEDC_RESOLUTION,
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
    /* NaN/Inf 进入占空比换算会产生未定义行为，直接按 0 处理 */
    if (!isfinite(percent)) {
        percent = 0.0f;
    }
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

    /*
     * 直接设置并立即更新。注意不要使用 ledc_set_duty_and_update()：
     * 该接口在 ESP-IDF v6.x 中依赖 LEDC fade 服务，未安装时会直接报错。
     * 本驱动的调用方只有控制任务，不存在并发写同一通道的情况。
     */
    if (ledc_set_duty(FAN_LEDC_MODE, FAN_LEDC_CHANNEL, duty) == ESP_OK) {
        ledc_update_duty(FAN_LEDC_MODE, FAN_LEDC_CHANNEL);
    }
}

float fan_pwm_get_duty(void)
{
    return s_duty_pct;
}
