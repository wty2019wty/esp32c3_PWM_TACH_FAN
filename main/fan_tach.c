/**
 * @file fan_tach.c
 * @brief 4 线风扇 TACH 转速反馈采集（GPIO 中断 + 脉冲周期法测速）
 *
 * 说明：ESP-IDF v6.1 已不再为 ESP32-C3 提供 PCNT 外设支持，因此这里改用
 * GPIO 下降沿中断计数。TACH 为开集电极输出，空闲时被上拉为高电平，
 * 风扇每转产生 FAN_TACH_PULSES_PER_REV 个下降沿脉冲。TACH 频率最高约
 * 200Hz，中断负载很低。
 *
 * 测速采用「脉冲周期法」：ISR 记录相邻脉冲的时间差，按控制周期求平均
 * 脉冲间隔后换算转速：
 *
 *   RPM = 60e6 / (平均脉冲间隔 µs × 每转脉冲数)
 *
 * 相比计数法 ±1 脉冲的量化误差（1 秒窗口下约 ±30 RPM），周期法的精度只
 * 受时间戳抖动（µs 级）和脉冲间隔不均匀影响，误差通常 < 0.5%，且没有
 * 1 秒滑动窗口的响应滞后。
 *
 * 回退路径：当一个控制周期内没有捕获到完整脉冲间隔时（极低速、刚起转、
 * 停转衰减），退回 1 秒滑动窗口计数法，保证停转检测等逻辑行为不变。
 */
#include "fan_tach.h"

#include "fan_cfg.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#include <string.h>

static const char *TAG = "fan_tach";

/* 中断内累加的脉冲计数与脉冲间隔统计，受临界区保护 */
static volatile uint32_t s_pulse_cnt = 0;
static volatile uint32_t s_delta_sum_us = 0;  /* 本周期内有效脉冲间隔之和（µs） */
static volatile uint32_t s_delta_cnt = 0;     /* 本周期内有效脉冲间隔数 */
static portMUX_TYPE      s_isr_mux = portMUX_INITIALIZER_UNLOCKED;

/* 上一次有效脉冲的时间戳（微秒），用于 ISR 内软件毛刺滤波与周期测量 */
static int64_t s_last_pulse_us = 0;
/* 最小脉冲间隔（微秒），小于该间隔的重复边沿视为毛刺 */
#define FAN_TACH_GLITCH_US  ((FAN_TACH_GLITCH_NS + 999) / 1000)

/* 滑动窗口：保存最近若干个控制周期的脉冲数（周期法不可用时的回退） */
static uint32_t s_hist[FAN_TACH_WINDOW_SLOTS];
static int      s_hist_idx = 0;
static int      s_hist_cnt = 0;
static uint32_t s_last_pulses = 0;

/**
 * @brief TACH 下降沿中断：毛刺过滤 + 计数 + 间隔测量，保持 ISR 尽量短
 */
static void IRAM_ATTR fan_tach_isr(void *arg)
{
    (void)arg;
    int64_t now = esp_timer_get_time();

    portENTER_CRITICAL_ISR(&s_isr_mux);
    if (now - s_last_pulse_us >= (int64_t)FAN_TACH_GLITCH_US) {
        if (s_last_pulse_us != 0) {
            int64_t delta = now - s_last_pulse_us;
            /*
             * 间隔过长说明风扇接近停转或刚从停转恢复，该间隔不反映当前转速，
             * 丢弃后重新开始周期测量，避免把平均周期拉偏。
             */
            if (delta <= (int64_t)FAN_TACH_MAX_PERIOD_US) {
                s_delta_sum_us += (uint32_t)delta;
                s_delta_cnt++;
            }
        }
        s_last_pulse_us = now;
        s_pulse_cnt++;
    }
    portEXIT_CRITICAL_ISR(&s_isr_mux);
}

esp_err_t fan_tach_init(void)
{
    esp_err_t err;

    /* TACH 为开集电极输出，必须启用上拉（建议外部再并一个 10k 上拉增强抗干扰） */
    gpio_config_t io_cfg = {
        .pin_bit_mask = 1ULL << FAN_TACH_GPIO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_NEGEDGE,
    };
    err = gpio_config(&io_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO 配置失败: %s", esp_err_to_name(err));
        return err;
    }

    /* 允许多个模块共用 GPIO 中断服务，若已被安装则跳过 */
    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "中断服务安装失败: %s", esp_err_to_name(err));
        return err;
    }

    err = gpio_isr_handler_add(FAN_TACH_GPIO, fan_tach_isr, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "TACH 中断注册失败: %s", esp_err_to_name(err));
        return err;
    }

    memset(s_hist, 0, sizeof(s_hist));
    s_hist_idx = 0;
    s_hist_cnt = 0;
    s_last_pulses = 0;

    portENTER_CRITICAL(&s_isr_mux);
    s_pulse_cnt = 0;
    s_delta_sum_us = 0;
    s_delta_cnt = 0;
    s_last_pulse_us = 0;
    portEXIT_CRITICAL(&s_isr_mux);

    ESP_LOGI(TAG, "TACH 已就绪: GPIO%d, 每转 %d 脉冲, 周期法测速, 毛刺滤波 %d ns",
             FAN_TACH_GPIO, FAN_TACH_PULSES_PER_REV, FAN_TACH_GLITCH_NS);
    return ESP_OK;
}

void fan_tach_reset(void)
{
    portENTER_CRITICAL(&s_isr_mux);
    s_pulse_cnt = 0;
    s_delta_sum_us = 0;
    s_delta_cnt = 0;
    s_last_pulse_us = 0;
    portEXIT_CRITICAL(&s_isr_mux);

    memset(s_hist, 0, sizeof(s_hist));
    s_hist_idx = 0;
    s_hist_cnt = 0;
    s_last_pulses = 0;
}

uint32_t fan_tach_update(void)
{
    uint32_t raw;
    uint32_t delta_sum;
    uint32_t delta_cnt;

    portENTER_CRITICAL(&s_isr_mux);
    raw = s_pulse_cnt;
    s_pulse_cnt = 0;
    delta_sum = s_delta_sum_us;
    s_delta_sum_us = 0;
    delta_cnt = s_delta_cnt;
    s_delta_cnt = 0;
    portEXIT_CRITICAL(&s_isr_mux);

    s_last_pulses = raw;

    /* 滑动窗口始终维护，作为周期法的回退与停转时读数衰减的依据 */
    s_hist[s_hist_idx] = raw;
    s_hist_idx = (s_hist_idx + 1) % FAN_TACH_WINDOW_SLOTS;
    if (s_hist_cnt < FAN_TACH_WINDOW_SLOTS) {
        s_hist_cnt++;
    }

    float rpm;

    if (delta_cnt > 0 && delta_sum > 0) {
        /* 周期法：RPM = 60e6 / (平均脉冲间隔 µs × 每转脉冲数) */
        float avg_us = (float)delta_sum / (float)delta_cnt;
        rpm = 60000000.0f / (avg_us * (float)FAN_TACH_PULSES_PER_REV);
    } else {
        /* 回退：1 秒滑动窗口计数法 */
        uint32_t total = 0;
        for (int i = 0; i < s_hist_cnt; i++) {
            total += s_hist[i];
        }
        float window_s = (float)s_hist_cnt * ((float)FAN_CTRL_PERIOD_MS / 1000.0f);
        rpm = (float)total * 60.0f / (window_s * (float)FAN_TACH_PULSES_PER_REV);
    }

    return (uint32_t)(rpm + 0.5f);
}

uint32_t fan_tach_get_last_pulses(void)
{
    return s_last_pulses;
}
