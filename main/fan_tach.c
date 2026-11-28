/**
 * @file fan_tach.c
 * @brief 4 线风扇 TACH 转速反馈采集（PCNT 硬件计数实现）
 *
 * TACH 信号为开集电极输出，空闲时被上拉为高电平，风扇每转产生
 * FAN_TACH_PULSES_PER_REV 个下降沿脉冲。这里用 PCNT 外设统计下降沿数量，
 * 再按滑动窗口换算成 RPM，避免软件中断计数带来的 CPU 占用与抖动。
 */
#include "fan_tach.h"

#include "fan_cfg.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_log.h"

#include <string.h>

static const char *TAG = "fan_tach";

/** PCNT 计数器上限，控制周期内脉冲数远小于该值即可 */
#define FAN_PCNT_HIGH_LIMIT     10000

static pcnt_unit_handle_t    s_unit = NULL;
static pcnt_channel_handle_t s_chan = NULL;

/* 滑动窗口：保存最近若干个控制周期的脉冲数 */
static uint32_t s_hist[FAN_TACH_WINDOW_SLOTS];
static int      s_hist_idx = 0;
static int      s_hist_cnt = 0;
static uint32_t s_last_pulses = 0;

esp_err_t fan_tach_init(void)
{
    esp_err_t err;

    /* TACH 为开集电极输出，必须启用上拉（建议外部再并一个 10k 上拉增强抗干扰） */
    gpio_config_t io_cfg = {
        .pin_bit_mask = 1ULL << FAN_TACH_GPIO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    err = gpio_config(&io_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO 配置失败: %s", esp_err_to_name(err));
        return err;
    }

    pcnt_unit_config_t unit_cfg = {
        .group_id  = 0,
        .clk_src   = PCNT_CLK_SRC_DEFAULT,
        .low_limit = -1,
        .high_limit = FAN_PCNT_HIGH_LIMIT,
        .flags.accum_count = 0,
    };
    err = pcnt_new_unit(&unit_cfg, &s_unit);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PCNT 单元创建失败: %s", esp_err_to_name(err));
        return err;
    }

    /* 滤掉 1us 以下的毛刺，避免干扰误计数 */
    pcnt_glitch_filter_config_t filter_cfg = {
        .max_glitch_ns = FAN_TACH_GLITCH_NS,
    };
    err = pcnt_unit_set_glitch_filter(s_unit, &filter_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PCNT 毛刺滤波配置失败: %s", esp_err_to_name(err));
        return err;
    }

    pcnt_chan_config_t chan_cfg = {
        .edge_gpio_num  = FAN_TACH_GPIO,
        .level_gpio_num = -1,
    };
    err = pcnt_new_channel(s_unit, &chan_cfg, &s_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PCNT 通道创建失败: %s", esp_err_to_name(err));
        return err;
    }

    /* 上升沿保持计数不变，下降沿计数 +1（一个下降沿对应一个 TACH 脉冲） */
    err = pcnt_channel_set_edge_action(s_chan,
                                       PCNT_CHANNEL_EDGE_ACTION_HOLD,
                                       PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PCNT 边沿动作配置失败: %s", esp_err_to_name(err));
        return err;
    }

    err = pcnt_unit_enable(s_unit);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PCNT 单元使能失败: %s", esp_err_to_name(err));
        return err;
    }

    err = pcnt_unit_clear_count(s_unit);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PCNT 计数清零失败: %s", esp_err_to_name(err));
        return err;
    }

    err = pcnt_unit_start(s_unit);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PCNT 单元启动失败: %s", esp_err_to_name(err));
        return err;
    }

    memset(s_hist, 0, sizeof(s_hist));
    s_hist_idx = 0;
    s_hist_cnt = 0;

    ESP_LOGI(TAG, "TACH 已就绪: GPIO%d, 每转 %d 脉冲, 1 秒滑动窗口",
             FAN_TACH_GPIO, FAN_TACH_PULSES_PER_REV);
    return ESP_OK;
}

void fan_tach_reset(void)
{
    if (s_unit) {
        pcnt_unit_clear_count(s_unit);
    }
    memset(s_hist, 0, sizeof(s_hist));
    s_hist_idx = 0;
    s_hist_cnt = 0;
    s_last_pulses = 0;
}

uint32_t fan_tach_update(void)
{
    if (!s_unit) {
        return 0;
    }

    int raw = 0;
    if (pcnt_unit_get_count(s_unit, &raw) != ESP_OK || raw < 0) {
        raw = 0;
    }
    /* 读取后立即清零，开始下一个采样周期 */
    pcnt_unit_clear_count(s_unit);

    s_last_pulses = (uint32_t)raw;

    s_hist[s_hist_idx] = (uint32_t)raw;
    s_hist_idx = (s_hist_idx + 1) % FAN_TACH_WINDOW_SLOTS;
    if (s_hist_cnt < FAN_TACH_WINDOW_SLOTS) {
        s_hist_cnt++;
    }

    if (s_hist_cnt == 0) {
        return 0;
    }

    uint32_t total = 0;
    for (int i = 0; i < s_hist_cnt; i++) {
        total += s_hist[i];
    }

    /* RPM = 脉冲总数 / 每转脉冲数 / 窗口秒数 * 60 */
    float window_s = (float)s_hist_cnt * ((float)FAN_CTRL_PERIOD_MS / 1000.0f);
    float rpm = (float)total * 60.0f / (window_s * (float)FAN_TACH_PULSES_PER_REV);

    return (uint32_t)(rpm + 0.5f);
}

uint32_t fan_tach_get_last_pulses(void)
{
    return s_last_pulses;
}
