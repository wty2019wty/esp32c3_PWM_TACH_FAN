/**
 * @file fan_pwm.h
 * @brief 4 线风扇 PWM 输出驱动（LEDC）
 */
#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化 PWM 输出通道
 *
 * 配置 GPIO1 输出 25kHz、10 位分辨率的 PWM，占用 LEDC 定时器 0 / 通道 0。
 *
 * @return ESP_OK 成功，其它为失败
 */
esp_err_t fan_pwm_init(void);

/**
 * @brief 设置 PWM 占空比
 *
 * 占空比会被限制在 0 ~ 100 之间。参数相同则重复调用也会刷新硬件。
 *
 * @param percent 占空比，单位 %，0 表示输出常低
 */
void fan_pwm_set_duty(float percent);

/**
 * @brief 获取当前占空比设定值
 *
 * @return 占空比，单位 %
 */
float fan_pwm_get_duty(void);

#ifdef __cplusplus
}
#endif
