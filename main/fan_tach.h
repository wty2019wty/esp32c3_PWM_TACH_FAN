/**
 * @file fan_tach.h
 * @brief 4 线风扇 TACH 转速反馈采集（PCNT 硬件计数）
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化 TACH 采集
 *
 * 配置 GPIO2 为上拉输入，使用 PCNT 单元 0 / 通道 0 对下降沿计数，
 * 并开启 1us 毛刺滤波。
 *
 * @return ESP_OK 成功，其它为失败
 */
esp_err_t fan_tach_init(void);

/**
 * @brief 清零计数器与滑动窗口
 *
 * 风扇重新起转前后调用，避免把起转阶段累积的脉冲算进窗口。
 */
void fan_tach_reset(void);

/**
 * @brief 按控制周期采样一次并返回滑动窗口内的平均转速
 *
 * 应在固定的控制周期（FAN_CTRL_PERIOD_MS）内调用，内部维护 1 秒滑动窗口。
 *
 * @return 转速，单位 RPM
 */
uint32_t fan_tach_update(void);

/**
 * @brief 获取最近一个采样周期内的脉冲数
 *
 * 主要用于调试观察 TACH 信号是否正常。
 *
 * @return 脉冲数
 */
uint32_t fan_tach_get_last_pulses(void);

#ifdef __cplusplus
}
#endif
