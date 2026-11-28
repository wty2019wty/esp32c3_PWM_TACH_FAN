/**
 * @file fan_ctrl.h
 * @brief 风扇控制逻辑：开环占空比 / 闭环转速 PI 调节 / 停转保护
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 控制模式 */
typedef enum {
    FAN_MODE_OFF = 0,   /*!< 关闭输出，占空比 0% */
    FAN_MODE_MANUAL,    /*!< 固定占空比输出 */
    FAN_MODE_AUTO,      /*!< 闭环转速控制 */
} fan_mode_t;

/** 运行状态 */
typedef enum {
    FAN_STATE_IDLE = 0, /*!< 空闲 */
    FAN_STATE_SPINUP,   /*!< 全速起转中 */
    FAN_STATE_RUNNING,  /*!< 正常运转 */
    FAN_STATE_STALL,    /*!< 检测到停转/堵转 */
} fan_state_t;

/** 风扇完整状态快照 */
typedef struct {
    fan_mode_t   mode;          /*!< 当前控制模式 */
    fan_state_t  state;         /*!< 当前运行状态 */
    uint32_t     target_rpm;    /*!< 闭环目标转速 */
    uint32_t     rpm;           /*!< 实测转速 */
    float        duty;          /*!< 当前输出占空比 % */
    float        manual_duty;   /*!< 手动模式占空比 % */
    uint32_t     min_rpm;       /*!< 转速下限 */
    uint32_t     max_rpm;       /*!< 转速上限 */
    float        min_duty;      /*!< 维持运转的最低占空比 % */
    uint32_t     restart_count; /*!< 累计重启次数 */
    uint32_t     run_time_s;    /*!< 运行时长（秒） */
} fan_status_t;

/**
 * @brief 初始化控制模块并载入 NVS 中的配置
 *
 * @return ESP_OK 成功
 */
esp_err_t fan_ctrl_init(void);

/**
 * @brief 创建控制任务（内部完成上电起转）
 */
void fan_ctrl_start(void);

/** @brief 设置控制模式 */
void fan_ctrl_set_mode(fan_mode_t mode);

/** @brief 获取控制模式 */
fan_mode_t fan_ctrl_get_mode(void);

/** @brief 设置手动占空比（0~100%），不会自动切换模式 */
void fan_ctrl_set_manual_duty(float pct);

/** @brief 设置闭环目标转速（RPM），会被限制在 [min_rpm, max_rpm] 内 */
void fan_ctrl_set_target_rpm(uint32_t rpm);

/** @brief 设置可用的转速范围 */
void fan_ctrl_set_rpm_range(uint32_t min_rpm, uint32_t max_rpm);

/** @brief 获取状态快照（线程安全） */
void fan_ctrl_get_status(fan_status_t *out);

/** @brief 将当前配置写入 NVS */
esp_err_t fan_ctrl_save(void);

/** @brief 从 NVS 载入配置 */
esp_err_t fan_ctrl_load(void);

/** @brief 恢复出厂默认参数（不会自动保存） */
void fan_ctrl_reset_default(void);

/** @brief 模式枚举转字符串 */
const char *fan_mode_to_str(fan_mode_t mode);

/** @brief 状态枚举转字符串 */
const char *fan_state_to_str(fan_state_t state);

#ifdef __cplusplus
}
#endif
