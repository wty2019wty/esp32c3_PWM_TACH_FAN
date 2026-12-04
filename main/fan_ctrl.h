/**
 * @file fan_ctrl.h
 * @brief 风扇控制逻辑：开环占空比 / 基于校准点表的闭环 PID / 自动校准 / 停转保护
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
    FAN_STATE_IDLE = 0,  /*!< 空闲 */
    FAN_STATE_SPINUP,    /*!< 全速起转中 */
    FAN_STATE_RUNNING,   /*!< 正常运转 */
    FAN_STATE_STALL,     /*!< 检测到停转/堵转 */
    FAN_STATE_CALIBRATING, /*!< 自动校准中 */
} fan_state_t;

/**
 * @brief 校准点：某个占空比下测得的稳定转速
 *
 * 点表按转速升序保存，闭环时用相邻两点做线性插值得到前馈占空比。
 */
typedef struct {
    float    duty;  /*!< 占空比 % */
    uint32_t rpm;   /*!< 该占空比下的稳定转速 */
} fan_point_t;

/** 风扇完整状态快照 */
typedef struct {
    fan_mode_t   mode;          /*!< 当前控制模式 */
    fan_state_t  state;         /*!< 当前运行状态 */
    uint32_t     target_rpm;    /*!< 闭环目标转速 */
    uint32_t     rpm;           /*!< 实测转速 */
    float        duty;          /*!< 当前输出占空比 % */
    float        manual_duty;   /*!< 手动模式占空比 % */
    float        min_duty;      /*!< 维持运转的最低占空比 % */
    uint32_t     rpm_min;       /*!< 点表最小转速（闭环下限） */
    uint32_t     rpm_max;       /*!< 点表最大转速（闭环上限） */
    uint16_t     point_count;   /*!< 当前校准点数量 */
    bool         calibrating;   /*!< 是否正在自动校准 */
    uint8_t      cal_done;      /*!< 已完成采样的点数 */
    uint8_t      cal_total;     /*!< 本次校准总点数 */
    uint32_t     restart_count; /*!< 累计重启次数 */
    uint32_t     run_time_s;    /*!< 运行时长（秒） */
} fan_status_t;

/**
 * @brief 初始化控制模块并载入 NVS 中的配置与点表
 */
esp_err_t fan_ctrl_init(void);

/**
 * @brief 创建控制任务（内部完成上电起转）
 */
void fan_ctrl_start(void);

/** @brief 设置控制模式（校准期间会取消校准） */
void fan_ctrl_set_mode(fan_mode_t mode);

/** @brief 获取控制模式 */
fan_mode_t fan_ctrl_get_mode(void);

/** @brief 设置手动占空比（0~100%），不会自动切换模式 */
void fan_ctrl_set_manual_duty(float pct);

/** @brief 同时设置手动占空比并切换到 manual 模式（原子操作，避免中间态） */
void fan_ctrl_set_manual_mode(float pct);

/** @brief 设置闭环目标转速，会被限制在点表转速范围内 */
void fan_ctrl_set_target_rpm(uint32_t rpm);

/** @brief 同时设置闭环目标转速并切换到 auto 模式（原子操作，避免中间态） */
void fan_ctrl_set_auto_target(uint32_t rpm);

/** @brief 获取闭环 PID 增益（输出参数可为 NULL） */
void fan_ctrl_get_pid(float *kp, float *ki, float *kd);

/**
 * @brief 设置闭环 PID 增益并立即生效（会复位积分/微分状态）
 *
 * 参数必须为有限非负值（0 ~ 100），非法值被忽略。
 * 持久化需另行调用 fan_ctrl_save()。
 */
void fan_ctrl_set_pid(float kp, float ki, float kd);

/** @brief 获取状态快照（线程安全） */
void fan_ctrl_get_status(fan_status_t *out);

/** @brief 将模式/占空比/目标转速写入 NVS（点表单独即时保存） */
esp_err_t fan_ctrl_save(void);

/** @brief 从 NVS 载入配置 */
esp_err_t fan_ctrl_load(void);

/** @brief 恢复出厂默认参数，并重置点表 */
void fan_ctrl_reset_default(void);

/** @brief 模式枚举转字符串 */
const char *fan_mode_to_str(fan_mode_t mode);

/** @brief 状态枚举转字符串 */
const char *fan_state_to_str(fan_state_t state);

/* ---------------- 校准点表 ---------------- */

/** @brief 获取当前点数量 */
int fan_ctrl_get_point_count(void);

/**
 * @brief 读取指定索引的点
 *
 * @param index 0-based 索引
 * @param out   输出
 * @return true 读取成功
 */
bool fan_ctrl_get_point(int index, fan_point_t *out);

/**
 * @brief 手动添加/更新一个校准点
 *
 * 若已存在转速相近（±5 RPM）的点则更新其占空比，否则插入并按转速排序。
 * 修改后立即写入 NVS。
 *
 * @param duty 占空比 %
 * @param rpm  对应转速
 */
esp_err_t fan_ctrl_add_point(float duty, uint32_t rpm);

/**
 * @brief 删除指定索引的点
 *
 * 删除后若点表为空，则自动恢复出厂默认点表。
 *
 * @param index 0-based 索引
 */
esp_err_t fan_ctrl_del_point(int index);

/** @brief 恢复出厂默认点表并保存 */
void fan_ctrl_reset_points(void);

/**
 * @brief 获取点表对应的转速范围
 *
 * @param rpm_min 输出最小转速（可为 NULL）
 * @param rpm_max 输出最大转速（可为 NULL）
 */
void fan_ctrl_get_point_range(uint32_t *rpm_min, uint32_t *rpm_max);

/* ---------------- 自动校准 ---------------- */

/**
 * @brief 启动自动校准（异步执行，立即返回）
 *
 * 校准过程：先全速起转（FAN_CAL_SPINUP_MS），然后在 FAN_CAL_START_DUTY ~ 100%
 * 之间均匀取 samples 个点；每个点先开环稳定（首点 FAN_CAL_FIRST_SETTLE_MS，
 * 其余 FAN_CAL_SETTLE_MS），再以实测转速为目标闭环稳定
 * （FAN_CAL_CLOSED_SETTLE_MS），最后在闭环状态下采样求平均；
 * 完成后覆盖点表并保存。
 *
 * @param samples 采样点数，会限制在 [FAN_CAL_MIN_SAMPLES, FAN_CAL_MAX_SAMPLES]
 * @return ESP_OK 已启动；ESP_ERR_INVALID_STATE 正在校准或未初始化
 */
esp_err_t fan_ctrl_start_calibration(int samples);

/** @brief 是否正在自动校准 */
bool fan_ctrl_is_calibrating(void);

/** @brief 取消正在进行的自动校准（保留原有点表） */
void fan_ctrl_cancel_calibration(void);

#ifdef __cplusplus
}
#endif
