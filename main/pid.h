/**
 * @file pid.h
 * @brief 通用 PID 控制器（移植自 stm32f103 工程的 pid.c/pid.h）
 *
 * 算法特性：
 *   - 比例 + 积分 + 微分（PID）；
 *   - 微分作用于测量值（derivative on measurement），设定值突变不产生微分冲击；
 *   - 微分项一阶低通滤波，抑制测量噪声；
 *   - 积分限幅，且输出饱和时回退本周期积分累加（条件积分，抗积分饱和）；
 *   - 可选比例项误差限幅，避免大误差时输出猛打。
 *
 * 相对参考实现的适配（面向风扇对象）：
 *   1. 输出限幅支持非对称区间（PID_SetOutputLimits），适配占空比 0~100%；
 *   2. 抗饱和在积分限幅之外增加了条件积分回退；
 *   3. 新增可选比例项误差限幅 pErrLimit（0 = 不限幅）；
 *   4. PID_Reset 后首个测量值跳过微分，避免复位后产生微分冲击。
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float kp;       /*!< 比例增益 */
    float ki;       /*!< 积分增益 */
    float kd;       /*!< 微分增益 */

    float integrator;          /*!< 积分器状态 */
    float prevMeasurement;     /*!< 上一次测量值（微分项用） */
    float prevDerivative;      /*!< 上一次微分值（低通滤波用） */
    uint8_t primed;            /*!< 是否已收到首个测量值（跳过首次微分） */

    float outMin;              /*!< 输出下限 */
    float outMax;              /*!< 输出上限 */

    float integratorMin;       /*!< 积分器下限（抗积分饱和） */
    float integratorMax;       /*!< 积分器上限（抗积分饱和） */

    float derivativeFilterAlpha; /*!< 微分滤波系数（0..1），1 表示不滤波 */
    float pErrLimit;             /*!< 比例项误差限幅（同上/下对称，0 = 不限幅） */
} PID_Handle_t;

/**
 * @brief 初始化 PID 控制器（输出限幅为对称 ±out_limit）
 *
 * @param pid                   控制器句柄
 * @param kp                    比例增益
 * @param ki                    积分增益
 * @param kd                    微分增益
 * @param out_limit             输出限幅（对称 ±，可用 PID_SetOutputLimits 覆盖）
 * @param integrator_limit      积分限幅（对称 ±）
 * @param derivativeFilterAlpha 微分滤波系数（0..1），1 表示不滤波
 */
void PID_Init(PID_Handle_t *pid, float kp, float ki, float kd,
              float out_limit, float integrator_limit, float derivativeFilterAlpha);

/**
 * @brief 设置非对称输出限幅（自动保证 out_min <= out_max）
 */
void PID_SetOutputLimits(PID_Handle_t *pid, float out_min, float out_max);

/**
 * @brief 直接设置积分器（钳位到积分限幅内），用于无扰切换
 */
void PID_SetIntegrator(PID_Handle_t *pid, float value);

/**
 * @brief 重置 PID 运行状态（积分器、微分历史）
 */
void PID_Reset(PID_Handle_t *pid);

/**
 * @brief 计算 PID 控制输出
 *
 * @param pid         控制器句柄
 * @param setpoint    设定值
 * @param measurement 当前测量值
 * @param dt          距上次调用的时间间隔（秒），必须 > 0
 * @return 控制输出（已限幅）
 */
float PID_Update(PID_Handle_t *pid, float setpoint, float measurement, float dt);

#ifdef __cplusplus
}
#endif
