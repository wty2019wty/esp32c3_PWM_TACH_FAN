/**
 * @file pid.c
 * @brief 通用 PID 控制器实现（移植自 stm32f103 工程，适配见 pid.h 头注释）
 */
#include "pid.h"

#include <stddef.h>

void PID_Init(PID_Handle_t *pid, float kp, float ki, float kd,
              float out_limit, float integrator_limit, float derivativeFilterAlpha)
{
    if (pid == NULL) {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->integrator = 0.0f;
    pid->prevMeasurement = 0.0f;
    pid->prevDerivative = 0.0f;
    pid->primed = 0;

    pid->outMin = -out_limit;
    pid->outMax = out_limit;

    pid->integratorMin = -integrator_limit;
    pid->integratorMax = integrator_limit;

    pid->derivativeFilterAlpha = derivativeFilterAlpha;
    pid->pErrLimit = 0.0f;
}

void PID_SetOutputLimits(PID_Handle_t *pid, float out_min, float out_max)
{
    if (pid == NULL) {
        return;
    }
    if (out_min > out_max) {
        float tmp = out_min;
        out_min = out_max;
        out_max = tmp;
    }
    pid->outMin = out_min;
    pid->outMax = out_max;
}

void PID_SetIntegrator(PID_Handle_t *pid, float value)
{
    if (pid == NULL) {
        return;
    }
    if (value > pid->integratorMax) {
        value = pid->integratorMax;
    }
    if (value < pid->integratorMin) {
        value = pid->integratorMin;
    }
    pid->integrator = value;
}

void PID_Reset(PID_Handle_t *pid)
{
    if (pid == NULL) {
        return;
    }
    pid->integrator = 0.0f;
    pid->prevMeasurement = 0.0f;
    pid->prevDerivative = 0.0f;
    pid->primed = 0;
}

/**
 * brief 计算 PID 控制输出
 * PID_Handle_t *pid: PID 控制器句柄，包含 PID 参数和状态
 * float setpoint: 目标值
 * float measurement: 当前测量值
 * float dt: 上次调用到现在的时间间隔，单位秒
 */
float PID_Update(PID_Handle_t *pid, float setpoint, float measurement, float dt)
{
    if (pid == NULL || dt <= 0.0f) {
        return 0.0f;
    }

    float error = setpoint - measurement;

    /* 比例项误差限幅：大误差时输出不应猛打（pErrLimit = 0 表示不限幅） */
    float err_p = error;
    if (pid->pErrLimit > 0.0f) {
        if (err_p > pid->pErrLimit) {
            err_p = pid->pErrLimit;
        } else if (err_p < -pid->pErrLimit) {
            err_p = -pid->pErrLimit;
        }
    }

    /* Proportional term */
    float P = pid->kp * err_p;

    /* Integrator（先记录累加前的值，输出饱和时回退，配合限幅双重抗饱和） */
    float integ_before = pid->integrator;
    pid->integrator += error * dt * pid->ki;
    if (pid->integrator > pid->integratorMax) {
        pid->integrator = pid->integratorMax;
    }
    if (pid->integrator < pid->integratorMin) {
        pid->integrator = pid->integratorMin;
    }
    float I = pid->integrator;

    /*
     * Derivative (on measurement) to avoid derivative kick on setpoint changes
     * 微分作用于测量值，设定值突变不会产生微分冲击
     */
    float derivative = 0.0f;
    if (pid->primed) {
        float measurementDiff = measurement - pid->prevMeasurement;
        derivative = -pid->kd * (measurementDiff / dt);
    } else {
        /* 复位后首个测量值没有历史可比，跳过微分避免冲击 */
        pid->primed = 1;
    }

    /* derivative low-pass filter (simple first-order) 微分一阶低通滤波 */
    derivative = pid->derivativeFilterAlpha * derivative +
                 (1.0f - pid->derivativeFilterAlpha) * pid->prevDerivative;
    pid->prevDerivative = derivative;

    float output = P + I + derivative;

    /* Output saturation + 条件积分抗饱和：输出饱和且误差同向时回退本周期积分 */
    if (output > pid->outMax) {
        output = pid->outMax;
        if (error > 0.0f) {
            pid->integrator = integ_before;
        }
    } else if (output < pid->outMin) {
        output = pid->outMin;
        if (error < 0.0f) {
            pid->integrator = integ_before;
        }
    }

    pid->prevMeasurement = measurement;

    return output;
}
