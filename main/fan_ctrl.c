/**
 * @file fan_ctrl.c
 * @brief 风扇控制任务：模式调度、闭环 PI、停转保护与配置持久化
 *
 * 控制流程（周期 FAN_CTRL_PERIOD_MS）：
 *   1. 采样 TACH 得到实测转速；
 *   2. 按当前模式计算目标占空比（关断 / 手动 / 闭环 PI）；
 *   3. 做停转检测，必要时触发全速重启；
 *   4. 写入 PWM。
 */
#include "fan_ctrl.h"

#include "fan_cfg.h"
#include "fan_pwm.h"
#include "fan_tach.h"

#include <string.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

static const char *TAG = "fan_ctrl";

#define FAN_NVS_NAMESPACE   "fan_cfg"
#define FAN_TASK_STACK      4096
#define FAN_TASK_PRIO       5
#define FAN_LOG_INTERVAL    20  /* 20 x 250ms = 5 秒打印一次状态 */

static fan_status_t      s_st;
static SemaphoreHandle_t s_lock = NULL;
static TaskHandle_t      s_task = NULL;

/* 控制器内部运行变量 */
static float    s_integ = 0.0f;
static int      s_spinup_ticks = 0;
static int      s_stall_ticks = 0;
static int      s_restart_fail = 0;
static int64_t  s_boot_us = 0;
static bool     s_protected = false;  /* 停转保护已触发 */

static void set_defaults(void)
{
    memset(&s_st, 0, sizeof(s_st));
    s_st.mode        = (fan_mode_t)FAN_DEFAULT_MODE_MANUAL;
    s_st.state       = FAN_STATE_IDLE;
    s_st.manual_duty = FAN_DEFAULT_DUTY_PCT;
    s_st.target_rpm  = FAN_DEFAULT_TARGET_RPM;
    s_st.min_rpm     = FAN_DEFAULT_MIN_RPM;
    s_st.max_rpm     = FAN_DEFAULT_MAX_RPM;
    s_st.min_duty    = FAN_DEFAULT_MIN_DUTY;
    s_st.duty        = 0.0f;
}

esp_err_t fan_ctrl_load(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(FAN_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        /* 首次运行，保留默认值即可 */
        return ESP_OK;
    }
    if (err != ESP_OK) {
        return err;
    }

    uint8_t  u8;
    uint16_t u16;
    uint32_t u32;

    if (nvs_get_u8(handle, "mode", &u8) == ESP_OK && u8 <= FAN_MODE_AUTO) {
        s_st.mode = (fan_mode_t)u8;
    }
    if (nvs_get_u16(handle, "man_duty", &u16) == ESP_OK) {
        s_st.manual_duty = (float)u16 / 10.0f;
    }
    if (nvs_get_u32(handle, "target", &u32) == ESP_OK) {
        s_st.target_rpm = u32;
    }
    if (nvs_get_u32(handle, "min_rpm", &u32) == ESP_OK) {
        s_st.min_rpm = u32;
    }
    if (nvs_get_u32(handle, "max_rpm", &u32) == ESP_OK) {
        s_st.max_rpm = u32;
    }
    if (nvs_get_u16(handle, "min_duty", &u16) == ESP_OK) {
        s_st.min_duty = (float)u16 / 10.0f;
    }

    nvs_close(handle);

    /* 简单的一致性纠正 */
    if (s_st.max_rpm <= s_st.min_rpm) {
        s_st.min_rpm = FAN_DEFAULT_MIN_RPM;
        s_st.max_rpm = FAN_DEFAULT_MAX_RPM;
    }
    if (s_st.min_rpm < 100) {
        s_st.min_rpm = 100;
    }
    if (s_st.max_rpm > 20000) {
        s_st.max_rpm = 20000;
    }
    if (s_st.target_rpm < s_st.min_rpm) {
        s_st.target_rpm = s_st.min_rpm;
    }
    if (s_st.target_rpm > s_st.max_rpm) {
        s_st.target_rpm = s_st.max_rpm;
    }
    if (s_st.manual_duty < 0.0f || s_st.manual_duty > 100.0f) {
        s_st.manual_duty = FAN_DEFAULT_DUTY_PCT;
    }
    if (s_st.min_duty < 0.0f || s_st.min_duty > 100.0f) {
        s_st.min_duty = FAN_DEFAULT_MIN_DUTY;
    }

    return ESP_OK;
}

esp_err_t fan_ctrl_save(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(FAN_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    err = nvs_set_u8(handle, "mode", (uint8_t)s_st.mode);
    if (err == ESP_OK) {
        err = nvs_set_u16(handle, "man_duty",
                          (uint16_t)(s_st.manual_duty * 10.0f + 0.5f));
    }
    if (err == ESP_OK) {
        err = nvs_set_u32(handle, "target", s_st.target_rpm);
    }
    if (err == ESP_OK) {
        err = nvs_set_u32(handle, "min_rpm", s_st.min_rpm);
    }
    if (err == ESP_OK) {
        err = nvs_set_u32(handle, "max_rpm", s_st.max_rpm);
    }
    if (err == ESP_OK) {
        err = nvs_set_u16(handle, "min_duty",
                          (uint16_t)(s_st.min_duty * 10.0f + 0.5f));
    }
    xSemaphoreGive(s_lock);

    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "配置已保存到 NVS");
    } else {
        ESP_LOGE(TAG, "保存配置失败: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t fan_ctrl_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        return ESP_ERR_NO_MEM;
    }

    set_defaults();

    esp_err_t err = fan_ctrl_load();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "读取 NVS 配置失败(%s)，使用默认值", esp_err_to_name(err));
    }

    ESP_LOGI(TAG, "配置: mode=%s duty=%.1f%% target=%" PRIu32 "rpm range=%" PRIu32 "~%" PRIu32 "rpm",
             fan_mode_to_str(s_st.mode), s_st.manual_duty, s_st.target_rpm,
             s_st.min_rpm, s_st.max_rpm);
    return ESP_OK;
}

/* ---------------- 模式/参数设置接口 ---------------- */

void fan_ctrl_set_mode(fan_mode_t mode)
{
    if (mode > FAN_MODE_AUTO || s_lock == NULL) {
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);

    fan_mode_t old = s_st.mode;
    if (old != mode) {
        s_st.mode = mode;
        s_stall_ticks = 0;
        s_restart_fail = 0;
        s_integ = 0.0f;
        s_protected = false;

        /* 从停机状态恢复时补一次全速起转脉冲 */
        if (old == FAN_MODE_OFF && mode != FAN_MODE_OFF) {
            s_spinup_ticks = FAN_RESTART_SPINUP_MS / FAN_CTRL_PERIOD_MS;
        }
        if (mode == FAN_MODE_OFF) {
            s_spinup_ticks = 0;
        }

        ESP_LOGI(TAG, "控制模式切换: %s -> %s",
                 fan_mode_to_str(old), fan_mode_to_str(mode));
    }

    xSemaphoreGive(s_lock);
}

fan_mode_t fan_ctrl_get_mode(void)
{
    fan_mode_t mode = FAN_MODE_OFF;
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        mode = s_st.mode;
        xSemaphoreGive(s_lock);
    }
    return mode;
}

void fan_ctrl_set_manual_duty(float pct)
{
    if (pct < 0.0f) {
        pct = 0.0f;
    } else if (pct > 100.0f) {
        pct = 100.0f;
    }

    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.manual_duty = pct;
        xSemaphoreGive(s_lock);
    }
}

void fan_ctrl_set_target_rpm(uint32_t rpm)
{
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (rpm < s_st.min_rpm) {
            rpm = s_st.min_rpm;
        }
        if (rpm > s_st.max_rpm) {
            rpm = s_st.max_rpm;
        }
        s_st.target_rpm = rpm;
        xSemaphoreGive(s_lock);
    }
}

void fan_ctrl_set_rpm_range(uint32_t min_rpm, uint32_t max_rpm)
{
    if (min_rpm < 100) {
        min_rpm = 100;
    }
    if (min_rpm > 19900) {
        min_rpm = 19900;
    }
    if (max_rpm > 20000) {
        max_rpm = 20000;
    }
    if (max_rpm <= min_rpm) {
        max_rpm = min_rpm + 100;
    }

    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.min_rpm = min_rpm;
        s_st.max_rpm = max_rpm;
        if (s_st.target_rpm < min_rpm) {
            s_st.target_rpm = min_rpm;
        }
        if (s_st.target_rpm > max_rpm) {
            s_st.target_rpm = max_rpm;
        }
        xSemaphoreGive(s_lock);
    }
}

void fan_ctrl_get_status(fan_status_t *out)
{
    if (out == NULL) {
        return;
    }
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        *out = s_st;
        xSemaphoreGive(s_lock);
    } else {
        memset(out, 0, sizeof(*out));
    }
}

void fan_ctrl_reset_default(void)
{
    if (s_lock == NULL) {
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    set_defaults();
    s_integ = 0.0f;
    s_stall_ticks = 0;
    s_restart_fail = 0;
    s_protected = false;
    s_spinup_ticks = FAN_RESTART_SPINUP_MS / FAN_CTRL_PERIOD_MS;
    xSemaphoreGive(s_lock);

    ESP_LOGI(TAG, "已恢复出厂默认参数");
}

const char *fan_mode_to_str(fan_mode_t mode)
{
    switch (mode) {
    case FAN_MODE_OFF:
        return "off";
    case FAN_MODE_MANUAL:
        return "manual";
    case FAN_MODE_AUTO:
        return "auto";
    default:
        return "unknown";
    }
}

const char *fan_state_to_str(fan_state_t state)
{
    switch (state) {
    case FAN_STATE_IDLE:
        return "idle";
    case FAN_STATE_SPINUP:
        return "spinup";
    case FAN_STATE_RUNNING:
        return "running";
    case FAN_STATE_STALL:
        return "stall";
    default:
        return "unknown";
    }
}

/* ---------------- 闭环 PI ---------------- */

/**
 * 闭环 PI 控制器
 *
 * 前馈项按 "占空比 ~ 转速" 的线性近似给出基础输出，PI 只负责修正模型误差，
 * 这样转速变化时不会因为纯积分而响应过慢。
 */
static float auto_pi(uint32_t rpm)
{
    uint32_t target = s_st.target_rpm;
    if (target < s_st.min_rpm) {
        target = s_st.min_rpm;
    }
    if (target > s_st.max_rpm) {
        target = s_st.max_rpm;
    }

    float err = (float)target - (float)rpm;
    const float dt = (float)FAN_CTRL_PERIOD_MS / 1000.0f;

    /* 前馈 */
    float ff;
    if (s_st.max_rpm > s_st.min_rpm) {
        float ratio = (float)(target - s_st.min_rpm) /
                      (float)(s_st.max_rpm - s_st.min_rpm);
        ff = s_st.min_duty + ratio * (FAN_FF_MAX_DUTY - s_st.min_duty);
    } else {
        ff = FAN_FF_MAX_DUTY;
    }

    /* 积分项（带限幅） */
    s_integ += FAN_PI_KI * err * dt;
    if (s_integ > FAN_PI_INTEG_MAX) {
        s_integ = FAN_PI_INTEG_MAX;
    } else if (s_integ < -FAN_PI_INTEG_MAX) {
        s_integ = -FAN_PI_INTEG_MAX;
    }

    float out = ff + FAN_PI_KP * err + s_integ;

    /* 输出限幅 + 抗积分饱和 */
    if (out > 100.0f) {
        out = 100.0f;
        if (err > 0.0f) {
            s_integ -= FAN_PI_KI * err * dt;
        }
    } else if (out < s_st.min_duty) {
        out = s_st.min_duty;
        if (err < 0.0f) {
            s_integ -= FAN_PI_KI * err * dt;
        }
    }

    return out;
}

/* ---------------- 控制主循环 ---------------- */

static void ctrl_step(void)
{
    uint32_t rpm = fan_tach_update();
    float out = 0.0f;

    xSemaphoreTake(s_lock, portMAX_DELAY);

    s_st.rpm = rpm;
    s_st.run_time_s = (uint32_t)((esp_timer_get_time() - s_boot_us) / 1000000LL);

    /* 起转脉冲阶段：强制全速 */
    if (s_spinup_ticks > 0) {
        s_spinup_ticks--;
        s_st.duty = 100.0f;
        s_st.state = FAN_STATE_SPINUP;
        s_integ = 100.0f;
        fan_pwm_set_duty(s_st.duty);
        xSemaphoreGive(s_lock);
        return;
    }

    switch (s_st.mode) {
    case FAN_MODE_OFF:
        out = 0.0f;
        s_st.state = s_protected ? FAN_STATE_STALL : FAN_STATE_IDLE;
        s_integ = 0.0f;
        s_stall_ticks = 0;
        break;

    case FAN_MODE_MANUAL:
        out = s_st.manual_duty;
        s_st.state = FAN_STATE_RUNNING;
        s_integ = out;
        break;

    case FAN_MODE_AUTO:
    default:
        out = auto_pi(rpm);
        s_st.state = FAN_STATE_RUNNING;
        break;
    }

    /* 停转/堵转检测：输出足够但长时间没有 TACH 脉冲 */
    if (s_st.mode != FAN_MODE_OFF && out > FAN_STALL_MIN_DUTY) {
        if (rpm < FAN_STALL_RPM) {
            if (s_stall_ticks < 1000000) {
                s_stall_ticks++;
            }
        } else {
            s_stall_ticks = 0;
            s_restart_fail = 0;
        }

        if (s_stall_ticks >= FAN_STALL_TICKS) {
            s_stall_ticks = 0;
            s_restart_fail++;
            s_st.restart_count++;

            if (s_restart_fail <= FAN_RESTART_MAX) {
                ESP_LOGW(TAG, "风扇停转(rpm=%" PRIu32 ")，第 %d 次尝试重启",
                         rpm, s_restart_fail);
                s_spinup_ticks = FAN_RESTART_SPINUP_MS / FAN_CTRL_PERIOD_MS;
                s_st.state = FAN_STATE_STALL;
            } else {
                ESP_LOGE(TAG, "连续 %d 次重启失败，进入保护停机", FAN_RESTART_MAX);
                s_st.mode = FAN_MODE_OFF;
                s_st.state = FAN_STATE_STALL;
                s_protected = true;
                out = 0.0f;
            }
        }
    } else {
        s_stall_ticks = 0;
    }

    s_st.duty = out;
    fan_pwm_set_duty(out);

    xSemaphoreGive(s_lock);
}

static void log_status(void)
{
    fan_status_t st;
    fan_ctrl_get_status(&st);
    ESP_LOGI(TAG, "mode=%s state=%s rpm=%" PRIu32 " target=%" PRIu32
             " duty=%.1f%% pulses=%" PRIu32,
             fan_mode_to_str(st.mode), fan_state_to_str(st.state),
             st.rpm, st.target_rpm, st.duty, fan_tach_get_last_pulses());
}

static void fan_ctrl_task(void *arg)
{
    (void)arg;
    s_boot_us = esp_timer_get_time();

    /* 上电先全速运行一段时间，保证风扇从静止可靠起转 */
    ESP_LOGI(TAG, "上电起转: 全速输出 %d ms", FAN_SPINUP_MS);
    fan_pwm_set_duty(100.0f);
    vTaskDelay(pdMS_TO_TICKS(FAN_SPINUP_MS));

    /* 清掉起转阶段累积的脉冲，避免首个窗口读数异常 */
    fan_tach_reset();

    TickType_t last_wake = xTaskGetTickCount();
    uint32_t log_tick = 0;

    while (true) {
        ctrl_step();

        if (++log_tick >= FAN_LOG_INTERVAL) {
            log_tick = 0;
            log_status();
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(FAN_CTRL_PERIOD_MS));
    }
}

void fan_ctrl_start(void)
{
    if (s_task != NULL) {
        return;
    }
    xTaskCreate(fan_ctrl_task, "fan_ctrl", FAN_TASK_STACK, NULL,
                FAN_TASK_PRIO, &s_task);
}
