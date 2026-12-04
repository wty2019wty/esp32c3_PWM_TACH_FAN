/**
 * @file fan_ctrl.c
 * @brief 风扇控制任务：模式调度、基于校准点表的闭环 PID、自动校准、停转保护
 *
 * 控制流程（周期 FAN_CTRL_PERIOD_MS）：
 *   1. 采样 TACH 得到实测转速；
 *   2. 若正在自动校准，推进校准状态机；
 *   3. 否则按当前模式计算目标占空比（关断 / 手动 / 闭环 PID）；
 *   4. 做停转检测，必要时触发全速重启；
 *   5. 写入 PWM。
 */
#include "fan_ctrl.h"

#include "fan_cfg.h"
#include "fan_pwm.h"
#include "fan_tach.h"
#include "pid.h"

#include <string.h>
#include <inttypes.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "nvs.h"

static const char *TAG = "fan_ctrl";

#define FAN_NVS_NAMESPACE   "fan_cfg"
#define FAN_TASK_STACK      4096
#define FAN_TASK_PRIO       5
#define FAN_LOG_INTERVAL    20  /* 20 x 250ms = 5 秒打印一次状态 */

/* ---------------- 出厂默认点表 ---------------- */

static const fan_point_t s_default_points[] = {
    { 20.0f,  600 },
    { 40.0f, 1400 },
    { 60.0f, 2200 },
    { 80.0f, 3000 },
    { 95.0f, 3800 },
};

#define FAN_DEFAULT_POINT_COUNT  ((int)(sizeof(s_default_points) / sizeof(s_default_points[0])))

/* ---------------- 自动校准状态机 ---------------- */

typedef enum {
    CAL_NONE = 0,
    CAL_SPINUP,   /* 全速起转 */
    CAL_OPEN,     /* 开环建立工作点 */
    CAL_CLOSED,   /* 闭环稳定到开环测得的转速 */
    CAL_SAMPLE,   /* 闭环状态下采样求平均 */
} cal_state_t;

static fan_status_t      s_st;
static SemaphoreHandle_t s_lock = NULL;
static TaskHandle_t      s_task = NULL;

/* 控制器内部运行变量 */
static PID_Handle_t s_pid;                /* 自动模式闭环 PID（点表前馈 + PID 修正） */
static PID_Handle_t s_cal_pid;            /* 校准过程闭环 PID */
static float    s_pid_kp = FAN_PID_KP;    /* 可在线调整的闭环 PID 增益（NVS 持久化） */
static float    s_pid_ki = FAN_PID_KI;
static float    s_pid_kd = FAN_PID_KD;
static int      s_spinup_ticks = 0;
static int      s_stall_ticks = 0;
static int      s_run_ok_ticks = 0;   /* 重启后转速连续正常的周期数，用于确认恢复 */
static int      s_restart_fail = 0;
static int64_t  s_boot_us = 0;
static bool     s_protected = false;  /* 停转保护已触发 */

/* 校准点表（按 rpm 升序） */
static fan_point_t s_points[FAN_MAX_POINTS];
static int         s_point_cnt = 0;

/* 自动校准运行变量 */
static cal_state_t  s_cal_state = CAL_NONE;
static int          s_cal_total = 0;
static int          s_cal_index = 0;
static int          s_cal_ticks = 0;
static int          s_cal_settle_need = 0;
static int          s_cal_sample_cnt = 0;
static uint32_t     s_cal_sum = 0;
static float        s_cal_duty_sum = 0.0f;
static uint32_t     s_cal_target = 0;      /* 校准闭环目标转速 */
static float        s_cal_duty_base = 0.0f; /* 该点开环基准占空比 */
static float        s_cal_duty = 0.0f;
static int          s_cal_stall_ticks = 0;  /* 校准堵转保护计数 */
static fan_mode_t   s_cal_prev_mode = FAN_MODE_MANUAL;
static fan_point_t  s_cal_result[FAN_CAL_MAX_SAMPLES];

/* ---------------- 点表内部操作（调用前需持有 s_lock 或处于初始化阶段） ---------------- */

static void pts_set_default(void)
{
    s_point_cnt = FAN_DEFAULT_POINT_COUNT;
    memcpy(s_points, s_default_points, sizeof(s_default_points));
}

static void pts_sort(void)
{
    for (int i = 1; i < s_point_cnt; i++) {
        fan_point_t key = s_points[i];
        int j = i - 1;
        while (j >= 0 && s_points[j].rpm > key.rpm) {
            s_points[j + 1] = s_points[j];
            j--;
        }
        s_points[j + 1] = key;
    }
}

static uint32_t pts_low_rpm(void)
{
    return (s_point_cnt > 0) ? s_points[0].rpm : FAN_DEFAULT_MIN_RPM;
}

static uint32_t pts_high_rpm(void)
{
    return (s_point_cnt > 0) ? s_points[s_point_cnt - 1].rpm : FAN_DEFAULT_MAX_RPM;
}

static float pts_feedforward_duty(uint32_t target_rpm)
{
    if (s_point_cnt <= 0) {
        return FAN_FF_MAX_DUTY;
    }
    if (s_point_cnt == 1) {
        return s_points[0].duty;
    }
    if (target_rpm <= s_points[0].rpm) {
        return s_points[0].duty;
    }
    if (target_rpm >= s_points[s_point_cnt - 1].rpm) {
        return s_points[s_point_cnt - 1].duty;
    }

    for (int i = 0; i < s_point_cnt - 1; i++) {
        if (target_rpm <= s_points[i + 1].rpm) {
            uint32_t r0 = s_points[i].rpm;
            uint32_t r1 = s_points[i + 1].rpm;
            if (r1 <= r0) {
                return s_points[i].duty;
            }
            float ratio = (float)(target_rpm - r0) / (float)(r1 - r0);
            return s_points[i].duty + ratio * (s_points[i + 1].duty - s_points[i].duty);
        }
    }
    return s_points[s_point_cnt - 1].duty;
}

static void pts_clamp_target(void)
{
    uint32_t lo = pts_low_rpm();
    uint32_t hi = pts_high_rpm();
    if (s_st.target_rpm < lo) {
        s_st.target_rpm = lo;
    }
    if (s_st.target_rpm > hi) {
        s_st.target_rpm = hi;
    }
}

/* 点表快照：把 NVS 写入移到锁外，避免 Flash 操作阻塞控制任务 */
typedef struct {
    fan_point_t points[FAN_MAX_POINTS];
    int         count;
} fan_pts_snapshot_t;

/**
 * @brief 把指定点表快照写入 NVS（不要求持有 s_lock）
 */
static bool pts_save_snapshot(const fan_pts_snapshot_t *snap)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(FAN_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "点表保存失败(open): %s", esp_err_to_name(err));
        return false;
    }

    err = nvs_set_u8(handle, "pnt_cnt", (uint8_t)snap->count);
    if (err == ESP_OK) {
        err = nvs_set_blob(handle, "points", snap->points,
                           sizeof(fan_point_t) * (size_t)snap->count);
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "点表保存失败: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

/**
 * @brief 把当前点表写入 NVS（调用前需持有 s_lock）
 *
 * 仅用于校准完成等已持有锁的内部路径；对外接口请使用快照在锁外写入。
 */
static bool pts_save_locked(void)
{
    fan_pts_snapshot_t snap;
    snap.count = s_point_cnt;
    memcpy(snap.points, s_points, sizeof(fan_point_t) * (size_t)s_point_cnt);
    return pts_save_snapshot(&snap);
}

/**
 * @brief 从 NVS 载入点表（初始化阶段调用，失败则使用默认点表）
 */
static void pts_load(void)
{
    nvs_handle_t handle;
    if (nvs_open(FAN_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        pts_set_default();
        return;
    }

    uint8_t cnt = 0;
    size_t  size = sizeof(s_points);
    esp_err_t err_cnt = nvs_get_u8(handle, "pnt_cnt", &cnt);
    esp_err_t err_blob = nvs_get_blob(handle, "points", s_points, &size);
    nvs_close(handle);

    if (err_cnt == ESP_OK && err_blob == ESP_OK &&
        cnt >= 1 && cnt <= FAN_MAX_POINTS &&
        size == sizeof(fan_point_t) * (size_t)cnt) {
        s_point_cnt = cnt;
        pts_sort();
    } else {
        pts_set_default();
    }
}

/* ---------------- 参数默认值 / 持久化 ---------------- */

/**
 * @brief 用当前增益（重新）初始化两个 PID 控制器（调用前需持有 s_lock 或处于初始化阶段）
 *
 * 重新初始化会复位积分/微分状态，因此调参后从零开始累加，避免旧积分残留。
 */
static void pid_apply_gains(void)
{
    PID_Init(&s_pid, s_pid_kp, s_pid_ki, s_pid_kd,
             FAN_PID_OUT_LIMIT, FAN_PID_INTEG_MAX, FAN_PID_D_ALPHA);
    s_pid.pErrLimit = FAN_PID_ERR_MAX;

    PID_Init(&s_cal_pid, FAN_CAL_PID_KP, FAN_CAL_PID_KI, FAN_CAL_PID_KD,
             FAN_PID_OUT_LIMIT, FAN_CAL_PID_INTEG_MAX, FAN_CAL_PID_D_ALPHA);
    s_cal_pid.pErrLimit = FAN_CAL_PID_ERR_MAX;
}

static void set_defaults(void)
{
    memset(&s_st, 0, sizeof(s_st));
    s_st.mode        = (fan_mode_t)FAN_DEFAULT_MODE_MANUAL;
    s_st.state       = FAN_STATE_IDLE;
    s_st.manual_duty = FAN_DEFAULT_DUTY_PCT;
    s_st.target_rpm  = FAN_DEFAULT_TARGET_RPM;
    s_st.min_duty    = FAN_DEFAULT_MIN_DUTY;
    s_st.duty        = 0.0f;
}

esp_err_t fan_ctrl_load(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(FAN_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        pts_load();
        return ESP_OK;
    }
    if (err != ESP_OK) {
        pts_load();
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
    if (nvs_get_u16(handle, "min_duty", &u16) == ESP_OK) {
        s_st.min_duty = (float)u16 / 10.0f;
    }

    /* 闭环 PID 增益（float[3] = kp/ki/kd） */
    float gains[3];
    size_t gains_size = sizeof(gains);
    if (nvs_get_blob(handle, "pid_gains", gains, &gains_size) == ESP_OK &&
        gains_size == sizeof(gains) &&
        isfinite(gains[0]) && isfinite(gains[1]) && isfinite(gains[2]) &&
        gains[0] >= 0.0f && gains[0] <= 100.0f &&
        gains[1] >= 0.0f && gains[1] <= 100.0f &&
        gains[2] >= 0.0f && gains[2] <= 100.0f) {
        s_pid_kp = gains[0];
        s_pid_ki = gains[1];
        s_pid_kd = gains[2];
    }

    nvs_close(handle);

    pts_load();

    /* 一致性纠正 */
    if (s_st.manual_duty < 0.0f || s_st.manual_duty > 100.0f) {
        s_st.manual_duty = FAN_DEFAULT_DUTY_PCT;
    }
    if (s_st.min_duty < 0.0f || s_st.min_duty > 100.0f) {
        s_st.min_duty = FAN_DEFAULT_MIN_DUTY;
    }
    pts_clamp_target();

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
        err = nvs_set_u16(handle, "min_duty",
                          (uint16_t)(s_st.min_duty * 10.0f + 0.5f));
    }
    if (err == ESP_OK) {
        float gains[3] = { s_pid_kp, s_pid_ki, s_pid_kd };
        err = nvs_set_blob(handle, "pid_gains", gains, sizeof(gains));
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

    pid_apply_gains();

    ESP_LOGI(TAG, "配置: mode=%s duty=%.1f%% target=%" PRIu32 "rpm points=%d (%" PRIu32 "~%" PRIu32 "rpm)",
             fan_mode_to_str(s_st.mode), s_st.manual_duty, s_st.target_rpm,
             s_point_cnt, pts_low_rpm(), pts_high_rpm());
    ESP_LOGI(TAG, "闭环 PID: kp=%.4f ki=%.4f kd=%.4f", s_pid_kp, s_pid_ki, s_pid_kd);
    return ESP_OK;
}

/* ---------------- 模式/参数设置接口 ---------------- */

/**
 * @brief 切换模式并复位相关运行状态（调用前需持有 s_lock）
 */
static void set_mode_locked(fan_mode_t mode)
{
    /* 校准期间切换模式视为取消校准 */
    if (s_cal_state != CAL_NONE) {
        s_cal_state = CAL_NONE;
        s_st.calibrating = false;
        s_cal_stall_ticks = 0;
        ESP_LOGW(TAG, "自动校准已取消");
    }

    fan_mode_t old = s_st.mode;
    if (old != mode) {
        s_st.mode = mode;
        s_stall_ticks = 0;
        s_run_ok_ticks = 0;
        s_restart_fail = 0;
        PID_Reset(&s_pid);
        s_protected = false;

        /* 从 manual 切到 auto 时预置积分器为「当前占空比 - 前馈」，实现无扰切换 */
        if (old == FAN_MODE_MANUAL && mode == FAN_MODE_AUTO) {
            PID_SetIntegrator(&s_pid,
                              s_st.manual_duty - pts_feedforward_duty(s_st.target_rpm));
        }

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
}

void fan_ctrl_set_mode(fan_mode_t mode)
{
    if ((int)mode < (int)FAN_MODE_OFF || (int)mode > (int)FAN_MODE_AUTO ||
        s_lock == NULL) {
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    set_mode_locked(mode);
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
    /* NaN/Inf 会污染控制链，直接忽略 */
    if (!isfinite(pct)) {
        return;
    }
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

void fan_ctrl_set_manual_mode(float pct)
{
    if (!isfinite(pct) || s_lock == NULL) {
        return;
    }
    if (pct < 0.0f) {
        pct = 0.0f;
    } else if (pct > 100.0f) {
        pct = 100.0f;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_st.manual_duty = pct;
    set_mode_locked(FAN_MODE_MANUAL);
    xSemaphoreGive(s_lock);
}

/**
 * @brief 设置目标转速并按点表范围钳位（调用前需持有 s_lock）
 */
static void set_target_rpm_locked(uint32_t rpm)
{
    uint32_t lo = pts_low_rpm();
    uint32_t hi = pts_high_rpm();
    if (rpm < lo) {
        rpm = lo;
    }
    if (rpm > hi) {
        rpm = hi;
    }
    s_st.target_rpm = rpm;
}

void fan_ctrl_set_target_rpm(uint32_t rpm)
{
    if (rpm > FAN_RPM_MAX_INPUT) {
        rpm = FAN_RPM_MAX_INPUT;
    }
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        set_target_rpm_locked(rpm);
        xSemaphoreGive(s_lock);
    }
}

void fan_ctrl_set_auto_target(uint32_t rpm)
{
    if (rpm > FAN_RPM_MAX_INPUT) {
        rpm = FAN_RPM_MAX_INPUT;
    }
    if (s_lock == NULL) {
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    set_target_rpm_locked(rpm);
    set_mode_locked(FAN_MODE_AUTO);
    xSemaphoreGive(s_lock);
}

void fan_ctrl_get_pid(float *kp, float *ki, float *kd)
{
    if (s_lock == NULL) {
        if (kp) *kp = FAN_PID_KP;
        if (ki) *ki = FAN_PID_KI;
        if (kd) *kd = FAN_PID_KD;
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (kp) *kp = s_pid_kp;
    if (ki) *ki = s_pid_ki;
    if (kd) *kd = s_pid_kd;
    xSemaphoreGive(s_lock);
}

void fan_ctrl_set_pid(float kp, float ki, float kd)
{
    /* NaN/Inf 或负增益无意义，直接忽略 */
    if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) ||
        kp < 0.0f || ki < 0.0f || kd < 0.0f ||
        kp > 100.0f || ki > 100.0f || kd > 100.0f) {
        return;
    }
    if (s_lock == NULL) {
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_pid_kp = kp;
    s_pid_ki = ki;
    s_pid_kd = kd;
    pid_apply_gains();   /* 重新初始化会复位积分/微分状态 */
    xSemaphoreGive(s_lock);
}

void fan_ctrl_get_status(fan_status_t *out)
{
    if (out == NULL) {
        return;
    }
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        *out = s_st;
        out->rpm_min = pts_low_rpm();
        out->rpm_max = pts_high_rpm();
        out->point_count = (uint16_t)s_point_cnt;
        out->calibrating = (s_cal_state != CAL_NONE);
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

    /* 保留累计重启次数和运行时长，避免恢复默认时把统计信息也清掉 */
    uint32_t keep_restarts = s_st.restart_count;
    uint32_t keep_uptime   = s_st.run_time_s;

    set_defaults();
    s_st.restart_count = keep_restarts;
    s_st.run_time_s    = keep_uptime;

    pts_set_default();
    pts_clamp_target();
    s_pid_kp = FAN_PID_KP;
    s_pid_ki = FAN_PID_KI;
    s_pid_kd = FAN_PID_KD;
    pid_apply_gains();
    PID_Reset(&s_pid);
    PID_Reset(&s_cal_pid);
    s_stall_ticks = 0;
    s_run_ok_ticks = 0;
    s_restart_fail = 0;
    s_protected = false;
    s_spinup_ticks = FAN_RESTART_SPINUP_MS / FAN_CTRL_PERIOD_MS;
    if (s_cal_state != CAL_NONE) {
        s_cal_state = CAL_NONE;
        s_st.calibrating = false;
    }
    s_cal_stall_ticks = 0;

    fan_pts_snapshot_t snap;
    snap.count = s_point_cnt;
    memcpy(snap.points, s_points, sizeof(fan_point_t) * (size_t)s_point_cnt);

    xSemaphoreGive(s_lock);

    /* NVS 写入放在锁外，避免阻塞控制任务 */
    pts_save_snapshot(&snap);

    ESP_LOGI(TAG, "已恢复出厂默认参数和默认点表");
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
    case FAN_STATE_CALIBRATING:
        return "calibrating";
    default:
        return "unknown";
    }
}

/* ---------------- 校准点表对外接口 ---------------- */

int fan_ctrl_get_point_count(void)
{
    int n = 0;
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        n = s_point_cnt;
        xSemaphoreGive(s_lock);
    }
    return n;
}

bool fan_ctrl_get_point(int index, fan_point_t *out)
{
    bool ok = false;
    if (out == NULL || s_lock == NULL) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (index >= 0 && index < s_point_cnt) {
        *out = s_points[index];
        ok = true;
    }
    xSemaphoreGive(s_lock);
    return ok;
}

esp_err_t fan_ctrl_add_point(float duty, uint32_t rpm)
{
    if (s_lock == NULL || rpm == 0 || rpm > FAN_RPM_MAX_INPUT || !isfinite(duty)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (duty < 0.0f) {
        duty = 0.0f;
    } else if (duty > 100.0f) {
        duty = 100.0f;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);

    /* 转速相近的点视为同一工作点，更新其占空比 */
    for (int i = 0; i < s_point_cnt; i++) {
        uint32_t diff = (s_points[i].rpm > rpm) ? (s_points[i].rpm - rpm)
                                                : (rpm - s_points[i].rpm);
        if (diff <= 5) {
            s_points[i].duty = duty;
            s_points[i].rpm = rpm;
            pts_sort();
            pts_clamp_target();

            fan_pts_snapshot_t snap;
            snap.count = s_point_cnt;
            memcpy(snap.points, s_points, sizeof(fan_point_t) * (size_t)s_point_cnt);
            xSemaphoreGive(s_lock);

            return pts_save_snapshot(&snap) ? ESP_OK : ESP_FAIL;
        }
    }

    if (s_point_cnt >= FAN_MAX_POINTS) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_NO_MEM;
    }

    s_points[s_point_cnt].duty = duty;
    s_points[s_point_cnt].rpm = rpm;
    s_point_cnt++;
    pts_sort();
    pts_clamp_target();

    fan_pts_snapshot_t snap;
    snap.count = s_point_cnt;
    memcpy(snap.points, s_points, sizeof(fan_point_t) * (size_t)s_point_cnt);
    xSemaphoreGive(s_lock);

    return pts_save_snapshot(&snap) ? ESP_OK : ESP_FAIL;
}

esp_err_t fan_ctrl_del_point(int index)
{
    if (s_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (index < 0 || index >= s_point_cnt) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_ARG;
    }

    for (int i = index; i < s_point_cnt - 1; i++) {
        s_points[i] = s_points[i + 1];
    }
    s_point_cnt--;

    if (s_point_cnt == 0) {
        pts_set_default();
    }
    pts_clamp_target();

    fan_pts_snapshot_t snap;
    snap.count = s_point_cnt;
    memcpy(snap.points, s_points, sizeof(fan_point_t) * (size_t)s_point_cnt);
    xSemaphoreGive(s_lock);

    return pts_save_snapshot(&snap) ? ESP_OK : ESP_FAIL;
}

void fan_ctrl_reset_points(void)
{
    if (s_lock == NULL) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    pts_set_default();
    pts_clamp_target();

    fan_pts_snapshot_t snap;
    snap.count = s_point_cnt;
    memcpy(snap.points, s_points, sizeof(fan_point_t) * (size_t)s_point_cnt);
    xSemaphoreGive(s_lock);

    pts_save_snapshot(&snap);
    ESP_LOGI(TAG, "点表已恢复出厂默认值");
}

void fan_ctrl_get_point_range(uint32_t *rpm_min, uint32_t *rpm_max)
{
    if (s_lock == NULL) {
        if (rpm_min) *rpm_min = FAN_DEFAULT_MIN_RPM;
        if (rpm_max) *rpm_max = FAN_DEFAULT_MAX_RPM;
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (rpm_min) *rpm_min = pts_low_rpm();
    if (rpm_max) *rpm_max = pts_high_rpm();
    xSemaphoreGive(s_lock);
}

/* ---------------- 自动校准 ---------------- */

bool fan_ctrl_is_calibrating(void)
{
    bool running = false;
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        running = (s_cal_state != CAL_NONE);
        xSemaphoreGive(s_lock);
    }
    return running;
}

/**
 * @brief 设置第 index 个校准点对应的占空比（调用前需持有 s_lock）
 */
static void cal_set_point(int index)
{
    float duty = FAN_CAL_START_DUTY;
    if (s_cal_total > 1) {
        duty += (100.0f - FAN_CAL_START_DUTY) *
                (float)index / (float)(s_cal_total - 1);
    }
    if (duty < s_st.min_duty) {
        duty = s_st.min_duty;
    }

    s_cal_duty = duty;
    s_cal_duty_base = duty;
    PID_Reset(&s_cal_pid);
    s_st.duty = duty;
    s_st.cal_done = (uint8_t)index;
    fan_pwm_set_duty(duty);

    /* 首个点从全速降下来，惯性大，给更长的开环稳定时间 */
    s_cal_settle_need = (index == 0)
                        ? FAN_CAL_FIRST_SETTLE_MS / FAN_CTRL_PERIOD_MS
                        : FAN_CAL_SETTLE_MS / FAN_CTRL_PERIOD_MS;

    s_cal_state = CAL_OPEN;
    s_cal_ticks = 0;

    ESP_LOGI(TAG, "校准点 %d/%d: 开环 %.1f%%, 稳定 %d ms",
             index + 1, s_cal_total, duty,
             s_cal_settle_need * FAN_CTRL_PERIOD_MS);
}

/**
 * @brief 校准专用的闭环 PID
 *
 * 围绕该点的开环占空比做小幅修正，把转速稳定在开环测得的转速上。
 * 与正常闭环不同，这里不加前馈、目标也不做点表钳位，避免旧点表干扰。
 */
static float cal_pid(uint32_t rpm)
{
    const float dt = (float)FAN_CTRL_PERIOD_MS / 1000.0f;

    /* 修正量限幅随开环基准动态调整，整体输出始终落在 [min_duty, 100] */
    PID_SetOutputLimits(&s_cal_pid,
                        s_st.min_duty - s_cal_duty_base, 100.0f - s_cal_duty_base);
    return s_cal_duty_base + PID_Update(&s_cal_pid, (float)s_cal_target, (float)rpm, dt);
}

/**
 * @brief 校准中止：安全停机并打印原因（调用前需持有 s_lock）
 *
 * 用于检测到堵转或起转无转速等异常场景，避免校准过程持续给堵转风扇通电。
 */
static void cal_abort(const char *reason, uint32_t rpm)
{
    ESP_LOGE(TAG, "自动校准中止: %s (rpm=%" PRIu32 ")，进入保护停机", reason, rpm);

    s_cal_state = CAL_NONE;
    s_cal_stall_ticks = 0;
    s_st.calibrating = false;
    s_st.mode = FAN_MODE_OFF;
    s_st.state = FAN_STATE_STALL;
    s_st.duty = 0.0f;
    s_protected = true;
    PID_Reset(&s_pid);
    PID_Reset(&s_cal_pid);
    s_spinup_ticks = 0;
    s_stall_ticks = 0;
    s_run_ok_ticks = 0;

    fan_pwm_set_duty(0.0f);
}

/**
 * @brief 校准结束：过滤无效点、覆盖点表、保存并恢复原模式（调用前需持有 s_lock）
 */
static void cal_finish(void)
{
    fan_point_t valid[FAN_CAL_MAX_SAMPLES];
    int n = 0;

    for (int i = 0; i < s_cal_total; i++) {
        if (s_cal_result[i].rpm >= FAN_STALL_RPM) {
            valid[n++] = s_cal_result[i];
        }
    }

    if (n >= 2) {
        memcpy(s_points, valid, sizeof(fan_point_t) * (size_t)n);
        s_point_cnt = n;
        pts_sort();
        pts_clamp_target();
        if (pts_save_locked()) {
            ESP_LOGI(TAG, "自动校准完成，共 %d 个有效点 (%" PRIu32 "~%" PRIu32 " rpm)",
                     n, pts_low_rpm(), pts_high_rpm());
        } else {
            ESP_LOGE(TAG, "自动校准完成，但点表保存失败");
        }
    } else {
        ESP_LOGE(TAG, "自动校准失败：有效点不足 %d 个，保留原有点表", 2);
    }

    s_cal_state = CAL_NONE;
    s_cal_stall_ticks = 0;
    s_st.calibrating = false;
    s_st.mode = s_cal_prev_mode;
    s_st.state = FAN_STATE_RUNNING;
    PID_Reset(&s_pid);
    PID_Reset(&s_cal_pid);
    s_spinup_ticks = 0;
}

/**
 * @brief 校准状态机推进（调用前需持有 s_lock）
 *
 * 每个点分三个阶段：
 *   CAL_OPEN   开环设定占空比，等待转速稳定到工作点；
 *   CAL_CLOSED 以该点实测转速为目标启用闭环，稳住转速；
 *   CAL_SAMPLE 在闭环状态下连续采样，记录平均占空比与平均转速。
 */
static void cal_step(uint32_t rpm)
{
    float out;

    /*
     * 校准堵转保护：输出占空比足够大却持续无转速时立即中止。
     * 低占空比点（如 20%）本身可能就是无效工作点，不参与该判定，
     * 只对 FAN_CAL_STALL_DUTY 以上的输出做保护。
     */
    if (s_cal_state != CAL_SPINUP && s_cal_state != CAL_NONE &&
        s_st.duty >= FAN_CAL_STALL_DUTY) {
        if (rpm < FAN_STALL_RPM) {
            if (++s_cal_stall_ticks >= FAN_CAL_STALL_TICKS) {
                cal_abort("输出占空比高但持续无转速", rpm);
                return;
            }
        } else {
            s_cal_stall_ticks = 0;
        }
    } else {
        s_cal_stall_ticks = 0;
    }

    s_st.state = FAN_STATE_CALIBRATING;

    switch (s_cal_state) {
    case CAL_SPINUP:
        fan_pwm_set_duty(100.0f);
        s_st.duty = 100.0f;
        if (++s_cal_ticks >= FAN_CAL_SPINUP_MS / FAN_CTRL_PERIOD_MS) {
            /* 全速起转后仍无转速，说明 TACH 异常或风扇卡死，不再继续校准 */
            if (rpm < FAN_STALL_RPM) {
                cal_abort("起转结束仍无转速，请检查 TACH 接线", rpm);
                return;
            }
            s_cal_ticks = 0;
            s_cal_index = 0;
            s_st.cal_done = 0;
            cal_set_point(0);
        }
        break;

    case CAL_OPEN:
        if (++s_cal_ticks >= s_cal_settle_need) {
            /* 开环稳定结束：以当前实测转速作为闭环目标 */
            s_cal_target = rpm;
            PID_Reset(&s_cal_pid);
            s_cal_ticks = 0;

            if (s_cal_target < FAN_STALL_RPM) {
                /* 该点转速过低，无法闭环，直接进入采样 */
                ESP_LOGW(TAG, "校准点 %d/%d: 开环转速过低(%" PRIu32 ")，跳过闭环",
                         s_cal_index + 1, s_cal_total, s_cal_target);
                s_cal_state = CAL_SAMPLE;
                s_cal_sample_cnt = 0;
                s_cal_sum = 0;
                s_cal_duty_sum = 0.0f;
            } else {
                ESP_LOGI(TAG, "校准点 %d/%d: 闭环稳定到 %" PRIu32 " rpm",
                         s_cal_index + 1, s_cal_total, s_cal_target);
                s_cal_state = CAL_CLOSED;
            }
        }
        break;

    case CAL_CLOSED:
        out = cal_pid(rpm);
        s_st.duty = out;
        fan_pwm_set_duty(out);
        if (++s_cal_ticks >= FAN_CAL_CLOSED_SETTLE_MS / FAN_CTRL_PERIOD_MS) {
            s_cal_ticks = 0;
            s_cal_state = CAL_SAMPLE;
            s_cal_sample_cnt = 0;
            s_cal_sum = 0;
            s_cal_duty_sum = 0.0f;
        }
        break;

    case CAL_SAMPLE:
        out = cal_pid(rpm);
        s_st.duty = out;
        fan_pwm_set_duty(out);

        s_cal_sum += rpm;
        s_cal_duty_sum += out;
        s_cal_sample_cnt++;

        if (s_cal_sample_cnt >= FAN_CAL_SAMPLES_PER_POINT) {
            uint32_t avg_rpm = s_cal_sum / (uint32_t)s_cal_sample_cnt;
            float avg_duty = s_cal_duty_sum / (float)s_cal_sample_cnt;

            s_cal_result[s_cal_index].duty = avg_duty;
            s_cal_result[s_cal_index].rpm = avg_rpm;

            ESP_LOGI(TAG, "校准点 %d/%d 完成: duty=%.1f%% rpm=%" PRIu32,
                     s_cal_index + 1, s_cal_total, avg_duty, avg_rpm);

            s_cal_index++;
            s_st.cal_done = (uint8_t)s_cal_index;

            if (s_cal_index >= s_cal_total) {
                cal_finish();
            } else {
                cal_set_point(s_cal_index);
            }
        }
        break;

    case CAL_NONE:
    default:
        break;
    }
}

esp_err_t fan_ctrl_start_calibration(int samples)
{
    if (s_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (samples < FAN_CAL_MIN_SAMPLES) {
        samples = FAN_CAL_MIN_SAMPLES;
    } else if (samples > FAN_CAL_MAX_SAMPLES) {
        samples = FAN_CAL_MAX_SAMPLES;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_cal_state != CAL_NONE) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_STATE;
    }

    s_cal_prev_mode = s_st.mode;
    s_cal_total = samples;
    s_cal_index = 0;
    s_cal_ticks = 0;
    s_cal_settle_need = 0;
    s_cal_sample_cnt = 0;
    s_cal_sum = 0;
    s_cal_duty_sum = 0.0f;
    s_cal_target = 0;
    s_cal_duty_base = 0.0f;
    PID_Reset(&s_cal_pid);
    s_cal_stall_ticks = 0;
    s_cal_state = CAL_SPINUP;
    s_st.calibrating = true;
    s_st.cal_total = (uint8_t)samples;
    s_st.cal_done = 0;
    s_spinup_ticks = 0;
    s_stall_ticks = 0;
    s_run_ok_ticks = 0;
    s_restart_fail = 0;
    s_st.state = FAN_STATE_CALIBRATING;
    s_st.duty = 100.0f;
    fan_pwm_set_duty(100.0f);
    xSemaphoreGive(s_lock);

    ESP_LOGI(TAG, "开始自动校准: %d 个采样点，预计 %d 秒",
             samples,
             (FAN_CAL_SPINUP_MS +
              FAN_CAL_FIRST_SETTLE_MS + FAN_CAL_CLOSED_SETTLE_MS +
              FAN_CAL_SAMPLES_PER_POINT * FAN_CTRL_PERIOD_MS +
              (samples - 1) * (FAN_CAL_SETTLE_MS + FAN_CAL_CLOSED_SETTLE_MS +
                               FAN_CAL_SAMPLES_PER_POINT * FAN_CTRL_PERIOD_MS)) / 1000);
    return ESP_OK;
}

void fan_ctrl_cancel_calibration(void)
{
    if (s_lock == NULL) {
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_cal_state != CAL_NONE) {
        s_cal_state = CAL_NONE;
        s_cal_stall_ticks = 0;
        s_st.calibrating = false;
        s_st.mode = s_cal_prev_mode;
        s_st.state = FAN_STATE_RUNNING;
        PID_Reset(&s_pid);
        PID_Reset(&s_cal_pid);
        s_spinup_ticks = FAN_RESTART_SPINUP_MS / FAN_CTRL_PERIOD_MS;
        ESP_LOGW(TAG, "自动校准已取消");
    }
    xSemaphoreGive(s_lock);
}

/* ---------------- 闭环 PID ---------------- */

/**
 * @brief 闭环 PID 控制器（点表前馈 + PID 修正）
 *
 * 前馈项由校准点表线性插值得到，PID 只负责修正残余误差，因此转速变化时
 * 能快速接近工作点：
 *   - 微分作用于测量值并做低通滤波，设定值突变不产生微分冲击；
 *   - 修正量输出限幅按前馈动态调整，整体输出始终落在 [min_duty, 100]；
 *   - 积分限幅 + 输出饱和时的条件积分回退，双重抗饱和。
 */
static float auto_pid(uint32_t rpm)
{
    uint32_t target = s_st.target_rpm;
    uint32_t lo = pts_low_rpm();
    uint32_t hi = pts_high_rpm();
    if (target < lo) {
        target = lo;
    }
    if (target > hi) {
        target = hi;
    }

    float ff = pts_feedforward_duty(target);
    const float dt = (float)FAN_CTRL_PERIOD_MS / 1000.0f;

    /* 修正量限幅随前馈动态调整：输出 = 前馈 + 修正量，整体被限制在 [min_duty, 100] */
    PID_SetOutputLimits(&s_pid, s_st.min_duty - ff, 100.0f - ff);
    return ff + PID_Update(&s_pid, (float)target, (float)rpm, dt);
}

/* ---------------- 控制主循环 ---------------- */

static void ctrl_step(void)
{
    uint32_t rpm = fan_tach_update();
    float out = 0.0f;

    xSemaphoreTake(s_lock, portMAX_DELAY);

    s_st.rpm = rpm;
    s_st.run_time_s = (uint32_t)((esp_timer_get_time() - s_boot_us) / 1000000LL);

    /* 自动校准时由校准状态机接管输出 */
    if (s_cal_state != CAL_NONE) {
        cal_step(rpm);
        xSemaphoreGive(s_lock);
        return;
    }

    /* 起转脉冲阶段：强制全速 */
    if (s_spinup_ticks > 0) {
        s_spinup_ticks--;
        s_st.duty = 100.0f;
        s_st.state = FAN_STATE_SPINUP;
        /*
         * 起转结束时由前馈接管稳态，PID 状态清零即可实现无扰切换。
         * 这里若把积分写成 100，会在切入闭环后造成明显的满速冲高。
         */
        PID_Reset(&s_pid);
        s_run_ok_ticks = 0;
        fan_pwm_set_duty(s_st.duty);
        xSemaphoreGive(s_lock);
        return;
    }

    switch (s_st.mode) {
    case FAN_MODE_OFF:
        out = 0.0f;
        s_st.state = s_protected ? FAN_STATE_STALL : FAN_STATE_IDLE;
        PID_Reset(&s_pid);
        s_stall_ticks = 0;
        break;

    case FAN_MODE_MANUAL:
        out = s_st.manual_duty;
        s_st.state = FAN_STATE_RUNNING;
        /*
         * 持续把积分器预置为「当前占空比 - 前馈」，与 set_mode_locked 的
         * 预置配合，保证 manual -> auto 切换无扰。
         */
        PID_SetIntegrator(&s_pid,
                          out - pts_feedforward_duty(s_st.target_rpm));
        break;

    case FAN_MODE_AUTO:
    default:
        out = auto_pid(rpm);
        s_st.state = FAN_STATE_RUNNING;
        break;
    }

    /* 停转/堵转检测：输出足够但长时间没有 TACH 脉冲 */
    if (s_st.mode != FAN_MODE_OFF && out > FAN_STALL_MIN_DUTY) {
        if (rpm < FAN_STALL_RPM) {
            s_run_ok_ticks = 0;
            if (s_stall_ticks < 1000000) {
                s_stall_ticks++;
            }
        } else {
            s_stall_ticks = 0;
            /*
             * 重启后 TACH 窗口里还残留起转阶段的全速脉冲，不能凭一次读数就认定恢复。
             * 只有连续 FAN_STALL_TICKS 个周期转速都正常，才清零失败计数。
             */
            if (s_run_ok_ticks < FAN_STALL_TICKS) {
                s_run_ok_ticks++;
            } else {
                s_restart_fail = 0;
            }
        }

        if (s_stall_ticks >= FAN_STALL_TICKS) {
            s_stall_ticks = 0;
            s_run_ok_ticks = 0;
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
        s_run_ok_ticks = 0;
    }

    s_st.duty = out;
    fan_pwm_set_duty(out);

    xSemaphoreGive(s_lock);
}

static void log_status(void)
{
    fan_status_t st;
    fan_ctrl_get_status(&st);

    if (st.calibrating) {
        ESP_LOGI(TAG, "校准中 %d/%d rpm=%" PRIu32 " duty=%.1f%%",
                 st.cal_done, st.cal_total, st.rpm, st.duty);
        return;
    }

    ESP_LOGI(TAG, "mode=%s state=%s rpm=%" PRIu32 " target=%" PRIu32
             " duty=%.1f%% points=%u pulses=%" PRIu32,
             fan_mode_to_str(st.mode), fan_state_to_str(st.state),
             st.rpm, st.target_rpm, st.duty, st.point_count,
             fan_tach_get_last_pulses());
}

/**
 * @brief 根据复位原因决定启动起转时长（毫秒）
 *
 * 冷启动需要完整起转；USB/JTAG/软件复位通常是串口断开或调试操作引起，
 * 风扇仍带惯性，不应再全速冲高。FAN_SOFT_SPINUP_MS 默认 0，即软复位后
 * 直接跳过起转，由控制周期按当前模式恢复输出；若风扇容易停转，
 * 可把它设为几百毫秒的短全速脉冲保证起转可靠。
 */
static int startup_spinup_ms(void)
{
    esp_reset_reason_t reason = esp_reset_reason();
    int ms;
    const char *desc;

    switch (reason) {
    case ESP_RST_POWERON:
        desc = "power-on";
        ms = FAN_SPINUP_MS;
        break;
    case ESP_RST_EXT:
        desc = "external pin";
        ms = FAN_SPINUP_MS;
        break;
    case ESP_RST_BROWNOUT:
        desc = "brownout";
        ms = FAN_SPINUP_MS;
        break;
    case ESP_RST_UNKNOWN:
        desc = "unknown";
        ms = FAN_SPINUP_MS;
        break;
    case ESP_RST_USB:
        desc = "usb (串口断开?)";
        ms = FAN_SOFT_SPINUP_MS;
        break;
    case ESP_RST_JTAG:
        desc = "jtag";
        ms = FAN_SOFT_SPINUP_MS;
        break;
    case ESP_RST_SW:
        desc = "software";
        ms = FAN_SOFT_SPINUP_MS;
        break;
    default:
        desc = "watchdog/panic";
        ms = FAN_SOFT_SPINUP_MS;
        break;
    }

    ESP_LOGI(TAG, "复位原因: %s(%d)，启动起转 %d ms", desc, (int)reason, ms);
    return ms;
}

static void fan_ctrl_task(void *arg)
{
    (void)arg;
    s_boot_us = esp_timer_get_time();

    int spinup_ms = startup_spinup_ms();

    /* 读取当前配置的模式：off 模式不应在上电时先全速起转 */
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool do_spinup = (s_st.mode != FAN_MODE_OFF) && (spinup_ms > 0);
    if (do_spinup) {
        s_st.duty = 100.0f;
        s_st.state = FAN_STATE_SPINUP;
    } else {
        s_st.duty = 0.0f;
        s_st.state = FAN_STATE_IDLE;
    }
    xSemaphoreGive(s_lock);

    if (do_spinup) {
        ESP_LOGI(TAG, "启动起转: 全速输出 %d ms", spinup_ms);
        fan_pwm_set_duty(100.0f);
        vTaskDelay(pdMS_TO_TICKS(spinup_ms));
    } else {
        ESP_LOGI(TAG, "跳过启动起转");
        fan_pwm_set_duty(0.0f);
    }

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
    if (xTaskCreate(fan_ctrl_task, "fan_ctrl", FAN_TASK_STACK, NULL,
                    FAN_TASK_PRIO, &s_task) != pdPASS) {
        ESP_LOGE(TAG, "控制任务创建失败");
        s_task = NULL;
    }
}
