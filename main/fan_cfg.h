/**
 * @file fan_cfg.h
 * @brief 四线风扇控制固件的集中配置项
 */
#pragma once

/* ===================== 硬件引脚 ===================== */
/** 风扇 PWM 控制信号（4 线风扇第 4 根线） */
#define FAN_PWM_GPIO                 1
/** 风扇 TACH 转速反馈信号（4 线风扇第 3 根线，开集电极输出） */
#define FAN_TACH_GPIO                2

/* ===================== PWM 输出 ===================== */
/** PWM 频率：Intel 4 线风扇规范推荐 21kHz ~ 28kHz */
#define FAN_PWM_FREQ_HZ              25000
/** PWM 分辨率位数（10 位 -> 0..1023） */
#define FAN_PWM_DUTY_BITS            10
#define FAN_PWM_DUTY_MAX             ((1u << FAN_PWM_DUTY_BITS) - 1)

/* ===================== TACH 测速 ===================== */
/** 每转脉冲数，绝大多数 4 线风扇为 2 */
#define FAN_TACH_PULSES_PER_REV      2
/** 毛刺滤波宽度（纳秒），ISR 内过滤间隔小于该值的重复脉冲 */
#define FAN_TACH_GLITCH_NS           1000
/**
 * 周期法允许的最大脉冲间隔（微秒）。
 * 超过该间隔（风扇接近停转）时丢弃该间隔并重新开始周期测量，
 * 避免一次超长间隔把平均脉冲周期拉偏。1 秒约合 30 RPM，低于停转阈值。
 */
#define FAN_TACH_MAX_PERIOD_US       1000000

/* ===================== 输入范围保护 ===================== */
/** 允许输入的最大转速（RPM），防止异常值进入点表/闭环 */
#define FAN_RPM_MAX_INPUT            60000

/* ===================== 控制循环 ===================== */
/** 控制周期（毫秒） */
#define FAN_CTRL_PERIOD_MS           250
/** 测速回退用滑动窗口的采样槽数量（4 x 250ms = 1 秒窗口，周期法不可用时使用） */
#define FAN_TACH_WINDOW_SLOTS        4

/** 上电启动时全速运行时长（毫秒），确保风扇可靠起转 */
#define FAN_SPINUP_MS                2000
/** 检测到停转后重新起转的全速时长（毫秒） */
#define FAN_RESTART_SPINUP_MS        1000
/**
 * 软复位（USB/JTAG/软件复位）后的起转时长（毫秒）。
 *
 * 关闭串口监视器或断开 USB 可能触发 ESP32-C3 复位，若仍按 FAN_SPINUP_MS
 * 全速起转，会看到明显的转速冲高。默认设为 0：软复位后完全跳过起转，
 * 由控制周期按当前模式恢复输出，断开串口不会有任何转速扰动。
 * 若风扇容易停转，可改为几百毫秒的短全速脉冲保证起转可靠。
 */
#define FAN_SOFT_SPINUP_MS           0
/** 连续重启失败的最大次数，超过后进入保护停机 */
#define FAN_RESTART_MAX              3

/* ===================== 出厂默认参数 ===================== */
#define FAN_DEFAULT_MODE_MANUAL      1        /* 1 = 手动占空比模式 */
#define FAN_DEFAULT_DUTY_PCT         60.0f    /* 默认占空比 */
#define FAN_DEFAULT_TARGET_RPM       1500     /* 闭环默认目标转速 */
#define FAN_DEFAULT_MIN_RPM          600      /* 点表为空时的转速兜底（防御性，正常不可达） */
#define FAN_DEFAULT_MAX_RPM          3800     /* 点表为空时的转速兜底（防御性，正常不可达） */
#define FAN_DEFAULT_MIN_DUTY         20.0f    /* 维持运转的最低占空比 % */

/* ===================== 校准点表 ===================== */
/** 点表最大容量 */
#define FAN_MAX_POINTS               16
/** 自动校准采样点数范围与默认值 */
#define FAN_CAL_MIN_SAMPLES          2
#define FAN_CAL_MAX_SAMPLES          10
#define FAN_CAL_DEFAULT_SAMPLES      5
/** 校准前全速起转时长（毫秒） */
#define FAN_CAL_SPINUP_MS            1000
/** 第一个校准点（20%）的开环稳定时间（毫秒），从全速降速惯性大，给足时间 */
#define FAN_CAL_FIRST_SETTLE_MS      20000
/** 其余校准点的开环稳定时间（毫秒） */
#define FAN_CAL_SETTLE_MS            10000
/** 每个校准点连续采样的次数（每次间隔一个控制周期） */
#define FAN_CAL_SAMPLES_PER_POINT    4
/** 开环建立工作点后，启用闭环稳定的时长（毫秒） */
#define FAN_CAL_CLOSED_SETTLE_MS     2000
/** 校准闭环 PID 参数：围绕开环工作点做小幅修正 */
#define FAN_CAL_PID_KP               0.02f
#define FAN_CAL_PID_KI               0.01f
#define FAN_CAL_PID_KD               0.0f     /* 校准在稳态采样求平均，微分只放大噪声，置 0 */
#define FAN_CAL_PID_ERR_MAX          300.0f   /* 比例项误差限幅（RPM） */
#define FAN_CAL_PID_INTEG_MAX        15.0f    /* 积分限幅（%） */
#define FAN_CAL_PID_D_ALPHA          0.5f     /* 微分低通系数（0..1） */
/** 自动校准扫描的起始占空比（%），终点固定为 100% */
#define FAN_CAL_START_DUTY           20.0f
/** 校准堵转保护：当前点占空比高于该值却持续无转速时判定堵转并中止校准 */
#define FAN_CAL_STALL_DUTY           50.0f
/** 校准堵转判定时长（控制周期数，32 x 250ms = 8 秒） */
#define FAN_CAL_STALL_TICKS          32

/* ===================== 闭环 PID 参数 ===================== */
#define FAN_PID_KP                    0.03f    /* 比例系数（%/RPM） */
#define FAN_PID_KI                    0.02f    /* 积分系数（%/(RPM*s)） */
#define FAN_PID_KD                    0.005f   /* 微分系数（%/(RPM/s)），作用于测量值并做低通滤波 */
#define FAN_PID_INTEG_MAX             40.0f    /* 积分限幅（%） */
#define FAN_PID_ERR_MAX               400.0f   /* 比例项误差限幅（RPM），避免大误差时输出猛打；0 = 不限幅 */
#define FAN_PID_D_ALPHA               0.5f     /* 微分低通系数（0..1），1 表示不滤波 */
#define FAN_PID_OUT_LIMIT             100.0f   /* 修正量初始限幅（%），运行时每周期按前馈动态覆盖 */
#define FAN_FF_MAX_DUTY               95.0f    /* 点表为空时的前馈兜底（防御性，正常不可达） */

/* ===================== 停转检测 ===================== */
/** 低于该转速视为停转（RPM） */
#define FAN_STALL_RPM                100
/** 输出占空比高于该值才做停转检测（%） */
#define FAN_STALL_MIN_DUTY           15.0f
/** 连续多少个控制周期无转速判定为停转（8 x 250ms = 2 秒） */
#define FAN_STALL_TICKS              8
