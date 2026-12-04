/**
 * @file fan_console.c
 * @brief 串口命令行：状态查看、模式切换、自动校准、点表管理
 *
 * 命令一览：
 *   fan status                    查看完整状态
 *   fan mode [off|manual|auto]    查看/切换控制模式
 *   fan duty <0-100>              设置手动占空比并切到 manual
 *   fan rpm <target>              设置闭环目标转速并切到 auto
 *   fan pid [kp ki kd]            查看/设置闭环 PID 增益
 *   fan cal [n]                   自动校准（n 为采样点数，默认 5）
 *   fan point list                列出校准点
 *   fan point add <duty> <rpm>    手动添加校准点
 *   fan point del <id>            删除指定校准点
 *   fan point reset               恢复默认点表
 *   fan save                      保存配置到 NVS
 *   fan reset                     恢复出厂默认参数与点表
 */
#include "fan_console.h"

#include "fan_cfg.h"
#include "fan_ctrl.h"
#include "fan_tach.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <inttypes.h>
#include <math.h>

#include "esp_console.h"
#include "esp_log.h"

static const char *TAG = "fan_console";

static void print_help(void)
{
    printf("\n");
    printf("风扇控制命令:\n");
    printf("  fan status                 查看当前状态\n");
    printf("  fan json                   输出单行 JSON 状态(供 Web 端解析)\n");
    printf("  fan mode                   查看当前控制模式\n");
    printf("  fan mode off|manual|auto   切换控制模式\n");
    printf("  fan duty <0-100>           设置手动占空比(%%)\n");
    printf("  fan rpm <target>           设置闭环目标转速(RPM)\n");
    printf("  fan pid [kp ki kd]         查看/设置闭环 PID 增益\n");
    printf("  fan cal [n]                自动校准, n=采样点数(默认%d, %d~%d)\n",
           FAN_CAL_DEFAULT_SAMPLES, FAN_CAL_MIN_SAMPLES, FAN_CAL_MAX_SAMPLES);
    printf("  fan point list             查看校准点表\n");
    printf("  fan point add <duty> <rpm> 手动添加校准点\n");
    printf("  fan point del <id>         删除指定校准点\n");
    printf("  fan point reset            恢复默认点表\n");
    printf("  fan save                   保存配置到 NVS\n");
    printf("  fan reset                  恢复出厂默认参数与点表\n");
    printf("\n");
}

static bool parse_float_arg(const char *s, float *out)
{
    char *end = NULL;
    float v = strtof(s, &end);
    if (end == s || *end != '\0' || !isfinite(v)) {
        return false;
    }
    *out = v;
    return true;
}

static bool parse_uint_arg(const char *s, uint32_t *out)
{
    /* strtoul 会把 "-1" 解析成很大的无符号数，这里显式拒绝负号 */
    if (s[0] == '-') {
        return false;
    }
    char *end = NULL;
    unsigned long v = strtoul(s, &end, 10);
    if (end == s || *end != '\0') {
        return false;
    }
    *out = (uint32_t)v;
    return true;
}

static bool parse_int_arg(const char *s, int *out)
{
    char *end = NULL;
    long v = strtol(s, &end, 10);
    if (end == s || *end != '\0') {
        return false;
    }
    *out = (int)v;
    return true;
}

static void print_status(void)
{
    fan_status_t st;
    fan_ctrl_get_status(&st);

    printf("-----------------------------------------\n");
    printf(" mode        : %s\n", fan_mode_to_str(st.mode));
    printf(" state       : %s\n", fan_state_to_str(st.state));
    printf(" rpm         : %" PRIu32 "\n", st.rpm);
    printf(" target rpm  : %" PRIu32 "\n", st.target_rpm);
    printf(" duty        : %.1f %%\n", st.duty);
    printf(" manual duty : %.1f %%\n", st.manual_duty);
    printf(" points      : %u (%" PRIu32 " ~ %" PRIu32 " RPM)\n",
           st.point_count, st.rpm_min, st.rpm_max);
    printf(" min duty    : %.1f %%\n", st.min_duty);
    if (st.calibrating) {
        printf(" calibrating : yes (%u/%u)\n", st.cal_done, st.cal_total);
    } else {
        printf(" calibrating : no\n");
    }
    printf(" restarts    : %" PRIu32 "\n", st.restart_count);
    printf(" uptime      : %" PRIu32 " s\n", st.run_time_s);
    float kp, ki, kd;
    fan_ctrl_get_pid(&kp, &ki, &kd);
    printf(" pid         : kp=%.4f ki=%.4f kd=%.4f\n", kp, ki, kd);
    printf(" tach pulses : %" PRIu32 " / period\n", fan_tach_get_last_pulses());
    printf("-----------------------------------------\n");
}

static void print_points(void)
{
    int n = fan_ctrl_get_point_count();
    if (n <= 0) {
        printf("点表为空\n");
        return;
    }

    printf("-----------------------------------------\n");
    printf(" id   duty(%%)    rpm\n");
    for (int i = 0; i < n; i++) {
        fan_point_t p;
        if (fan_ctrl_get_point(i, &p)) {
            printf(" %2d   %6.1f  %6" PRIu32 "\n", i, p.duty, p.rpm);
        }
    }
    printf("-----------------------------------------\n");
}

static int cmd_fan(int argc, char **argv)
{
    if (argc < 2) {
        print_help();
        return 0;
    }

    const char *sub = argv[1];

    if (strcmp(sub, "status") == 0) {
        print_status();
        return 0;
    }

    if (strcmp(sub, "json") == 0) {
        /* 单行 JSON，供 Web Serial 等外部程序解析 */
        fan_status_t st;
        fan_ctrl_get_status(&st);
        float kp, ki, kd;
        fan_ctrl_get_pid(&kp, &ki, &kd);

        char buf[1536];
        int len = snprintf(buf, sizeof(buf),
            "{\"mode\":\"%s\",\"state\":\"%s\",\"rpm\":%" PRIu32 ",\"target\":%" PRIu32
            ",\"duty\":%.1f,\"manual\":%.1f,\"min_duty\":%.1f,\"pmin\":%" PRIu32
            ",\"pmax\":%" PRIu32 ",\"points\":%u,\"cal\":%s,\"cal_done\":%u,"
            "\"cal_total\":%u,\"restarts\":%" PRIu32 ",\"uptime\":%" PRIu32
            ",\"kp\":%.4f,\"ki\":%.4f,\"kd\":%.4f,\"plist\":[",
            fan_mode_to_str(st.mode), fan_state_to_str(st.state),
            st.rpm, st.target_rpm, st.duty, st.manual_duty, st.min_duty,
            st.rpm_min, st.rpm_max, (unsigned)st.point_count,
            st.calibrating ? "true" : "false",
            (unsigned)st.cal_done, (unsigned)st.cal_total,
            st.restart_count, st.run_time_s, kp, ki, kd);

        if (len < 0) {
            len = 0;
        } else if (len >= (int)sizeof(buf)) {
            /* snprintf 返回的是期望长度，实际已截断，钳到最后一个有效字符 */
            len = (int)sizeof(buf) - 1;
        }

        int n = fan_ctrl_get_point_count();
        for (int i = 0; i < n; i++) {
            if (len >= (int)sizeof(buf) - 64) {
                break;
            }
            fan_point_t p;
            if (!fan_ctrl_get_point(i, &p)) {
                continue;
            }
            int avail = (int)sizeof(buf) - len;
            int w = snprintf(buf + len, (size_t)avail,
                             "%s{\"d\":%.1f,\"r\":%" PRIu32 "}",
                             (i == 0) ? "" : ",", p.duty, p.rpm);
            if (w < 0) {
                break;
            }
            if (w >= avail) {
                /* 空间不足，放弃该点，保证输出仍是完整 JSON */
                break;
            }
            len += w;
        }

        if (len < (int)sizeof(buf) - 2) {
            snprintf(buf + len, sizeof(buf) - (size_t)len, "]}");
        }
        printf("%s\n", buf);
        return 0;
    }

    if (strcmp(sub, "mode") == 0) {
        if (argc < 3) {
            printf("当前模式: %s\n", fan_mode_to_str(fan_ctrl_get_mode()));
            return 0;
        }
        fan_mode_t mode;
        if (strcmp(argv[2], "off") == 0) {
            mode = FAN_MODE_OFF;
        } else if (strcmp(argv[2], "manual") == 0) {
            mode = FAN_MODE_MANUAL;
        } else if (strcmp(argv[2], "auto") == 0) {
            mode = FAN_MODE_AUTO;
        } else {
            printf("未知模式: %s (可选 off/manual/auto)\n", argv[2]);
            return 1;
        }
        fan_ctrl_set_mode(mode);
        printf("模式已切换为: %s\n", fan_mode_to_str(fan_ctrl_get_mode()));
        return 0;
    }

    if (strcmp(sub, "duty") == 0) {
        float pct;
        if (argc < 3 || !parse_float_arg(argv[2], &pct) || pct < 0.0f || pct > 100.0f) {
            printf("用法: fan duty <0-100>\n");
            return 1;
        }
        fan_ctrl_set_manual_mode(pct);
        printf("手动占空比已设为 %.1f%%\n", pct);
        return 0;
    }

    if (strcmp(sub, "rpm") == 0) {
        uint32_t rpm;
        if (argc < 3 || !parse_uint_arg(argv[2], &rpm) || rpm > FAN_RPM_MAX_INPUT) {
            printf("用法: fan rpm <0-%d>\n", FAN_RPM_MAX_INPUT);
            return 1;
        }
        fan_ctrl_set_auto_target(rpm);

        fan_status_t st;
        fan_ctrl_get_status(&st);
        printf("闭环目标转速已设为 %" PRIu32 " RPM\n", st.target_rpm);
        return 0;
    }

    if (strcmp(sub, "pid") == 0) {
        float kp, ki, kd;
        if (argc < 3) {
            fan_ctrl_get_pid(&kp, &ki, &kd);
            printf("闭环 PID 增益: kp=%.4f ki=%.4f kd=%.4f\n", kp, ki, kd);
            return 0;
        }
        if (argc < 5 ||
            !parse_float_arg(argv[2], &kp) ||
            !parse_float_arg(argv[3], &ki) ||
            !parse_float_arg(argv[4], &kd) ||
            kp < 0.0f || ki < 0.0f || kd < 0.0f) {
            printf("用法: fan pid [kp ki kd] (增益 >= 0)\n");
            return 1;
        }
        fan_ctrl_set_pid(kp, ki, kd);
        fan_ctrl_get_pid(&kp, &ki, &kd);
        printf("闭环 PID 增益已设置: kp=%.4f ki=%.4f kd=%.4f (fan save 持久化)\n",
               kp, ki, kd);
        return 0;
    }

    if (strcmp(sub, "cal") == 0) {
        int samples = FAN_CAL_DEFAULT_SAMPLES;
        if (argc >= 3) {
            uint32_t v;
            if (!parse_uint_arg(argv[2], &v) || v < FAN_CAL_MIN_SAMPLES || v > FAN_CAL_MAX_SAMPLES) {
                printf("用法: fan cal [%d~%d]\n", FAN_CAL_MIN_SAMPLES, FAN_CAL_MAX_SAMPLES);
                return 1;
            }
            samples = (int)v;
        }

        esp_err_t err = fan_ctrl_start_calibration(samples);
        if (err == ESP_OK) {
            printf("自动校准已启动, %d 个采样点, 请等待完成...\n", samples);
        } else if (err == ESP_ERR_INVALID_STATE) {
            printf("正在校准中, 请等待完成\n");
            return 1;
        } else {
            printf("启动校准失败: %s\n", esp_err_to_name(err));
            return 1;
        }
        return 0;
    }

    if (strcmp(sub, "point") == 0) {
        if (argc < 3) {
            printf("用法: fan point <list|add|del|reset>\n");
            return 0;
        }

        const char *act = argv[2];

        if (strcmp(act, "list") == 0) {
            print_points();
            return 0;
        }

        if (strcmp(act, "add") == 0) {
            float duty;
            uint32_t rpm;
            if (argc < 5 ||
                !parse_float_arg(argv[3], &duty) ||
                !parse_uint_arg(argv[4], &rpm) ||
                duty < 0.0f || duty > 100.0f ||
                rpm == 0 || rpm > FAN_RPM_MAX_INPUT) {
                printf("用法: fan point add <duty 0-100> <rpm 1-%d>\n", FAN_RPM_MAX_INPUT);
                return 1;
            }
            esp_err_t err = fan_ctrl_add_point(duty, rpm);
            if (err == ESP_OK) {
                printf("已添加校准点: duty=%.1f%% rpm=%" PRIu32 "\n", duty, rpm);
                return 0;
            }
            printf("添加失败: %s\n", esp_err_to_name(err));
            return 1;
        }

        if (strcmp(act, "del") == 0) {
            int id;
            if (argc < 4 || !parse_int_arg(argv[3], &id)) {
                printf("用法: fan point del <id>\n");
                return 1;
            }
            esp_err_t err = fan_ctrl_del_point(id);
            if (err == ESP_OK) {
                printf("已删除校准点 %d\n", id);
                return 0;
            }
            printf("删除失败: 索引无效\n");
            return 1;
        }

        if (strcmp(act, "reset") == 0 || strcmp(act, "rest") == 0) {
            fan_ctrl_reset_points();
            printf("点表已恢复默认\n");
            return 0;
        }

        printf("未知操作: %s\n", act);
        printf("用法: fan point <list|add|del|reset>\n");
        return 1;
    }

    if (strcmp(sub, "save") == 0) {
        if (fan_ctrl_save() == ESP_OK) {
            printf("配置已保存\n");
            return 0;
        }
        printf("保存失败\n");
        return 1;
    }

    if (strcmp(sub, "reset") == 0) {
        fan_ctrl_reset_default();
        printf("已恢复出厂默认参数与点表\n");
        return 0;
    }

    printf("未知子命令: %s\n", sub);
    print_help();
    return 1;
}

esp_err_t fan_console_start(void)
{
    esp_console_repl_config_t repl_cfg = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_cfg.prompt = "fan>";
    repl_cfg.max_cmdline_length = 160;

    esp_console_repl_t *repl = NULL;
    esp_err_t err;

#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    /* ESP32-C3 原生 USB，日志与命令共用一根 USB 线 */
    esp_console_dev_usb_serial_jtag_config_t dev_cfg = {};
    err = esp_console_new_repl_usb_serial_jtag(&dev_cfg, &repl_cfg, &repl);
#elif CONFIG_ESP_CONSOLE_UART_DEFAULT || CONFIG_ESP_CONSOLE_UART_CUSTOM
    esp_console_dev_uart_config_t dev_cfg = {
        .channel     = CONFIG_ESP_CONSOLE_UART_NUM,
        .baud_rate   = CONFIG_ESP_CONSOLE_UART_BAUDRATE,
        .tx_gpio_num = -1,
        .rx_gpio_num = -1,
    };
    err = esp_console_new_repl_uart(&dev_cfg, &repl_cfg, &repl);
#else
#error "控制台需要 CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG 或 CONFIG_ESP_CONSOLE_UART_DEFAULT"
#endif

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "创建串口控制台失败: %s", esp_err_to_name(err));
        return err;
    }

    const esp_console_cmd_t fan_cmd = {
        .command = "fan",
        .help    = "风扇控制命令 (status/json/mode/duty/rpm/pid/cal/point/save/reset)",
        .hint    = NULL,
        .func    = &cmd_fan,
    };
    err = esp_console_cmd_register(&fan_cmd);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "注册 fan 命令失败: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_console_register_help_command();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "注册 help 命令失败: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_console_start_repl(repl);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "启动控制台失败: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "串口控制台已启动，输入 help 查看命令");
    return ESP_OK;
}
