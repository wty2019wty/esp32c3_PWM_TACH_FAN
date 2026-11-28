/**
 * @file fan_console.c
 * @brief 串口命令行：查看状态、切换模式、设置占空比/目标转速、保存配置
 *
 * 命令一览：
 *   fan status              查看完整状态
 *   fan mode                查看当前模式
 *   fan mode off|manual|auto
 *   fan duty <0-100>        设置手动占空比并切到 manual
 *   fan rpm <target>        设置闭环目标转速并切到 auto
 *   fan min <rpm>           设置转速下限
 *   fan max <rpm>           设置转速上限
 *   fan save                保存配置到 NVS
 *   fan reset               恢复出厂默认参数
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

#include "esp_console.h"
#include "esp_log.h"

static const char *TAG = "fan_console";

static void print_help(void)
{
    printf("\n");
    printf("风扇控制命令:\n");
    printf("  fan status                 查看当前状态\n");
    printf("  fan mode                   查看当前控制模式\n");
    printf("  fan mode off|manual|auto   切换控制模式\n");
    printf("  fan duty <0-100>           设置手动占空比(%%)\n");
    printf("  fan rpm <target>           设置闭环目标转速(RPM)\n");
    printf("  fan min <rpm>              设置转速下限\n");
    printf("  fan max <rpm>              设置转速上限\n");
    printf("  fan save                   保存配置到 NVS\n");
    printf("  fan reset                  恢复出厂默认参数\n");
    printf("\n");
}

static bool parse_float_arg(const char *s, float *out)
{
    char *end = NULL;
    float v = strtof(s, &end);
    if (end == s || *end != '\0') {
        return false;
    }
    *out = v;
    return true;
}

static bool parse_uint_arg(const char *s, uint32_t *out)
{
    char *end = NULL;
    unsigned long v = strtoul(s, &end, 10);
    if (end == s || *end != '\0') {
        return false;
    }
    *out = (uint32_t)v;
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
    printf(" rpm range   : %" PRIu32 " ~ %" PRIu32 "\n", st.min_rpm, st.max_rpm);
    printf(" min duty    : %.1f %%\n", st.min_duty);
    printf(" restarts    : %" PRIu32 "\n", st.restart_count);
    printf(" uptime      : %" PRIu32 " s\n", st.run_time_s);
    printf(" tach pulses : %" PRIu32 " / period\n", fan_tach_get_last_pulses());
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
        fan_ctrl_set_manual_duty(pct);
        fan_ctrl_set_mode(FAN_MODE_MANUAL);
        printf("手动占空比已设为 %.1f%%\n", pct);
        return 0;
    }

    if (strcmp(sub, "rpm") == 0) {
        uint32_t rpm;
        if (argc < 3 || !parse_uint_arg(argv[2], &rpm)) {
            printf("用法: fan rpm <target>\n");
            return 1;
        }
        fan_ctrl_set_target_rpm(rpm);
        fan_ctrl_set_mode(FAN_MODE_AUTO);

        fan_status_t st;
        fan_ctrl_get_status(&st);
        printf("闭环目标转速已设为 %" PRIu32 " RPM\n", st.target_rpm);
        return 0;
    }

    if (strcmp(sub, "min") == 0) {
        uint32_t rpm;
        if (argc < 3 || !parse_uint_arg(argv[2], &rpm)) {
            printf("用法: fan min <rpm>\n");
            return 1;
        }
        fan_status_t st;
        fan_ctrl_get_status(&st);
        fan_ctrl_set_rpm_range(rpm, st.max_rpm);
        fan_ctrl_get_status(&st);
        printf("转速下限已设为 %" PRIu32 " RPM\n", st.min_rpm);
        return 0;
    }

    if (strcmp(sub, "max") == 0) {
        uint32_t rpm;
        if (argc < 3 || !parse_uint_arg(argv[2], &rpm)) {
            printf("用法: fan max <rpm>\n");
            return 1;
        }
        fan_status_t st;
        fan_ctrl_get_status(&st);
        fan_ctrl_set_rpm_range(st.min_rpm, rpm);
        fan_ctrl_get_status(&st);
        printf("转速上限已设为 %" PRIu32 " RPM\n", st.max_rpm);
        return 0;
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
        printf("已恢复出厂默认参数\n");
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
        .help    = "风扇控制命令 (status/mode/duty/rpm/min/max/save/reset)",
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
