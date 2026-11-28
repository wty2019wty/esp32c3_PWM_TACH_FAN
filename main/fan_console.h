/**
 * @file fan_console.h
 * @brief 串口命令行控制台
 */
#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化并启动串口 REPL 控制台
 *
 * 依赖 CONFIG_ESP_CONSOLE_UART_DEFAULT，命令为 `fan <子命令>`。
 *
 * @return ESP_OK 成功
 */
esp_err_t fan_console_start(void);

#ifdef __cplusplus
}
#endif
