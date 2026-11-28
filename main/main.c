/**
 * @file main.c
 * @brief ESP32-C3 四线风扇控制固件入口
 *
 * 硬件连接：
 *   GPIO1 -> 风扇 PWM 控制线（第 4 根）
 *   GPIO2 <- 风扇 TACH 转速反馈线（第 3 根，开集电极，需上拉）
 *   GND   -> 风扇 GND
 *   +12V  -> 风扇电源（独立供电，与 ESP32 共地）
 */
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "fan_cfg.h"
#include "fan_pwm.h"
#include "fan_tach.h"
#include "fan_ctrl.h"
#include "fan_console.h"

static const char *TAG = "main";

void app_main(void)
{
    ESP_LOGI(TAG, "==== ESP32-C3 四线风扇控制固件 ====");
    ESP_LOGI(TAG, "PWM=GPIO%d  TACH=GPIO%d", FAN_PWM_GPIO, FAN_TACH_GPIO);

    /* NVS 用于保存风扇配置 */
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS 需要重新格式化");
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(fan_pwm_init());
    ESP_ERROR_CHECK(fan_tach_init());
    ESP_ERROR_CHECK(fan_ctrl_init());

    /* 启动控制任务（内部先按 FAN_SPINUP_MS 执行全速起转） */
    fan_ctrl_start();

    /* 串口控制台失败不影响风扇按默认配置运行 */
    if (fan_console_start() != ESP_OK) {
        ESP_LOGW(TAG, "串口控制台启动失败，固件继续以默认配置运行");
    }
}
