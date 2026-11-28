idf_component_register(
    SRCS "main.c"
         "fan_pwm.c"
         "fan_tach.c"
         "fan_ctrl.c"
         "fan_console.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        esp_driver_gpio
        esp_driver_ledc
        esp_driver_pcnt
        esp_driver_uart
        esp_timer
        nvs_flash
        console
)
