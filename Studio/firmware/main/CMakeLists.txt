idf_component_register(SRCS "main.c" "esp32_platform.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES studio_protocol motor_service can_protocol esp_timer freertos)
