#include "esp32_platform.h"
#include "can_backend_twai.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static void wait_one_tick(void)
{
    vTaskDelay(1);
}

MotorServicePlatform esp32_platform_init(void)
{
    MotorServicePlatform platform = {
        .prepare_detection = can_twai_readonly_epoch_begin,
        .transport_clean = can_twai_readonly_epoch_clean,
        .report_transport = can_twai_readonly_report,
        .recover_transport = can_twai_readonly_recover,
        .now_us = esp_timer_get_time,
        .wait = wait_one_tick,
    };
    can_twai_init(&platform.can);
    return platform;
}
