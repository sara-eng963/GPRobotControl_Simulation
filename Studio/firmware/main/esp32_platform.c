#include "esp32_platform.h"
#include "can_backend_twai.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static esp_timer_handle_t precise_timer;
static TaskHandle_t precise_owner;

static void precise_wake(void *arg)
{
    (void)arg;
    xTaskNotifyGive(precise_owner);
}
static bool wait_until_us(int64_t at)
{
    if (!precise_timer || xTaskGetCurrentTaskHandle()!=precise_owner) return false;
    while(esp_timer_get_time()<at) {
        int64_t left=at-esp_timer_get_time();
        if(left<=0) break;
        (void)esp_timer_stop(precise_timer);
        (void)ulTaskNotifyTake(pdTRUE,0);
        if(esp_timer_start_once(precise_timer,(uint64_t)left)!=ESP_OK) return false;
        (void)ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS((uint32_t)(left/1000)+20)+1);
        (void)esp_timer_stop(precise_timer);
    }
    return true;
}

static void wait_one_tick(void)
{
    vTaskDelay(1);
}

MotorServicePlatform esp32_platform_init(void)
{
    precise_owner=xTaskGetCurrentTaskHandle();
    esp_timer_create_args_t args={.callback=precise_wake,.name="motion_wait"};
    if(esp_timer_create(&args,&precise_timer)!=ESP_OK) precise_timer=NULL;
    MotorServicePlatform platform = {
        .prepare_detection = can_twai_readonly_epoch_begin,
        .transport_clean = can_twai_readonly_epoch_clean,
        .report_transport = can_twai_readonly_report,
        .recover_transport = can_twai_readonly_recover,
        .now_us = esp_timer_get_time,
        .wait = wait_one_tick,
        .wait_until = wait_until_us,
        .send_deadline = can_twai_send_deadline,
        .receive_timed = can_twai_receive_timed,
        .recover_isolated_sdo = can_twai_recover_isolated_sdo,
        .motion_transport_qualified = can_twai_motion_transport_qualified,
        .recover_idle_heartbeat = can_twai_recover_idle_heartbeat,
    };
    can_twai_init(&platform.can);
    return platform;
}
