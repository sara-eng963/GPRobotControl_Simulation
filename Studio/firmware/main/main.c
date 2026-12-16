#include <stdio.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "motor_service.h"
#include "studio_protocol.h"

void app_main(void)
{
    motor_service_init();
    setvbuf(stdin, NULL, _IONBF, 0);
    char line[64];
    size_t length = 0;
    bool overflow = false;
    int64_t next_ready = 0;
    for (;;) {
        motor_service_idle();
        if (esp_timer_get_time() >= next_ready && !length && !overflow) {
            puts("STUDIO_READY,1");
            fflush(stdout);
            next_ready = esp_timer_get_time() + 1000000;
        }
        // Bounded work per pass; continue draining CAN even while idle.
        for (unsigned i = 0; i < 64; ++i) {
            int c = getchar();
            if (c == EOF) {
                clearerr(stdin);
                break;
            }
            if (c == '\r' || c == '\n') {
                if (length && !overflow) {
                    line[length] = '\0';
                    studio_dispatch(line);
                }
                length = 0;
                overflow = false;
            } else if (length + 1 < sizeof line && !overflow && c >= 32 && c <= 126) {
                line[length++] = (char)c;
            } else {
                overflow = true;
            }
        }
        vTaskDelay(1);
    }
}
