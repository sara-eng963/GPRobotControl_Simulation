#include <stdio.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp32_platform.h"
#include "motor_service.h"
#include "studio_protocol.h"

void app_main(void)
{
    MotorServicePlatform platform = esp32_platform_init();
    if (!motor_service_init(&platform)) {
        puts("STUDIO_INIT_ERROR");
        return;
    }
    setvbuf(stdin, NULL, _IONBF, 0);
    char line[64];
    size_t length = 0;
    bool overflow = false;
    int64_t next_ready = 0;
    for (;;) {
        motor_service_idle();
        if (platform.now_us() >= next_ready && !length && !overflow) {
            puts("STUDIO_READY,1");
            fflush(stdout);
            next_ready = platform.now_us() + 1000000;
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
        platform.wait();
    }
}
