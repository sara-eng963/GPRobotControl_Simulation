#include <stdio.h>
#include "can_backend_twai.h"

void app_main(void)
{
    CanBackend backend = {0};

    printf("\n===== D01: CONTROLLER BRING-UP =====\n");

    can_twai_init(&backend);

    if (!can_backend_valid(&backend)) {
        printf("D01 BACKEND INIT: FAIL\n");
        return;
    }

    can_twai_print_status();

    printf("\nD01 BACKEND INIT: PASS\n");
    printf("Application TX: DISABLED\n");
    printf("Physical motor verification: NOT RUN\n");
}
