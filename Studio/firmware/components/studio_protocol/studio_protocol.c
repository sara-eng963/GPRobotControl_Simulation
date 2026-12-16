#include "studio_protocol.h"
#include "motor_service.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <inttypes.h>
#include <string.h>

void studio_dispatch(const char *line)
{
    // Explicit CAN recovery is transport-only; no motor writes.
    bool hello = strncmp(line, "HELLO,", 6) == 0;
    bool recover = strncmp(line, "CAN_RECOVER,", 12) == 0;
    if (!hello && !recover && strncmp(line, "DETECT,", 7) != 0) return;
    const char *p = line + (hello ? 6 : recover ? 12 : 7);
    uint32_t id = 0;
    if (!*p) return;
    for (; *p; ++p) {
        if (*p < '0' || *p > '9') return;
        uint32_t digit = (uint32_t)(*p - '0');
        if (id > (UINT32_MAX - digit) / 10U) return;
        id = id * 10U + digit;
    }
    if (!id) return;
    if (hello) {
        printf("STUDIO,2,%" PRIu32 ",READY\n", id);
        fflush(stdout);
        return;
    }

    if (recover) {
        const char *error = motor_service_recover_transport();
        if (error)
            printf("STUDIO,2,%" PRIu32 ",ERR,%s\n", id, error);
        else
            printf("STUDIO,2,%" PRIu32 ",RECOVERED\n", id);
        fflush(stdout);
        return;
    }

    MotorDetection result = {0};
    const char *error = motor_service_detect(&result);
    if (error) {
        motor_service_report_transport();
        printf("STUDIO,2,%" PRIu32 ",ERR,%s\n", id, error);
    } else {
        printf("STUDIO,2,%" PRIu32 ",OK,%u,%u,%u,%u,%u,%u\n",
            id, (unsigned)result.node, (unsigned)result.nmt,
            (unsigned)result.configured_node, (unsigned)result.controlword,
            (unsigned)result.statusword, (unsigned)result.mode);
    }
    fflush(stdout);
}
