#include "studio_protocol.h"
#include "motor_service.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <inttypes.h>
#include <string.h>

static bool decimal(const char **p, uint32_t *value)
{
    uint32_t n = 0;
    if (**p < '0' || **p > '9') return false;
    while (**p >= '0' && **p <= '9') {
        uint32_t digit = (uint32_t)(**p - '0');
        if (n > (UINT32_MAX - digit) / 10U) return false;
        n = n * 10U + digit;
        ++*p;
    }
    *value = n;
    return true;
}

void studio_dispatch(const char *line)
{
    const char *comma = strchr(line, ',');
    if (!comma) return;
    size_t len = (size_t)(comma - line);
    const char *p = comma + 1;
    uint32_t id = 0, a = 0, b = 0;
    if (!decimal(&p, &id) || !id) return;
    bool hello = len == 5 && !memcmp(line, "HELLO", len);
    bool detect = len == 6 && !memcmp(line, "DETECT", len);
    bool recover = len == 11 && !memcmp(line, "CAN_RECOVER", len);
    bool apply = len == 10 && !memcmp(line, "APPLY_NODE", len);
    bool save = len == 9 && !memcmp(line, "SAVE_NODE", len);
    bool verify = len == 11 && !memcmp(line, "VERIFY_NODE", len);
    if (apply || save) {
        if (*p++ != ',' || !decimal(&p, &a) || a < 1 || a > 126) return;
        if (apply && (*p++ != ',' || !decimal(&p, &b) || b < 1 || b > 126)) return;
    }
    if (*p || !(hello || detect || recover || apply || save || verify)) return;
    if (hello) {
        printf("STUDIO,3,%" PRIu32 ",READY\n", id);
        fflush(stdout);
        return;
    }
    if (recover) {
        const char *e = motor_service_recover_transport();
        if (e) printf("STUDIO,3,%" PRIu32 ",ERR,%s\n", id, e);
        else printf("STUDIO,3,%" PRIu32 ",RECOVERED\n", id);
        fflush(stdout);
        return;
    }
    MotorDetection r = {0};
    const char *e = apply ? motor_service_apply_node((uint8_t)a, (uint8_t)b, &r) :
        save ? motor_service_save_node((uint8_t)a, &r) :
        verify ? motor_service_verify_node(&r) : motor_service_detect(&r);
    if (e) {
        motor_service_report_transport();
        printf("STUDIO,3,%" PRIu32 ",ERR,%s\n", id, e);
    } else {
        printf("STUDIO,3,%" PRIu32 ",OK,%u,%u,%u,%u,%u,%u,%u,%u\n",
            id, (unsigned)r.node, (unsigned)r.nmt, (unsigned)r.configured_node,
            (unsigned)r.controlword, (unsigned)r.statusword, (unsigned)r.mode,
            (unsigned)r.save_flag, (unsigned)r.phase);
    }
    fflush(stdout);
}
