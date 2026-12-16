#include "studio_protocol.h"
#include "motor_service.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <inttypes.h>
#include <string.h>

static bool (*realtime_output)(const char *);
void studio_set_realtime_output(bool (*enqueue)(const char *))
{
    realtime_output=enqueue;
}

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
    bool fault_disable = len == 13 && !memcmp(line, "FAULT_DISABLE", len);
    bool apply = len == 10 && !memcmp(line, "APPLY_NODE", len);
    bool save = len == 9 && !memcmp(line, "SAVE_NODE", len);
    bool init = len == 10 && !memcmp(line, "MOTOR_INIT", len);
    bool prepare = len == 12 && !memcmp(line,"MODE_PREPARE",len);
    bool start = len == 10 && !memcmp(line,"MODE_START",len);
    bool stop = len == 9 && !memcmp(line,"MODE_STOP",len);
    bool status = len == 11 && !memcmp(line,"MODE_STATUS",len);
    bool end = len == 8 && !memcmp(line,"MODE_END",len);
    if (motor_service_realtime()) {
        char reply[160];
        const char *e=NULL;
        if(*p || !(status || stop || end)) e="MODE_RUNNING";
        else if(stop) e=motor_service_mode_stop();
        else if(end) e=motor_service_mode_end();
        if(e) snprintf(reply,sizeof reply,"STUDIO,3,%" PRIu32 ",ERR,%s",id,e);
        else {
            MotorModeStatus s={0};
            motor_service_mode_status(&s);
            snprintf(reply,sizeof reply,"STUDIO,3,%" PRIu32 ",MODE_STATE,%u,%u,%u,%u,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%s",
                id,(unsigned)s.state,(unsigned)s.mode,s.step,s.total,
                s.position,s.velocity,s.statusword,s.reason);
        }
        if(!realtime_output || !realtime_output(reply)) motor_service_signal_stop();
        return;
    }
    if (apply || save || init || prepare || fault_disable) {
        if (*p++ != ',' || !decimal(&p, &a) || a < 1 || a > 126) return;
        if (apply && (*p++ != ',' || !decimal(&p, &b) || b < 1 || b > 126)) return;
    }
    MotorSettling settling = {0};
    if (prepare && (a==1 || a==3)) {
        if (*p++ != ',' || !decimal(&p,&settling.timeout_ms) ||
            *p++ != ',' || !decimal(&p,&settling.samples) ||
            *p++ != ',' || !decimal(&p,&settling.interval_ms)) {
            printf("STUDIO,3,%" PRIu32 ",ERR,SETTLING_SETTINGS_REQUIRED\n",id);
            fflush(stdout);
            return;
        }
    }
    MotorInitSettings settings = {0};
    if (init) {
        uint32_t *fields[] = {&settings.producer, &settings.consumer_timeout,
            &settings.current_limit, &settings.profile_velocity, &settings.profile_acceleration};
        for (size_t i = 0; i < sizeof fields / sizeof fields[0]; ++i)
            if (*p++ != ',' || !decimal(&p, fields[i])) return;
        if(*p==',') {
            ++p;
            if(!decimal(&p,&settings.pending_clearance_confirmed) ||
                settings.pending_clearance_confirmed>1) return;
            if(*p==',') {
                ++p;
                if(!decimal(&p,&settings.nominal_voltage) ||
                   (settings.nominal_voltage!=24 && settings.nominal_voltage!=36)) return;
            }
        }
    }
    if (*p || !(hello || detect || recover || fault_disable || apply || save || init || prepare || start || stop || status || end)) return;
    if(fault_disable) {
        MotorInitReport r={0};
        const char *e=motor_service_fault_disable((uint8_t)a,&r);
        if(e) {
            motor_service_report_transport();
            printf("STUDIO,3,%" PRIu32 ",ERR,%s\n",id,e);
        } else printf("STUDIO,3,%" PRIu32 ",FAULT_DISABLED\n",id);
        fflush(stdout);
        return;
    }
    if (prepare || start || stop || status || end) {
        const char *e=prepare?motor_service_mode_prepare((uint8_t)a,(a==1 || a==3)?&settling:NULL):
            start?motor_service_mode_start():stop?motor_service_mode_stop():
            end?motor_service_mode_end():NULL;
        if (e) printf("STUDIO,3,%" PRIu32 ",ERR,%s\n",id,e);
        else {
            MotorModeStatus s={0};
            motor_service_mode_status(&s);
            printf("STUDIO,3,%" PRIu32 ",MODE_STATE,%u,%u,%u,%u,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%s\n",
                id,(unsigned)s.state,(unsigned)s.mode,s.step,s.total,
                s.position,s.velocity,s.statusword,s.reason);
        }
        fflush(stdout);
        return;
    }
    if (!init) {
        const char *e=motor_service_mode_end();
        if (e) { printf("STUDIO,3,%" PRIu32 ",ERR,%s\n",id,e); fflush(stdout); return; }
    }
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
    if (init) {
        MotorInitReport r = {0};
        const char *e = motor_service_initialize((uint8_t)a, &settings, &r);
        if (e) {
            motor_service_report_transport();
            printf("STUDIO,3,%" PRIu32 ",ERR,%s\n", id, e);
        } else {
            const uint32_t values[] = {r.node, r.nmt, r.mode, r.cw, r.sw, r.pwm, r.alarm,
                r.sync, r.cache, r.velocity_target, r.position, r.velocity, r.current,
                r.producer, r.consumer, r.current_limit, r.voltage,
                r.profile_velocity, r.profile_acceleration, r.disable_writes};
            printf("STUDIO,3,%" PRIu32 ",INITIALIZED", id);
            for (size_t i = 0; i < sizeof values / sizeof values[0]; ++i)
                printf(",%" PRIu32, values[i]);
            puts("");
        }
        fflush(stdout);
        return;
    }
    MotorDetection r = {0};
    const char *e = apply ? motor_service_apply_node((uint8_t)a, (uint8_t)b, &r) :
        save ? motor_service_save_node((uint8_t)a, &r) :
        motor_service_detect(&r);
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
