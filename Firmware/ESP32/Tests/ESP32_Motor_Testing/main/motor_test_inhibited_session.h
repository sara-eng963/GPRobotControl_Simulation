#ifndef MOTOR_TEST_INHIBITED_SESSION_H
#define MOTOR_TEST_INHIBITED_SESSION_H
/* Shared inhibited 04/7F diagnostics. Not a motion supervisor. */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "can_backend_twai.h"
#include "canopen_sdo.h"
#include "canopen_ids.h"
#include "canopen_heartbeat.h"
#define NODE TEST_NODE
static CanBackend prep_bus={0};
static bool prep_require_preop=false;
/* Opt-in strict alarm-only receive policy for C08. Default unchanged. */
static bool prep_require_alarm=false;
static int64_t prep_last_alarm=0;
static bool prep_keepalive=false;
static unsigned prep_keepalive_sent=0;
static int64_t prep_next_hb=0,prep_last_drive=0,prep_session_end=0;
static CanFrame prep_hb={0};
static const char *prep_failure=NULL;
static bool prep_fail(const char *reason){
    if(!prep_failure)prep_failure=reason;
    return false;
}
#define PREP_TRACE_CAP 1024U
static struct { int64_t t; const char *event; CanFrame f; } prep_log[PREP_TRACE_CAP];
static unsigned prep_log_n=0;
static bool prep_log_overflow=false;
static void prep_print_frame(int64_t t,const char *event,const CanFrame *f) {
    printf("FRAME,%" PRId64 ",%s,0x%03X,%u,",t,event,(unsigned)f->id,(unsigned)f->dlc);
    for(unsigned i=0;i<f->dlc && i<8;++i) printf("%02X",(unsigned)f->data[i]);
    putchar('\n');
}
static void prep_trace(const char *event,const CanFrame *f){
    int64_t t=esp_timer_get_time();
    if(!prep_keepalive){prep_print_frame(t,event,f);return;}
    if(prep_log_n>=PREP_TRACE_CAP){prep_log_overflow=true;return;}
    prep_log[prep_log_n].t=t;
    prep_log[prep_log_n].event=event;
    prep_log[prep_log_n++].f=*f;
}
static inline void prep_flush(void){
    for(unsigned i=0;i<prep_log_n;i++)
        prep_print_frame(prep_log[i].t,prep_log[i].event,&prep_log[i].f);
    printf("BUFFERED_TRACE,count=%u,overflow=%u\n",prep_log_n,(unsigned)prep_log_overflow);
}
/* Single-owner heartbeat service, active only for the bounded D05 session.
 * No retry, catch-up burst, or heartbeat restoration after a fault. */
static inline bool prep_service(void){
    if(!prep_keepalive)return true;
    int64_t now=esp_timer_get_time();
    if(prep_log_overflow)return prep_fail("TRACE_OVERFLOW");
    if(now>=prep_session_end)return prep_fail("SESSION_DEADLINE");
    if(!prep_last_drive||now-prep_last_drive>300000)return prep_fail("DRIVE_HEARTBEAT_STALE");
    if(now-prep_next_hb>20000)return prep_fail("CONTROLLER_HEARTBEAT_LATE");
    if(now<prep_next_hb)return true;
    prep_trace("CONTROLLER_HB_TX_REQUEST",&prep_hb);
    if(can_backend_send(&prep_bus,&prep_hb)!=CAN_BACKEND_OK)return prep_fail("HEARTBEAT_TX_FAILURE");
    prep_trace("CONTROLLER_HB_TX_DONE",&prep_hb);
    ++prep_keepalive_sent;
    prep_next_hb+=100000;
    return true;
}
static bool prep_is_sdo(const CanFrame *f){return f->id>=0x581U && f->id<=0x5FFU;}
static bool prep_forbidden_frame(const CanFrame *f) {
    if(f->id==canopen_heartbeat_id(127U))return true;
    if(prep_require_alarm){
        if(f->id!=canopen_heartbeat_id(NODE)||f->dlc!=1U||f->data[0]!=4U)return true;
        prep_last_alarm=esp_timer_get_time();
        return false;
    }
    if(f->id==canopen_heartbeat_id(NODE)){
        if(f->dlc!=1 || (f->data[0]!=0x7F && (prep_require_preop || f->data[0]!=0x04)))return true;
        if(f->data[0]==0x7FU)prep_last_drive=esp_timer_get_time();
        if(prep_keepalive)prep_trace("DRIVE_HEARTBEAT",f);
        return false;
    }
    if(prep_keepalive && f->id>=0x701U && f->id<=0x77FU)return true;
    for(unsigned i=0;i<4;i++)
        if(f->id==0x180U+i*0x100U+NODE)return true;
    return false;
}
static bool prep_drain(void) {
    int64_t end=esp_timer_get_time()+10000;
    for(;;){
        CanFrame f={0}; CanBackendResult r=can_backend_receive(&prep_bus,&f);
        if(r==CAN_BACKEND_WOULD_BLOCK)return true;
        if(r!=CAN_BACKEND_OK)return prep_fail("RX_BACKEND_ERROR");
        if(esp_timer_get_time()>=end)return prep_fail("RX_DRAIN_DEADLINE");
        if(prep_is_sdo(&f)){prep_trace("ORPHAN_SDO",&f);return prep_fail("ORPHAN_SDO");}
        if(prep_forbidden_frame(&f)){prep_trace("UNEXPECTED_STATE",&f);return prep_fail("UNEXPECTED_STATE");}
    }
}
/* Reserve time before the next heartbeat rather than starting a fresh SDO
 * at the end of its period. Drain RX while waiting, no concurrent CAN sender.
 * Existing 20 ms lateness, 300 ms freshness and 2 s drive watchdog unchanged. */
static inline bool prep_before_sdo(void){
    if(!prep_drain()||!prep_service())return false;
    if(prep_require_alarm&&(!prep_last_alarm||esp_timer_get_time()-prep_last_alarm>300000LL))
        return prep_fail("ALARM_HEARTBEAT_STALE");
    if(!prep_keepalive)return true;
    int64_t now=esp_timer_get_time();
    if(prep_next_hb-now>35000)return true;
    int64_t boundary=prep_next_hb;
    while(esp_timer_get_time()<boundary){
        if(!prep_drain()||!prep_service())return false;
        vTaskDelay(1);
    }
    return prep_drain()&&prep_service();
}
static bool prep_exchange(const CanFrame *tx,uint16_t idx,uint8_t sub,uint8_t width,bool write,uint32_t *value){
    if(!prep_before_sdo())return false;
    prep_trace("TX_REQUEST",tx);
    if(can_backend_send(&prep_bus,tx)!=CAN_BACKEND_OK)return prep_fail("SDO_TX_FAILURE");
    prep_trace("TX_DONE_OBSERVED",tx);
    int64_t end=esp_timer_get_time()+250000;
    while(esp_timer_get_time()<end){
        CanFrame rx={0}; CanopenSdoResponse p={0};
        CanBackendResult r=can_backend_receive(&prep_bus,&rx);
        if(r==CAN_BACKEND_WOULD_BLOCK){if(!prep_service())return false;vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK)return prep_fail("RX_BACKEND_ERROR");
        /* In alarm-only mode, a solicited SDO response must reach the
         * transaction matcher below, not the heartbeat-only classifier.
         * Unsolicited SDOs are still rejected by prep_drain/observe_state.
         * Wrong node/index/subindex/type/width/deadline still fail below. */
        if(!(prep_require_alarm&&prep_is_sdo(&rx))&&prep_forbidden_frame(&rx)){
            prep_trace("UNEXPECTED_STATE",&rx);return prep_fail("UNEXPECTED_STATE");
        }
        if(!prep_is_sdo(&rx))continue;
        prep_trace("RX_OBSERVED",&rx);
        if(esp_timer_get_time()>=end||rx.id!=canopen_sdo_tx_id(NODE)||!canopen_sdo_parse_response(NODE,&rx,&p)||p.index!=idx||p.subindex!=sub)return prep_fail("SDO_RESPONSE_MISMATCH");
        if(p.type==CANOPEN_SDO_RESPONSE_ABORT){printf("ABORT,0x%08" PRIX32 "\n",p.abort_code);return prep_fail("SDO_ABORT");}
        if(write)return p.type==CANOPEN_SDO_RESPONSE_WRITE_OK||prep_fail("SDO_ACK_TYPE");
        if(p.type!=CANOPEN_SDO_RESPONSE_READ||p.data_size!=width)return prep_fail("SDO_READ_TYPE_OR_WIDTH");
        *value=p.value;
        if(!prep_keepalive)printf("READ,0x%04X,%u,%u,0x%08" PRIX32 "\n",(unsigned)idx,(unsigned)sub,(unsigned)width,*value);
        return true;
    }
    printf("TIMEOUT,0x%04X,%u\n",(unsigned)idx,(unsigned)sub);
    return prep_fail("SDO_TIMEOUT");
}
static bool prep_read_object(uint16_t idx,uint8_t sub,uint8_t width,uint32_t *value){
    CanFrame f={0};
    return canopen_sdo_build_read(NODE,idx,sub,&f)&&prep_exchange(&f,idx,sub,width,false,value);
}
static bool prep_observe_state(uint8_t expected){
    int64_t end=esp_timer_get_time()+3500000;
    unsigned consecutive=0,pdo_count=0;
    while(esp_timer_get_time()<end){
        CanFrame rx={0};CanopenHeartbeat h={0};
        CanBackendResult r=can_backend_receive(&prep_bus,&rx);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK||prep_is_sdo(&rx)||rx.id==canopen_heartbeat_id(127U))return false;
        if(rx.id==canopen_heartbeat_id(NODE)){
            prep_trace("HEARTBEAT",&rx);
            if(!canopen_heartbeat_parse(&rx,&h)||h.node_id!=NODE||h.state==0)return false;
            if(h.state==expected)++consecutive;else return false;
            if(prep_require_alarm){if(h.state!=4U)return false;prep_last_alarm=esp_timer_get_time();}
        }else if(prep_require_alarm)return prep_fail("ALARM_UNEXPECTED_TRAFFIC");
        for(unsigned i=0;i<4;i++)if(rx.id==0x180U+i*0x100U+NODE)++pdo_count;
    }
    printf("STATE_EXPECTED,0x%02X,consecutive=%u,tpdo_seen=%u\n",(unsigned)expected,consecutive,pdo_count);
    return consecutive>=3 && pdo_count==0;
}
static bool prep_read_eq(uint16_t idx,uint8_t sub,uint8_t width,uint32_t expected){
    uint32_t value=0;
    if(!prep_read_object(idx,sub,width,&value))return false;
    if(value!=expected){
        printf("MISMATCH,0x%04X,%u,actual=0x%08" PRIX32 ",expected=0x%08" PRIX32 "\n",(unsigned)idx,(unsigned)sub,value,expected);
        return prep_fail("READBACK_MISMATCH");
    }
    return true;
}
static inline bool prep_unchanged(void){
    return prep_read_eq(0x2615,0,2,NODE)&&prep_read_eq(0x6040,0,2,2)&&
        prep_read_eq(0x6041,0,2,0x0414)&&prep_read_eq(0x6060,0,1,7)&&
        prep_read_eq(0x1016,1,4,0x007F07D0)&&prep_read_eq(0x1017,0,2,100)&&
        prep_read_eq(0x1403,2,1,1);
}
static bool prep_monitor(int64_t end,bool *preop,bool *relatched,
                    int64_t last_tx,unsigned *count){
    while(esp_timer_get_time()<end){
        CanFrame rx={0};
        CanBackendResult r=can_backend_receive(&prep_bus,&rx);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK||prep_is_sdo(&rx)||prep_forbidden_frame(&rx)||
           rx.id==canopen_heartbeat_id(127U))return false;
        if(rx.id!=canopen_heartbeat_id(NODE))continue;
        prep_trace("DRIVE_HEARTBEAT",&rx);
        ++*count;
        if(rx.data[0]==0x7FU)*preop=true;
        else if(*preop){
            if(!*relatched)
                printf("ALARM_RETURN,elapsed_since_last_tx_us=%" PRId64 "\n",
                       esp_timer_get_time()-last_tx);
            *relatched=true;
        }
    }
    return true;
}

#endif
