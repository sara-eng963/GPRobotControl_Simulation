/* D08-T: read-only timing; D08-N: isolated inhibited cache initialization.
 * N allows one 607A download of freshly observed actual position only.
 * Neither path sends heartbeat, NMT, RPDO or SYNC. Streaming remains locked.
 * Raw register checks are not physical torque or motion assurance. */
#include "d2d_stream.h"
#include "d2d_timed.h"
#include "test_console.h"
#include "can_backend_twai.h"
#include "canopen_sdo.h"
#include "canopen_ids.h"
#include "canopen_heartbeat.h"
#include "canopen_nmt.h"
#include "avatar_m_pdo.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_attr.h"
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define NODE TEST_NODE
#define PERIOD_US 2000LL
#define N 1000U
#define BURST 100U
static CanBackend bus;
static const char *reason="NONE";
static unsigned hb,pdo1,pdo3,attempted,valid,late;
static int64_t last_hb;
static uint32_t cache,actual;
static int64_t latency[N],tx_latency[N],release_late[N];
static int64_t ordered[N];
static uint16_t bad_id;
static uint8_t bad_dlc,bad_data[8];
static uint16_t failed_index;
static uint32_t bad_value;
static bool neutral_only,neutral_attempted,neutral_ack;
static bool verify_only;
/* L is a separate, read-only mode1 transport experiment, not a motion profile. */
static bool mode1_benchmark,mode1_snapshot;
static bool reg4_timed_readonly;
/* Read-only campaign state is discovered, never programmed. */
static bool reg3_dynamic;
static uint8_t reg3_nmt=0xFFU;
static int64_t reg3_hb_limit_us=6000000LL;
static uint32_t mode1_rpdo_type,mode1_sync_control,mode1_cache;
static unsigned verify_velocity_excursions;
static int32_t verify_vel_min,verify_vel_max;
static uint32_t neutral_old,neutral_value;
static int64_t neutral_tx_us,neutral_ack_us;
static unsigned neutral_n;
static struct {const char *stage;int64_t t;uint32_t cw,sw,alarm,target,pos,vel;} neutral_trace[13];
static CanFrame neutral_tx,neutral_rx;
static bool hardware_hb,hardware_recovered,hardware_alarm_return;
static unsigned hardware_phase,hardware_hb_attempts,hardware_hb_done,hardware_cycles;
static unsigned hardware_state04,hardware_state05;
static int64_t hardware_first05,hardware_final04,hardware_last_tx,hardware_gap_min,hardware_gap_max;
static int64_t hardware_release_max,hardware_cycle_max,hardware_hb_release_max;
static int64_t hardware_hb_times[10];
static D2dBusInfo hardware_before,hardware_after;
static bool hardware_final_info,hardware_quiet;
/* I: cold configuration only; never a motion/readiness authorization. */
static bool init_only,init_preop_requested,init_preop_seen,init_fast_hb;
static bool cold_cache_only,cold_cache_attempted,cold_cache_ack;
static unsigned cold_cache_samples;
static unsigned init_preop_hb,init_writes,init_acks,init_verified;
static int64_t init_previous_hb,init_gap_min,init_gap_max;
static CanBackendResult receive_frame(CanFrame *f){
    if(!hardware_hb&&!reg4_timed_readonly)return can_backend_receive(&bus,f);
    if(!d2d_transport_ok())return CAN_BACKEND_ERROR;
    D2dRx r;
    if(!d2d_pop(&r))return CAN_BACKEND_WOULD_BLOCK;
    *f=r.frame;return CAN_BACKEND_OK;
}
static bool fail(const char *s){if(!strcmp(reason,"NONE"))reason=s;return false;}
static int64_t now(void){return esp_timer_get_time();}
static bool reject(const CanFrame *f,const char *s){
    bad_id=f->id;bad_dlc=f->dlc;memcpy(bad_data,f->data,8);
    return fail(s);
}
static bool observe(const CanFrame *f){
    if(f->id==canopen_heartbeat_id(NODE)&&f->dlc==1U){
        uint8_t state=f->data[0];
        if(reg3_dynamic){
            if(state!=4U&&state!=5U&&state!=0x7FU)return reject(f,"REG3_NMT_UNKNOWN_OR_REBOOT");
            if(reg3_nmt==0xFFU)reg3_nmt=state;
            if(reg3_nmt!=state)return reject(f,"REG3_NMT_CHANGED");
        }else if(init_only){
            if(cold_cache_only&&state!=0x7FU)return reject(f,"C_NMT_NOT_PREOP");
            if(state==0x7FU&&init_preop_requested){
                init_preop_seen=true;++init_preop_hb;
                if(init_fast_hb&&init_previous_hb){
                    int64_t gap=now()-init_previous_hb;
                    if(!init_gap_min||gap<init_gap_min)init_gap_min=gap;
                    if(gap>init_gap_max)init_gap_max=gap;
                }
                if(init_fast_hb)init_previous_hb=now();
            }else if(state!=5U||init_preop_seen)return reject(f,"I_HEARTBEAT_STATE");
        }else if(!hardware_hb){
            if(state!=4U)return reject(f,"UNEXPECTED_FRAME");
        }else{
            if(state!=4U&&state!=5U)return reject(f,"B_HEARTBEAT_STATE");
            if(hardware_phase==0U&&state!=4U)return reject(f,"B_ENTRY_STATE");
            if(hardware_phase==1U&&hardware_recovered&&state==4U)return reject(f,"B_ACTIVE_ALARM");
            if(hardware_phase==2U&&hardware_alarm_return&&state==5U)return reject(f,"B_UNEXPECTED_RECOVERY");
            if(state==5U){
                ++hardware_state05;
                if(!hardware_recovered){hardware_recovered=true;hardware_first05=now();}
            }else{
                ++hardware_state04;
                if(hardware_phase==2U&&!hardware_alarm_return){
                    hardware_alarm_return=true;hardware_final04=now();
                }
            }
        }
        ++hb;last_hb=now();return true;
    }
    if(reg3_dynamic){
        /* Mapping/physical PDO semantics are separate inventory cases.
         * Only traffic belonging to the selected node is tolerated. */
        if((f->id==0x180U+NODE||f->id==0x280U+NODE||
            f->id==0x380U+NODE||f->id==0x480U+NODE)&&f->dlc>0U&&f->dlc<=8U)return true;
        return reject(f,"REG3_UNEXPECTED_FRAME");
    }
    if(init_only&&(init_preop_seen||cold_cache_only)&&(f->id==0x180U+NODE||f->id==0x280U+NODE||
        f->id==0x380U+NODE||f->id==0x480U+NODE))return reject(f,"I_PDO_IN_PREOP");
    if(f->id==0x180U+NODE&&f->dlc==6U){
        ++pdo1;
        uint16_t sw=(uint16_t)f->data[4]|((uint16_t)f->data[5]<<8);
        if(sw!=(init_only?0x0414U:0x0434U))return reject(f,"PDO_STATUS_CHANGED");
        return true;
    }
    if(f->id==0x380U+NODE&&f->dlc==8U){++pdo3;return true;}
    return reject(f,"UNEXPECTED_FRAME");
}
static bool drain(void){
    int64_t end=now()+2000;
    for(;;){
        CanFrame f={0};CanBackendResult q=receive_frame(&f);
        if(q==CAN_BACKEND_WOULD_BLOCK)return true;
        if(q!=CAN_BACKEND_OK||now()>=end)return fail("RX_BACKEND_OR_BACKLOG");
        if(!observe(&f))return false;
    }
}
static bool wait_idle(unsigned ms){
    int64_t end=now()+(int64_t)ms*1000;
    do{
        if(!drain())return false;
        vTaskDelay(1);
    }while(now()<end);
    return drain();
}
static bool fresh(void){
    return (last_hb&&now()-last_hb<=(reg3_dynamic?reg3_hb_limit_us:(init_only&&!init_fast_hb?1350000LL:350000LL)))||fail("HEARTBEAT_NOT_FRESH");
}
/* Both T and N use the same guarded upload path. */
static bool read_od(uint16_t idx,uint8_t sub,uint8_t width,uint32_t *value,
                    int64_t deadline,int64_t *start,int64_t *done,int64_t *received){
    CanFrame f={0};CanopenSdoResponse reply={0};
    failed_index=idx;
    if(!drain()||!fresh())return false;
    if(!canopen_sdo_build_read(NODE,idx,sub,&f)||
       f.id!=canopen_sdo_rx_id(NODE)||f.dlc!=8U||f.data[0]!=0x40U)
        return fail("TX_ALLOWLIST");
    *start=now();
    if(*start>=deadline)return fail("RELEASE_DEADLINE");
    if(reg4_timed_readonly){
        bool ok=d2d_arbitration_recovered()?d2d_send(&f,deadline,done):d2d_send_read_retry(&f,deadline,done);
        if(!ok)return fail("REG4_TIMED_TX");
    }else if(hardware_hb){
        if(!d2d_send(&f,deadline,done))return fail("B_TIMED_TX");
    }else{
        if(can_backend_send(&bus,&f)!=CAN_BACKEND_OK)return fail("TX_BACKEND");
        *done=now();
    }
    if(*done>=deadline)return fail("TX_DEADLINE");
    while(now()<deadline){
        CanBackendResult q=receive_frame(&f);
        if(q==CAN_BACKEND_WOULD_BLOCK){
            if(hardware_hb||reg4_timed_readonly)(void)d2d_wait(deadline);
            continue;
        }
        if(q!=CAN_BACKEND_OK)return fail("RX_BACKEND");
        int64_t t=now();
        if(f.id!=canopen_sdo_tx_id(NODE)){
            if(!observe(&f))return false;
            continue;
        }
        if(!canopen_sdo_parse_response(NODE,&f,&reply)||reply.index!=idx||
           reply.subindex!=sub||reply.type!=CANOPEN_SDO_RESPONSE_READ||
           reply.data_size!=width)return reject(&f,"SDO_REPLY_INVALID");
        *received=t;*value=reply.value;
        return (t<deadline)||fail("RX_DEADLINE");
    }
    return fail("RX_DEADLINE");
}
static bool read_slow(uint16_t idx,uint8_t sub,uint8_t width,uint32_t *v){
    int64_t a=0,b=0,c=0;
    return read_od(idx,sub,width,v,now()+50000,&a,&b,&c);
}
static bool eq(uint16_t idx,uint8_t sub,uint8_t width,uint32_t expected){
    uint32_t v=0;
    if(!read_slow(idx,sub,width,&v))return false;
    if(v!=expected){bad_value=v;return fail("REGISTER_CHANGED");}
    return true;
}
static bool baseline(void){
    return eq(0x2615,0,2,NODE)&&eq(0x6040,0,2,0U)&&eq(0x6041,0,2,0x0434U)&&
           eq(0x260E,0,2,0x20U)&&eq(0x1017,0,2,100U)&&
           eq(0x1016,1,4,0x007F07D0U)&&eq(0x6081,0,4,0U)&&eq(0x60FF,0,4,0U)&&
           eq(0x6060,0,1,7U)&&eq(0x1403,2,1,1U)&&eq(0x261C,0,2,0U)&&
           read_slow(0x607A,0,4,&cache)&&read_slow(0x6064,0,4,&actual);
}

/* One SDO download while the independently inhibited drive is already in
 * the known alarm state. The caller must keep physical inhibition effective
 * throughout; never use these register checks as a physical stop. */
static int64_t raw_diff(uint32_t a,uint32_t b){
    int32_t x,y;memcpy(&x,&a,4);memcpy(&y,&b,4);
    int64_t d=(int64_t)x-y;return d<0?-d:d;
}
static bool neutral_sample(const char *stage){
    if(neutral_n>=sizeof neutral_trace/sizeof neutral_trace[0])return fail("N_TRACE_FULL");
    unsigned i=neutral_n;
    neutral_trace[i].stage=stage;
    if(!read_slow(0x6040,0,2,&neutral_trace[i].cw)||
       !read_slow(0x6041,0,2,&neutral_trace[i].sw)||
       !read_slow(0x260E,0,2,&neutral_trace[i].alarm)||
       !read_slow(0x607A,0,4,&neutral_trace[i].target)||
       !read_slow(0x606C,0,2,&neutral_trace[i].vel)||
       !read_slow(0x6064,0,4,&neutral_trace[i].pos))return false;
    neutral_trace[i].t=now();++neutral_n;
    if(neutral_trace[i].cw!=0U||neutral_trace[i].sw!=0x0434U||
       neutral_trace[i].alarm!=0x20U)
        return fail("N_REGISTER_STATE_CHANGED");
    bool velocity_excursion=neutral_trace[i].vel!=0U&&neutral_trace[i].vel!=1U&&neutral_trace[i].vel!=0xFFFFU;
    /* Original N write-test velocity guard remains unchanged. V is a
     * separate read-only observation, never a motion-readiness decision. */
    if(!verify_only&&velocity_excursion)return fail("N_VELOCITY_GUARD");
    if(verify_only){
        int32_t v=(int32_t)neutral_trace[i].vel;
        if(v>=32768)v-=65536;
        if(i==0U||v<verify_vel_min)verify_vel_min=v;
        if(i==0U||v>verify_vel_max)verify_vel_max=v;
        if(velocity_excursion)++verify_velocity_excursions;
    }
    uint32_t expect=(neutral_attempted||verify_only)?neutral_value:neutral_old;
    if(neutral_trace[i].target!=expect)return fail("N_CACHE_MISMATCH");
    if((neutral_attempted||verify_only)&&raw_diff(neutral_trace[i].pos,neutral_value)>8)
        return fail("N_POSITION_DIAGNOSTIC_LIMIT");
    return fresh();
}
static bool neutral_write_once(void){
    if(!neutral_only||verify_only||TEST_JOINT!=2U||NODE!=2U||neutral_attempted||
       neutral_n!=5U||!drain()||!fresh())return fail("N_WRITE_PRECHECK");
    /* Last sample included current cw/sw/alarm, old cache, velocity and
     * actual position. No operator-selected demand; no rounding or scaling. */
    if(now()-neutral_trace[4].t>20000)return fail("N_SAMPLE_STALE");
    neutral_value=neutral_trace[4].pos;
    if(!canopen_sdo_build_write_u32(NODE,0x607A,0,neutral_value,&neutral_tx)||
       neutral_tx.id!=canopen_sdo_rx_id(NODE)||neutral_tx.dlc!=8U||
       neutral_tx.data[0]!=0x23U||neutral_tx.data[1]!=0x7AU||
       neutral_tx.data[2]!=0x60U||neutral_tx.data[3]!=0U||
       neutral_tx.data[4]!=(uint8_t)neutral_value||
       neutral_tx.data[5]!=(uint8_t)(neutral_value>>8)||
       neutral_tx.data[6]!=(uint8_t)(neutral_value>>16)||
       neutral_tx.data[7]!=(uint8_t)(neutral_value>>24))
        return fail("N_WRITE_ALLOWLIST");
    neutral_attempted=true;neutral_tx_us=now();
    failed_index=0x607AU;
    if(can_backend_send(&bus,&neutral_tx)!=CAN_BACKEND_OK)return fail("N_TX_FAILED");
    int64_t deadline=now()+50000;
    while(now()<deadline){
        CanFrame f={0};
        CanBackendResult q=receive_frame(&f);
        if(q==CAN_BACKEND_WOULD_BLOCK)continue;
        if(q!=CAN_BACKEND_OK)return fail("N_RX_BACKEND");
        if(f.id!=canopen_sdo_tx_id(NODE)){
            if(!observe(&f))return false;
            continue;
        }
        CanopenSdoResponse p={0};neutral_rx=f;neutral_ack_us=now();
        if(!canopen_sdo_parse_response(NODE,&f,&p)||p.index!=0x607AU||
           p.subindex!=0U||p.type!=CANOPEN_SDO_RESPONSE_WRITE_OK)
            return reject(&f,"N_WRITE_NOT_ACKED");
        neutral_ack=true;return true;
    }
    return fail("N_WRITE_TIMEOUT");
}
static bool neutral_initialize(void){
    if(!wait_idle(1200)||hb<3U||!fresh()||!baseline())return fail("N_ENTRY");
    neutral_old=cache;
    /* This specific J2 experiment starts from the retained cache observed
     * in D07/D08-T, not from an arbitrary or repowered configuration. */
    if(neutral_old!=0x087A1E34U)return fail("N_OLD_CACHE_CHANGED");
    for(unsigned i=0;i<5U;i++){
        if(!neutral_sample("BEFORE"))return false;
        for(unsigned j=0;j<i;j++)
            if(raw_diff(neutral_trace[i].pos,neutral_trace[j].pos)>2)
                return fail("N_BASELINE_NOT_STATIONARY");
        if(i<4U&&!wait_idle(100))return false;
    }
    if(!neutral_write_once())return false;
    for(unsigned i=0;i<8U;i++){
        if(!neutral_sample("AFTER")||!wait_idle(250))return false;
    }
    if(!baseline()||cache!=neutral_value||raw_diff(actual,neutral_value)>8)
        return fail("N_FINAL_BASELINE");
    return true;
}
/* D08-V: finish evidence collection after the acknowledged N write.
 * No download path is called. Retain the original eight-count limit.
 * Nonzero velocity excursions remain explicitly unresolved evidence. */
static bool neutral_verify(void){
    if(!verify_only||neutral_only||!wait_idle(1200)||hb<3U||!fresh()||!baseline())
        return fail("V_ENTRY");
    neutral_value=0x087A1E26U;
    if(cache!=neutral_value)return fail("V_CACHE_NOT_RETAINED");
    if(raw_diff(actual,neutral_value)>8)return fail("V_ENTRY_POSITION_LIMIT");
    for(unsigned i=0;i<13U;i++){
        if(!neutral_sample("VERIFY_READ_ONLY")||!wait_idle(250))return false;
    }
    if(!baseline()||cache!=neutral_value||raw_diff(actual,neutral_value)>8)
        return fail("V_FINAL_BASELINE");
    return true;
}
static void neutral_report(bool ok){
    if(neutral_attempted){
        printf("D08_N_TX,%" PRId64 ",%03X,%u,",neutral_tx_us,(unsigned)neutral_tx.id,(unsigned)neutral_tx.dlc);
        for(unsigned i=0;i<8U;i++)printf("%02X",(unsigned)neutral_tx.data[i]);
        putchar('\n');
    }
    if(neutral_ack_us){
        printf("D08_N_REPLY,%" PRId64 ",%03X,%u,",neutral_ack_us,(unsigned)neutral_rx.id,(unsigned)neutral_rx.dlc);
        for(unsigned i=0;i<neutral_rx.dlc&&i<8U;i++)printf("%02X",(unsigned)neutral_rx.data[i]);
        putchar('\n');
    }
    for(unsigned i=0;i<neutral_n;i++)printf("D08_N_SAMPLE,%u,%s,%" PRId64 ",cw=%04" PRIX32 ",sw=%04" PRIX32 ",alarm=%04" PRIX32 ",target=%08" PRIX32 ",pos=%08" PRIX32 ",vel=%04" PRIX32 "\n",
        i+1U,neutral_trace[i].stage,neutral_trace[i].t,neutral_trace[i].cw,neutral_trace[i].sw,
        neutral_trace[i].alarm,neutral_trace[i].target,neutral_trace[i].pos,neutral_trace[i].vel);
    if(verify_only){
        int64_t span=0,max_delta=0;
        for(unsigned i=0;i<neutral_n;i++){
            int64_t d=raw_diff(neutral_trace[i].pos,neutral_value);
            if(d>max_delta)max_delta=d;
            for(unsigned j=0;j<i;j++){
                d=raw_diff(neutral_trace[i].pos,neutral_trace[j].pos);
                if(d>span)span=d;
            }
        }
        printf("D08_V_END,%s,samples=%u,cache=%08" PRIX32 ",actual=%08" PRIX32 ",span_counts=%" PRId64 ",max_delta=%" PRId64 ",velocity_min=%" PRId32 ",velocity_max=%" PRId32 ",velocity_excursions=%u,writes=0,reason=%s\n",
            ok?"COMPLETE_READ_ONLY":"STOPPED",neutral_n,cache,actual,span,max_delta,
            verify_vel_min,verify_vel_max,verify_velocity_excursions,reason);
        printf("Velocity excursions are observations, not a relaxed motion-readiness gate. No physical safety or streaming authorization inferred.\n");
        return;
    }
    printf("D08_N_END,%s,attempted=%u,ack=%u,samples=%u,old_cache=%08" PRIX32 ",initialized_cache=%08" PRIX32 ",last_cache=%08" PRIX32 ",last_actual=%08" PRIX32 ",reason=%s\n",
        ok?"COMPLETE_REGISTER_ONLY":"STOPPED",(unsigned)neutral_attempted,(unsigned)neutral_ack,
        neutral_n,neutral_old,neutral_value,cache,actual,reason);
    printf("No automatic recovery or streaming. Keep independent torque inhibition; cache may be retained even on failure. No physical safe-state inference.\n");
}


/* Hardware heartbeat diagnostic. No drive downloads, NMT, RPDO or SYNC.
 * Uses actual d2d_timed transport, not the prospective virtual HB gate.
 * A recovered drive may change state: independent physical inhibition is
 * required continuously. No automatic recovery/retry or motion authorization. */
static bool hardware_bus_clean(void){
    D2dBusInfo b={0};
    return (d2d_transport_ok()&&d2d_info(&b)&&!b.tec&&!b.rec&&!b.drops&&
            b.errors==hardware_before.errors&&b.state==hardware_before.state)||fail("B_BUS_ERROR");
}
static bool hardware_wait_until(int64_t end){
    while(now()<end){
        if(!drain()||!fresh()||!hardware_bus_clean())return false;
        if(now()<end)(void)d2d_wait(end);
    }
    return drain()&&fresh()&&hardware_bus_clean();
}
static bool hardware_send_hb(int64_t release,int64_t deadline){
    CanFrame f={0};int64_t done=0;
    if(!hardware_hb||hardware_phase!=1U||hardware_hb_attempts>=10U||
       !fresh()||!hardware_bus_clean()||
       !canopen_heartbeat_build(127U,CANOPEN_HEARTBEAT_OPERATIONAL,&f)||
       f.id!=0x77FU||f.dlc!=1U||f.data[0]!=5U)
        return fail("B_HB_ALLOWLIST");
    int64_t delay=now()-release;
    if(delay>hardware_hb_release_max)hardware_hb_release_max=delay;
    ++hardware_hb_attempts;
    if(!d2d_send(&f,deadline,&done))return fail("B_HB_TX_DEADLINE");
    hardware_hb_times[hardware_hb_done]=done;
    bool interval_ok=true;
    if(hardware_hb_done){
        int64_t gap=done-hardware_last_tx;
        if(hardware_hb_done==1U||gap<hardware_gap_min)hardware_gap_min=gap;
        if(gap>hardware_gap_max)hardware_gap_max=gap;
        interval_ok=gap<=102000LL&&gap>=98000LL;
    }
    hardware_last_tx=done;++hardware_hb_done;
    if(!interval_ok)return fail("B_HB_INTERVAL");
    return hardware_bus_clean();
}
static bool hardware_register_value(uint16_t idx,uint32_t v){
    switch(idx){
        case 0x6040:return v==0U;
        case 0x6041:return v==0x0434U;
        case 0x260E:return hardware_recovered?v==0U:(v==0U||v==0x20U);
        case 0x607A:return v==0x087A1E26U;
        case 0x6064:return raw_diff(v,0x087A1E26U)<=8;
        case 0x6081:case 0x60FF:return v==0U;
        default:return false;
    }
}
static bool hardware_benchmark(void){
    if(!d2d_info(&hardware_before)||hardware_before.tec||hardware_before.rec||
       hardware_before.errors||hardware_before.drops||!d2d_transport_ok())
        return fail("B_BUS_ENTRY");
    if(!wait_idle(1200)||hb<3U||!fresh()||!baseline()||
       cache!=0x087A1E26U||raw_diff(actual,cache)>8||!hardware_bus_clean())
        return fail("B_ENTRY");
    /* 500 actual 2ms cycle releases; heartbeat at releases 0,50,...450.
     * One upload per cycle (round robin) with the same absolute deadline.
     * No print during active period; no automatic state/target writes. */
    static const uint16_t indices[]={0x6040,0x6041,0x260E,0x607A,0x6064,0x6081,0x60FF};
    static const uint8_t widths[]={2,2,2,4,4,4,4};
    int64_t release=now()+PERIOD_US;
    hardware_phase=1U;
    for(unsigned i=0;i<500U;i++,release+=PERIOD_US){
        if(!hardware_wait_until(release))return false;
        int64_t end=release+PERIOD_US,delay=now()-release;
        if(delay>hardware_release_max)hardware_release_max=delay;
        if(now()>=end)return fail("B_RELEASE_DEADLINE");
        if(i%50U==0U&&!hardware_send_hb(release,end))return false;
        if(!drain()||!fresh()||!hardware_bus_clean())return false;
        unsigned j=i%7U;
        uint32_t v=0;int64_t a=0,b=0,c=0;
        if(!read_od(indices[j],0,widths[j],&v,end,&a,&b,&c))return false;
        if(!hardware_register_value(indices[j],v)){bad_value=v;return fail("B_ACTIVE_REGISTER");}
        if(!hardware_bus_clean()||now()>=end)return fail("B_CYCLE_DEADLINE");
        int64_t elapsed=now()-release;
        if(elapsed>hardware_cycle_max)hardware_cycle_max=elapsed;
        ++hardware_cycles;
        if(i>=150U&&!hardware_recovered)return fail("B_RECOVERY_TIMEOUT");
    }
    if(!hardware_recovered||hardware_hb_done!=10U)return fail("B_INCOMPLETE");
    /* Stop heartbeat permanently for this invocation. Observe watchdog
     * return, do not issue any command to force a state transition. */
    hardware_phase=2U;
    int64_t end=hardware_last_tx+4000000LL;
    while(now()<end&&!hardware_alarm_return){
        if(!drain()||!fresh()||!hardware_bus_clean())return false;
        int64_t next=now()+20000LL;if(next>end)next=end;
        (void)d2d_wait(next);
    }
    if(!hardware_alarm_return)return fail("B_ALARM_RETURN_TIMEOUT");
    if(!wait_idle(150)||!baseline()||cache!=0x087A1E26U||
       raw_diff(actual,cache)>8||!hardware_bus_clean())
        return fail("B_FINAL_BASELINE");
    return true;
}
static void hardware_report(bool ok){
    for(unsigned i=0;i<hardware_hb_done;i++)
        printf("D08_B_HB,%u,%" PRId64 "\n",i+1U,hardware_hb_times[i]);
    printf("D08_B_TIMING,release_max_us=%" PRId64 ",cycle_max_us=%" PRId64
        ",hb_release_max_us=%" PRId64 ",hb_gap_min_us=%" PRId64 ",hb_gap_max_us=%" PRId64 "\n",
        hardware_release_max,hardware_cycle_max,hardware_hb_release_max,hardware_gap_min,hardware_gap_max);
    printf("D08_B_STATE,hb04=%u,hb05=%u,recovered_us=%" PRId64 ",alarm_return_us=%" PRId64
        ",last_hb_tx_us=%" PRId64 ",cache=%08" PRIX32 ",actual=%08" PRIX32 "\n",
        hardware_state04,hardware_state05,hardware_first05,hardware_final04,hardware_last_tx,cache,actual);
    printf("D08_B_BUS,info=%u,tec=%u,rec=%u,errors=%u,drops=%u,rx_high_water=%u,state=%d,quiet=%u\n",
        (unsigned)hardware_final_info,(unsigned)hardware_after.tec,(unsigned)hardware_after.rec,
        (unsigned)hardware_after.errors,(unsigned)hardware_after.drops,(unsigned)hardware_after.high_water,
        hardware_after.state,(unsigned)hardware_quiet);
    printf("D08_B_DETAIL,last_index=%04X,bad_value=%08" PRIX32 ",bad_id=%03X,bad_dlc=%u\n",
        (unsigned)failed_index,bad_value,(unsigned)bad_id,(unsigned)bad_dlc);
    printf("D08_B_END,%s,cycles=%u,hb_attempts=%u,hb_completed=%u,recovered=%u,alarm_return=%u,downloads=0,rpdo=0,sync=0,reason=%s\n",
        ok?"COMPLETE_REGISTER_ONLY":"STOPPED",hardware_cycles,hardware_hb_attempts,
        hardware_hb_done,(unsigned)hardware_recovered,(unsigned)hardware_alarm_return,reason);
    printf("No automatic recovery/streaming; keep independent physical inhibition. Timed SDO + heartbeat only, no physical motion or PDO qualification.\n");
}

/* P: read-only acquisition of limits; not a motion-readiness decision.
 * No HB recovery, downloads, NMT, RPDO, SYNC or automatic advance. */
static void preflight(void){
    static const struct {uint16_t idx;uint8_t width;const char *name;} fields[]={
        {0x261D,2,"current_ceiling_encoded"},
        {0x6078,2,"actual_current"},
        {0x6079,2,"supply_voltage"},
        {0x606C,2,"actual_speed"},
        {0x2618,2,"stationary_output_setting"},
        {0x607A,4,"position_cache"},
        {0x6064,4,"actual_position"}
    };
    bool ok=can_backend_valid(&bus);
    if(!ok)fail("P_BACKEND_INVALID");
    /* Receive only until the existing exact alarm-state entry is observed.
     * Allow slower startup, but never accept missing/stale heartbeat. */
    if(ok){
        int64_t end=now()+3500000LL;
        while(hb<3U&&now()<end){
            if(!drain()){ok=false;break;}
            if(hb<3U)vTaskDelay(1);
        }
        if(ok)ok=drain();
        if(ok&&hb<3U)ok=fail("P_INSUFFICIENT_HEARTBEAT");
        if(ok)ok=fresh();
    }
    printf("D08_P_ENTRY,hb=%u,tpdo1=%u,tpdo3=%u,last_hb_us=%" PRId64 ",bad_id=%03X,bad_dlc=%u,data=",
        hb,pdo1,pdo3,last_hb,(unsigned)bad_id,(unsigned)bad_dlc);
    for(unsigned i=0;i<bad_dlc&&i<8U;i++)printf("%02X",(unsigned)bad_data[i]);
    putchar('\n');
    if(ok)ok=eq(0x2615,0,2,NODE)&&eq(0x6040,0,2,0U)&&
        eq(0x6041,0,2,0x0434U)&&eq(0x260E,0,2,0x20U)&&
        eq(0x6060,0,1,7U);
    unsigned count=0;
    for(unsigned i=0;ok&&i<sizeof fields/sizeof fields[0];i++){
        uint32_t v=0;
        if(!read_slow(fields[i].idx,0,fields[i].width,&v)){ok=false;break;}
        printf("D08_P_OD,%04X,%s,raw=%08" PRIX32 ",decimal=%" PRIu32 "\n",
            (unsigned)fields[i].idx,fields[i].name,v,v);
        ++count;
        if(fields[i].idx==0x6078)printf("D08_P_CURRENT_A,%.4f\n",(double)v/2000.0);
        if(fields[i].idx==0x6079)printf("D08_P_VOLTAGE_V,%.3f\n",(double)v/327.0);
        if(fields[i].idx==0x606C){
            int32_t speed=(int32_t)v;if(speed>=32768)speed-=65536;
            printf("D08_P_MOTOR_RPM,%.1f\n",(double)speed/10.0);
        }
    }
    can_twai_print_status();
    printf("D08_P_END,%s,fields=%u,writes=0,hb_tx=0,rpdo=0,sync=0,last_index=%04X,reason=%s\n",
        ok?"COMPLETE_READ_ONLY":"STOPPED",count,(unsigned)failed_index,reason);
    printf("Configured current value is raw encoded data; review vendor semantics before choosing limits. No motion authorization.\n");
}
/* Cold-start configuration experiment. Only the three previously
 * characterized volatile writes are allowed. No 6040/607A/6081 writes,
 * no controller heartbeat, NMT Start, RPDO, SYNC, save, or retry. */
static bool init_cold_state_cache(uint32_t mode,uint32_t target){
    return eq(0x2615,0,2,NODE)&&eq(0x6040,0,2,2U)&&
        eq(0x6041,0,2,0x0414U)&&eq(0x260E,0,2,0U)&&eq(0x6060,0,1,mode)&&
        eq(0x1016,0,1,1U)&&eq(0x1016,1,4,0x007F07D0U)&&
        eq(0x60FF,0,4,0U)&&eq(0x607A,0,4,target);
}
static bool init_cold_state(uint32_t mode){return init_cold_state_cache(mode,0U);}
static bool init_profile(uint32_t producer,uint32_t type){
    return eq(0x1017,0,2,producer)&&eq(0x1005,0,4,0x80U)&&
        eq(0x1403,1,4,0x500U+NODE)&&eq(0x1403,2,1,type)&&
        eq(0x1603,0,1,1U)&&eq(0x1603,1,4,0x607A0020U)&&
        eq(0x1803,1,4,0x480U+NODE)&&eq(0x1803,2,1,255U)&&
        eq(0x1A03,0,1,2U)&&eq(0x1A03,1,4,0x60640020U)&&
        eq(0x1A03,2,4,0x60410010U)&&eq(0x261C,0,2,0U);
}
static bool init_limits(void){
    uint32_t voltage=0,current=0,speed=0,profile_speed=0;
    if(!read_slow(0x6079,0,2,&voltage)||!read_slow(0x261D,0,2,&current)||
       !read_slow(0x606C,0,2,&speed)||!read_slow(0x6081,0,4,&profile_speed)||
       !read_slow(0x6064,0,4,&actual))return false;
    printf("D08_I_LIMITS,voltage=%.3f,current_encoded=%" PRIu32 ",speed_raw=%04" PRIX32
        ",profile_speed=%" PRIu32 ",actual=%08" PRIX32 "\n",
        (double)voltage/327.0,current,speed,profile_speed,actual);
    /* Model rating check only; not a motion limit. Exact previously observed
     * current setting and cold profile are required, not rewritten. */
    if(voltage*10U<324U*327U||voltage*10U>396U*327U)
        return fail("I_VOLTAGE");
    if(current!=7003U||profile_speed!=1500U)return fail("I_LIMIT_CONFIG_CHANGED");
    if(speed!=0U&&speed!=1U&&speed!=0xFFFFU)return fail("I_VELOCITY_GUARD");
    return true;
}
static bool init_wait_preop(unsigned required,int64_t timeout){
    unsigned start=init_preop_hb;
    int64_t end=now()+timeout;
    while(now()<end&&init_preop_hb-start<required){
        if(!drain())return false;
        vTaskDelay(1);
    }
    return (drain()&&init_preop_seen&&init_preop_hb-start>=required&&fresh())||
        fail("I_PREOP_TIMEOUT");
}
static bool init_config_write(uint16_t idx,uint8_t sub,uint32_t value){
    CanFrame tx={0},rx={0};CanopenSdoResponse reply={0};
    if(!init_only||!init_preop_seen||init_writes>=3U||!drain()||!fresh())
        return fail("I_WRITE_PRECHECK");
    bool allowed=false;uint8_t width=0;
    if(init_writes==0U&&idx==0x6060U&&sub==0U&&value==7U){
        width=1;allowed=canopen_sdo_build_write_u8(NODE,idx,sub,(uint8_t)value,&tx);
    }else if(init_writes==1U&&idx==0x1017U&&sub==0U&&value==100U){
        width=2;allowed=canopen_sdo_build_write_u16(NODE,idx,sub,(uint16_t)value,&tx);
    }else if(init_writes==2U&&idx==0x1403U&&sub==2U&&value==1U){
        width=1;allowed=canopen_sdo_build_write_u8(NODE,idx,sub,(uint8_t)value,&tx);
    }
    if(!allowed||tx.id!=canopen_sdo_rx_id(NODE)||tx.dlc!=8U||
       tx.data[0]!=(width==1U?0x2FU:0x2BU)||tx.data[1]!=(uint8_t)idx||
       tx.data[2]!=(uint8_t)(idx>>8)||tx.data[3]!=sub||
       tx.data[4]!=(uint8_t)value||tx.data[5]!=(uint8_t)(value>>8)||
       tx.data[6]!=0U||tx.data[7]!=0U)return fail("I_WRITE_ALLOWLIST");
    ++init_writes;failed_index=idx;
    if(can_backend_send(&bus,&tx)!=CAN_BACKEND_OK)return fail("I_WRITE_TX");
    int64_t deadline=now()+50000;
    while(now()<deadline){
        CanBackendResult q=receive_frame(&rx);
        if(q==CAN_BACKEND_WOULD_BLOCK)continue;
        if(q!=CAN_BACKEND_OK)return fail("I_WRITE_RX");
        if(rx.id!=canopen_sdo_tx_id(NODE)){
            if(!observe(&rx))return false;
            continue;
        }
        if(!canopen_sdo_parse_response(NODE,&rx,&reply)||reply.index!=idx||
           reply.subindex!=sub||reply.type!=CANOPEN_SDO_RESPONSE_WRITE_OK)
            return reject(&rx,"I_WRITE_ACK");
        ++init_acks;
        if(!eq(idx,sub,width,value))return false;
        ++init_verified;
        printf("D08_I_CONFIG,%04X,%u,%" PRIu32 ",ACK_READBACK_PASS\n",(unsigned)idx,(unsigned)sub,value);
        return true;
    }
    return fail("I_WRITE_TIMEOUT");
}
static bool init_configuration(void){
    if(!init_only||!can_backend_valid(&bus))return fail("I_BACKEND");
    if(!wait_idle(3500)||hb<3U||!fresh()||!init_cold_state(1U)||
       !init_profile(1000U,255U)||!init_limits())return fail("I_COLD_ENTRY");
    printf("D08_I_COLD,VERIFIED,cw=0002,sw=0414,mode=1,cache=00000000\n");
    CanFrame tx={0};
    if(!drain()||!fresh()||!canopen_nmt_build(CANOPEN_NMT_PRE_OPERATIONAL,NODE,&tx)||
       tx.id!=0U||tx.dlc!=2U||tx.data[0]!=0x80U||tx.data[1]!=NODE)
        return fail("I_PREOP_ALLOWLIST");
    init_preop_requested=true;
    if(can_backend_send(&bus,&tx)!=CAN_BACKEND_OK)return fail("I_PREOP_TX");
    if(!init_wait_preop(3U,3500000LL)||!init_cold_state(1U)||
       !init_profile(1000U,255U)||!init_limits())return false;
    if(!init_config_write(0x6060,0,7U)||!init_cold_state(7U)||
       !init_config_write(0x1017,0,100U))return false;
    /* Observe new cadence first, without assuming the previous 1s producer
     * switches at the write ACK. No further writes if it fails. */
    if(!init_wait_preop(3U,1500000LL))return false;
    init_fast_hb=true;init_previous_hb=0;
    if(!init_wait_preop(6U,1000000LL)||init_gap_min<80000LL||init_gap_max>120000LL)
        return fail("I_HEARTBEAT_CADENCE");
    if(!init_cold_state(7U)||!init_config_write(0x1403,2,1U)||
       !init_profile(100U,1U)||!init_cold_state(7U)||!init_limits())return false;
    return true;
}
/* C is a distinct guarded powered-bench experiment, not the older
 * independently torque-inhibited alarm-state N test. No motion intended.
 * A physical cutoff must be available to the local operator; PRE-OP is not STO.
 * Only one neutral SDO cache write, no enable, heartbeat, NMT, RPDO or SYNC.
 * All prior streaming locks remain unchanged. */
static bool cold_cache_sample(uint32_t target,uint32_t *pos,const char *stage){
    uint32_t velocity=0,current=0;
    if(!init_cold_state_cache(7U,target)||
       !read_slow(0x6078,0,2,&current)||!read_slow(0x606C,0,2,&velocity)||
       !read_slow(0x6064,0,4,pos))return false;
    ++cold_cache_samples;
    printf("D08_C_SAMPLE,%u,%s,target=%08" PRIX32 ",pos=%08" PRIX32
        ",vel=%04" PRIX32 ",current_raw=%" PRIu32 "\n",
        cold_cache_samples,stage,target,*pos,velocity,current);
    if(velocity!=0U&&velocity!=1U&&velocity!=0xFFFFU)
        return fail("C_VELOCITY_GUARD");
    return fresh();
}
static bool cold_cache_write(uint32_t value,int64_t sampled){
    CanFrame tx={0},rx={0};CanopenSdoResponse reply={0};
    if(!cold_cache_only||!init_preop_seen||cold_cache_attempted||
       cold_cache_samples!=5U||!drain()||!fresh()||now()-sampled>20000LL)
        return fail("C_WRITE_PRECHECK");
    if(!canopen_sdo_build_write_u32(NODE,0x607A,0,value,&tx)||
       tx.id!=canopen_sdo_rx_id(NODE)||tx.dlc!=8U||
       tx.data[0]!=0x23U||tx.data[1]!=0x7AU||tx.data[2]!=0x60U||
       tx.data[3]!=0U||tx.data[4]!=(uint8_t)value||tx.data[5]!=(uint8_t)(value>>8)||
       tx.data[6]!=(uint8_t)(value>>16)||tx.data[7]!=(uint8_t)(value>>24))
        return fail("C_WRITE_ALLOWLIST");
    cold_cache_attempted=true;failed_index=0x607AU;
    printf("D08_C_TX,%03X,%08" PRIX32 "\n",(unsigned)tx.id,value);
    if(can_backend_send(&bus,&tx)!=CAN_BACKEND_OK)return fail("C_WRITE_TX");
    int64_t end=now()+50000LL;
    while(now()<end){
        CanBackendResult q=receive_frame(&rx);
        if(q==CAN_BACKEND_WOULD_BLOCK)continue;
        if(q!=CAN_BACKEND_OK)return fail("C_WRITE_RX");
        if(rx.id!=canopen_sdo_tx_id(NODE)){
            if(!observe(&rx))return false;
            continue;
        }
        if(!canopen_sdo_parse_response(NODE,&rx,&reply)||reply.index!=0x607AU||
           reply.subindex!=0U||reply.type!=CANOPEN_SDO_RESPONSE_WRITE_OK)
            return reject(&rx,"C_WRITE_ACK");
        cold_cache_ack=true;
        return eq(0x607A,0,4,value);
    }
    return fail("C_WRITE_TIMEOUT");
}
static bool cold_cache_initialize(void){
    uint32_t positions[5]={0},pos=0;
    if(!can_backend_valid(&bus))return fail("C_BACKEND");
    if(!init_wait_preop(5U,1500000LL)||init_gap_min<80000LL||init_gap_max>120000LL||
       !init_profile(100U,1U)||!init_cold_state(7U)||!init_limits())
        return fail("C_ENTRY");
    for(unsigned i=0;i<5U;i++){
        if(!cold_cache_sample(0U,&positions[i],"BEFORE"))return false;
        for(unsigned j=0;j<i;j++)
            if(raw_diff(positions[i],positions[j])>2)
                return fail("C_STATIONARY_GUARD");
        if(i<4U&&!wait_idle(100))return false;
    }
    /* Take an additional fresh sample immediately before constructing demand.
     * Never use the last session's encoder count or a user-entered position. */
    if(!read_slow(0x6064,0,4,&pos))return false;
    int64_t sampled=now();
    if(raw_diff(pos,positions[4])>2)return fail("C_POSITION_CHANGED");
    neutral_value=pos;
    if(!cold_cache_write(pos,sampled))return false;
    for(unsigned i=0;i<8U;i++){
        if(!cold_cache_sample(neutral_value,&pos,"AFTER"))return false;
        if(raw_diff(pos,neutral_value)>8)return fail("C_POSITION_DIAGNOSTIC");
        if(!wait_idle(250))return false;
    }
    if(!init_profile(100U,1U)||!init_cold_state_cache(7U,neutral_value)||
       !init_limits()||!read_slow(0x607A,0,4,&cache)||
       !read_slow(0x6064,0,4,&actual))return false;
    return (cache==neutral_value&&raw_diff(actual,neutral_value)<=8&&fresh())||
        fail("C_FINAL");
}
static bool benchmark_baseline(void){
    if(!mode1_benchmark)return baseline();
    uint32_t rpdo_type=0,sync_control=0;
    if(!eq(0x2615,0,2,NODE)||!eq(0x6040,0,2,0U)||!eq(0x6041,0,2,0x0434U)||
       !eq(0x260E,0,2,0x20U)||!eq(0x1017,0,2,100U)||
       !eq(0x1016,1,4,0x007F07D0U)||!eq(0x6081,0,4,0U)||!eq(0x60FF,0,4,0U)||
       !eq(0x6060,0,1,1U)||!read_slow(0x1403,2,1,&rpdo_type)||
       !read_slow(0x261C,0,2,&sync_control)||
       !read_slow(0x607A,0,4,&cache)||!read_slow(0x6064,0,4,&actual))return false;
    if(!mode1_snapshot){
        mode1_rpdo_type=rpdo_type;mode1_sync_control=sync_control;mode1_cache=cache;
        mode1_snapshot=true;return true;
    }
    if(rpdo_type!=mode1_rpdo_type||sync_control!=mode1_sync_control||cache!=mode1_cache)
        return fail("L_CONFIGURATION_OR_CACHE_CHANGED");
    return true;
}
static bool benchmark(void){
    if(!wait_idle(1200)||hb<3U||!fresh()||!benchmark_baseline())return fail("ENTRY");
    for(unsigned base=0;base<N;base+=BURST){
        /* One 200 ms burst, then scheduler/guard interval. No claim of
         * uninterrupted 2 s qualification. No console output in bursts. */
        int64_t release=now()+PERIOD_US;
        for(unsigned j=0;j<BURST;j++,release+=PERIOD_US){
            while(now()<release){if(!drain())return false;}
            unsigned i=base+j;
            uint16_t idx=(i&1U)?0x6041U:0x6064U;
            uint8_t width=(i&1U)?2U:4U;
            int64_t t=0,td=0,tr=0;
            uint32_t v=0;
            ++attempted;
            if(!read_od(idx,0,width,&v,release+PERIOD_US,&t,&td,&tr)){++late;return false;}
            if(idx==0x6041U&&v!=0x0434U){bad_value=v;return fail("STATUS_CHANGED");}
            release_late[i]=t-release;tx_latency[i]=td-t;latency[i]=tr-t;
            ++valid;
        }
        if(!wait_idle(30)||!fresh()||!benchmark_baseline())return false;
    }
    return true;
}
static int cmp(const void *a,const void *b){
    int64_t x=*(const int64_t *)a,y=*(const int64_t *)b;
    return (x>y)-(x<y);
}
static void stats(const char *label,const int64_t *a,unsigned n){
    if(!n)return;
    memcpy(ordered,a,n*sizeof *a);qsort(ordered,n,sizeof *a,cmp);
    printf("D08_T_STATS,%s,n=%u,min=%" PRId64 ",median=%" PRId64
           ",p99=%" PRId64 ",max=%" PRId64 "\n",label,n,ordered[0],
           ordered[n/2],ordered[(99U*n+99U)/100U-1U],ordered[n-1]);
}

/* D08-U: bounded powered, unloaded single-actuator bench test.
 * No intentional movement, changed position demand or enable command.
 * An RPDO can energize the drive implicitly. Local independent power cutoff
 * and supervised, secured free-rotation bench are required. Neither this
 * protocol nor a zero demand is a safety-rated torque inhibition/stop.
 * Legacy motion profiles remain locked. */
#define U_CYCLES 250U
enum {U_COLD,U_TO_PREOP,U_PREOP,U_TO_OP,U_OP,U_TO_FINAL,U_FINAL};
static unsigned u_phase,u_hb_count,u_hb_tx,u_rpdo,u_tpdo,u_sync,u_completed;
static unsigned u_config,u_prime;
static int64_t u_hb_last,u_hb_due,u_hb_tx_last,u_hb_gap,u_fresh_limit=1350000LL;
static int64_t z_read_deadline;
static int64_t u_rpdo_done,u_reply_time,u_release_max,u_cycle_max,u_latency_max,u_latency_sum;
static uint8_t u_cold_state;
static bool u_bootup_seen;
static unsigned u_early_pdo1,u_early_pdo3;
static uint16_t u_last_sw;
static bool u_transition,u_neutral_valid,u_pending,u_reply;
static uint32_t u_neutral,u_last_current,u_last_voltage,u_last_velocity;
static unsigned u_latency_n,u_target_clear_tpdo1,u_target_clear_tpdo4,u_target_clear_sdo;
static D2dBusInfo u_bus;
/* D08-W: separate low-speed mode3 bench experiment, not a production
 * enable profile. All U stationary guards remain unchanged in U. */
static bool w_mode,w_live,w_enabled,w_recovering,w_warm;
static bool w_manual,w_stop_requested,w_console_done,w_timeout_stop,w_manual_early_stop;
static bool w_high_speed,w_manual_reached,w_continuous,w_live_changes;
#define WL_RUN_LIMIT_MS 60000U
/* WL-PANIC-01: locked pending real driver/root-cause and stopping review. */
static const bool w_motion_release=false;
static bool w_auto,w_auto_complete;
static int32_t w_live_request;
static unsigned w_live_steps,w_live_settled,w_live_mask,w_live_changes_ok;
static struct {int32_t rpm;int64_t command_us,settled_us;unsigned samples;int32_t min,max;int64_t sum;} w_live_trace[16];
static int64_t w_cont_start,w_cont_stop_seen;
static uint64_t w_cont_steady_n;
static int64_t w_cont_steady_sum;
static int32_t w_cont_steady_min=INT32_MAX,w_cont_steady_max=INT32_MIN;
static bool k_stress,k_arb,g_fault,g_passive,g_silent,a_position_readonly;
static bool position_pdo_probe,ap_heartbeat_authorized,as_probe;
static unsigned as_steps;
static bool at_probe;
static bool ar_probe,ar_post;
#define AR_MAGIC UINT32_C(0x41525253)
static RTC_NOINIT_ATTR struct {uint32_t magic,neutral,marker,check;} ar_retained;
static uint32_t as_entry_mode,as_entry_sync;
#define AT_CYCLES 5000U
static uint32_t at_last_target,at_cache_readback;
static unsigned at_changes;
static uint32_t as_before[2],as_after[2],as_sent[2],as_sync_control;
static unsigned ap_idle_checks;
static uint32_t ap_target;
static unsigned position_pdo2_rx;
static bool r_disable_authorized,r_disable_attempted;
#if defined(D08_REVIEWED_RECOVERY_FIXTURE) && D08_REVIEWED_RECOVERY_FIXTURE == 1
static bool r_disable_ack;
#endif
static unsigned g_passive_state,g_passive_hb;
static int64_t g_silent_start,g_silent_end,g_last_app_tx;
static unsigned g_samples,g_state;
static int64_t g_last_hb,g_first_fault_hb,g_first_alarm;
static uint32_t g_cw,g_sw,g_alarm,g_vel,g_pos,g_target;
static uint32_t g_anchor;
static struct {int64_t us;uint32_t cw,sw,alarm,vel,pos,target;unsigned state;} g_log[160];
static unsigned k_groups,k_reads;
static bool ka_phase_probe;
static int64_t ka_pdo_time,ka_pdo_prev;
static unsigned ka_attempts,ka_pdo_count;
static int64_t ka_period,ka_release_late_max,ka_release_late_min=INT64_MAX;
static int64_t k_max_sdo_us,k_max_group_us;
static uint16_t k_sdo_index;
static int64_t k_sdo_start,k_sdo_reply;
static D2dTxDiagnostic k_tx;
#define W_MANUAL_RPM 100
#define W_MANUAL_MS 10000U
/* Supervised bench only: separate local physical-stop confirmation,
 * no automatic arming/restart or retry on ambiguous TX. Continuous mode
 * removes the normal run-duration limit, not transaction/fault deadlines. */
static int32_t w_manual_rpm(void){return w_high_speed?500:W_MANUAL_RPM;}
static unsigned w_manual_ms(void){return w_live_changes?WL_RUN_LIMIT_MS:(w_continuous?0U:(w_high_speed?8000U:W_MANUAL_MS));}
static unsigned w_manual_stop_ms(void){return w_high_speed?6500U:1800U;}
static bool w_stop(void){return __atomic_load_n(&w_stop_requested,__ATOMIC_ACQUIRE);}
static void w_console_stop(void *arg){
    (void)arg;
    while(!__atomic_load_n(&w_console_done,__ATOMIC_ACQUIRE)){
        int c=getchar();
        if(c=='0'){
            __atomic_store_n(&w_stop_requested,true,__ATOMIC_RELEASE);
            break;
        }
        if(w_live_changes&&!w_auto&&(c=='1'||c=='2'||c=='5')){
            int32_t rpm=c=='1'?100:(c=='2'?250:500);
            __atomic_store_n(&w_live_request,rpm,__ATOMIC_RELEASE);
        }
        if(c==EOF)clearerr(stdin);
        vTaskDelay(1);
    }
    vTaskDelete(NULL);
}
static int32_t w_speed_limit(void){return w_high_speed?5500:(w_manual?1500:500);}
static uint32_t w_entry_mode,w_entry_alarm,w_entry_cache,w_entry_profile,w_entry_type,w_entry_period;
static uint32_t w_sync_entry,w_sync_final,w_entry_cw,w_entry_sw;
static uint32_t w_stationary_vel[3],w_stationary_pos[3];
static unsigned w_stationary_n,w_stationary_sets;
static int32_t w_stationary_peak;
static unsigned w_stage,w_commands,w_samples,w_pdo3;
static bool w_abort_attempt,w_abort_tx;
#ifdef DREG4V_IMAGE
#include "j2_motion_profile.h"
static const struct {int32_t lower_raw,upper_raw;uint32_t stopping_reserve_raw;}
    velocity_travel=J2_VELOCITY_PROFILE;
static bool w_suite_complete,w_suite_pass;
static bool w_suite_active;
static bool velocity_in_travel(uint32_t raw,bool demand){
    int32_t position;
    memcpy(&position,&raw,sizeof position);
    int64_t reserve=demand?velocity_travel.stopping_reserve_raw:0;
    return position>=(int64_t)velocity_travel.lower_raw+reserve&&position<=(int64_t)velocity_travel.upper_raw-reserve;
}
#define W_STAGE_CAP 12U
#define W_TRACE_CAP 640U
#else
#define W_STAGE_CAP 8U
#define W_TRACE_CAP 512U
#endif
static int64_t w_cmd_time[W_STAGE_CAP];
static int64_t w_end;
static int32_t w_target;
static uint16_t w_cw;
static uint32_t w_pdo_pos,w_pdo_speed;
static int64_t w_pdo_time;
static int32_t w_peak_pos,w_peak_neg;
static struct {
    int64_t t,pdo_t;unsigned stage;int32_t target,speed;
    uint32_t position,pdo_position,pdo_speed,cw,sw,current,voltage,target_read,alarm;
} w_log[W_TRACE_CAP];
static int32_t w_signed16(uint32_t v){
    int32_t n=(int32_t)(v&0xFFFFU);return n>=32768?n-65536:n;
}
static bool w_sw_ok(uint32_t sw){
    return sw==0x0037U||sw==0x0437U;
}
/* Manual p15: bit10 is goal achievement, not a fault/enable bit.
 * Only allow it to clear after our first completed same-cache SYNC.
 * Every other bit and every existing position/state guard stays exact. */
static bool u_status_ok(uint32_t sw){
    return sw==0x0414U||(as_probe&&sw==0x0434U)||((u_sync>0U||at_probe)&&sw==0x0014U);
}
/* W-only stationary candidate status. 0434 was observed with
 * CW0002/0000 in earlier vendor tests. Never infer torque inhibition
 * from it: the entry and post-configuration SDO checks still require
 * exact CW0002, zero velocity demand, alarm and stationary feedback.
 * U stationary interpolation test retains its original exact guard. */
static bool w_stationary_status(uint32_t sw){
    return sw==0x0414U||sw==0x0434U;
}
static bool u_clean(void){
    return (d2d_info(&u_bus)&&!u_bus.tec&&!u_bus.rec&&u_bus.errors==((k_arb||w_live_changes)?d2d_arbitration_recovered():0U)&&!u_bus.drops&&
            d2d_transport_ok())||fail("U_BUS");
}
static uint32_t u_le32(const uint8_t *p){
    return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
}
static bool u_observe(const D2dRx *r){
    const CanFrame *f=&r->frame;
    if(g_fault){
        /* Observation only after withdrawal: no control or recovery.
         * Do not infer disable from a vendor statusword alone. */
        if(f->id==0x700U+NODE&&f->dlc==1U){
            unsigned st=f->data[0];
            if((st!=5U&&st!=4U)||(g_state==4U&&st!=4U))
                return reject(f,"G_FAULT_NMT");
            if(st==4U&&!g_first_fault_hb)g_first_fault_hb=r->us;
            g_state=st;u_hb_last=r->us;++u_hb_count;return true;
        }
        if(f->id==0x180U+NODE&&f->dlc==6U){
            u_last_sw=(uint16_t)f->data[4]|((uint16_t)f->data[5]<<8);
            if(ar_post&&!w_stationary_status(u_last_sw)&&u_last_sw!=0x0014U)
                return reject(f,"AR_POST_TPDO1_STATUS");
            return raw_diff(u_le32(f->data),g_anchor)<=8||reject(f,"G_PDO_POSITION");
        }
        if(f->id==0x380U+NODE&&f->dlc==8U){
            uint32_t v=u_le32(&f->data[4]);
            return (raw_diff(u_le32(f->data),g_anchor)<=8&&
                (v==0U||v==1U||v==UINT32_MAX))||reject(f,"G_PDO_MOVEMENT");
        }
        return reject(f,"G_UNEXPECTED_RX");
    }
    if(f->id==0x700U+NODE&&f->dlc==1U){
        uint8_t state=f->data[0];
        if(u_phase==U_COLD){
            /* A CANopen boot-up indication is not an operational heartbeat. */
            if(state==0U&&!u_cold_state&&!u_bootup_seen){
                u_bootup_seen=true;return true;
            }
            if(w_recovering){
                if(state!=4U&&state!=5U&&state!=0x7FU)
                    return reject(f,"W_RECOVERY_STATE");
                if(u_cold_state!=4U&&state!=u_cold_state)
                    return reject(f,"W_RECOVERY_RELATCH_OR_CHANGE");
            }else if((state!=5U&&state!=0x7FU&&!((w_mode||as_probe)&&state==4U))||
                     (u_cold_state&&state!=u_cold_state))
                return reject(f,"U_COLD_STATE");
            u_cold_state=state;
        }else{
            uint8_t expected=(u_phase==U_OP||u_phase==U_TO_OP)?5U:0x7FU;
            uint8_t previous=u_phase==U_TO_OP?0x7FU:5U;
            bool changing=u_phase==U_TO_OP||u_phase==U_TO_PREOP||u_phase==U_TO_FINAL;
            if(state==expected)u_transition=true;
            else if(!changing||u_transition||state!=previous)
                return reject(f,"U_HEARTBEAT_STATE");
        }
        u_hb_last=r->us;++u_hb_count;return true;
    }
    /* AS observed periodic TPDO3 even with NMT04 after AP heartbeat
     * withdrawal. Accept stationary diagnostic traffic only in this
     * exact warm-entry phase. It does not authorize recovery; as_entry
     * still requires CW0002, disabled SW, exact alarm and neutral cache. */
    if(as_probe&&u_phase==U_COLD&&u_cold_state==4U){
        if(f->id==0x180U+NODE){
            if(f->dlc!=6U)return reject(f,"AS_FAULT_TPDO1_DLC");
            uint16_t sw=(uint16_t)f->data[4]|((uint16_t)f->data[5]<<8);
            u_last_sw=sw;
            return ((w_stationary_status(sw)||(at_probe&&sw==0x0014U))&&
                (!u_neutral_valid||raw_diff(u_le32(f->data),u_neutral)<=8))
                ||reject(f,"AS_FAULT_TPDO1_STATE");
        }
        if(f->id==0x380U+NODE){
            if(f->dlc!=8U)return reject(f,"AS_FAULT_TPDO3_DLC");
            uint32_t v=u_le32(&f->data[4]);
            return ((v==0U||v==1U||v==UINT32_MAX)&&
                (!u_neutral_valid||raw_diff(u_le32(f->data),u_neutral)<=8))
                ||reject(f,"AS_FAULT_TPDO3_STATE");
        }
    }
    /* On cold startup the drive can publish TPDO1/3 before its first
     * periodic heartbeat. These observations do not authorize commands.
     * During NMT Start, the same PDOs may precede the first 05 heartbeat. */
    bool early=u_phase==U_COLD&&!u_cold_state;
    bool op=u_phase==U_OP||u_phase==U_TO_OP||early||
        ((u_phase==U_TO_PREOP||u_phase==U_TO_FINAL)&&!u_transition)||
        (u_phase==U_COLD&&u_cold_state==5U);
    if(op&&f->id==0x180U+NODE&&f->dlc==6U){
        if(early)++u_early_pdo1;
        u_last_sw=(uint16_t)f->data[4]|((uint16_t)f->data[5]<<8);
        if(w_live){
            if(w_sw_ok(u_last_sw)||
               ((!w_enabled||w_cw==2U)&&w_stationary_status(u_last_sw)))return true;
            return reject(f,"W_TPDO1_STATUS");
        }
        if(!((w_mode||a_position_readonly)?w_stationary_status(u_last_sw):u_status_ok(u_last_sw))||
           (u_neutral_valid&&raw_diff(u_le32(f->data),u_neutral)>8))
            return reject(f,"U_TPDO1_GUARD");
        if(u_last_sw==0x0014U)++u_target_clear_tpdo1;
        return true;
    }
    if(position_pdo_probe&&f->id==0x280U+NODE){
        if(!op||f->dlc!=6U||!u_neutral_valid)return reject(f,"AP_TPDO2_FORMAT");
        uint16_t sw=(uint16_t)f->data[4]|((uint16_t)f->data[5]<<8);
        if(!w_stationary_status(sw)||raw_diff(u_le32(f->data),u_neutral)>8)
            return reject(f,"AP_TPDO2_STATE");
        ++position_pdo2_rx;return true;
    }
    if(w_mode&&f->id==0x380U+NODE){
        if(f->dlc!=8U)return reject(f,"W_TPDO3_DLC");
        if(!op)return reject(f,"W_TPDO3_NMT_STATE");
    }
    if(op&&f->id==0x380U+NODE&&f->dlc==8U){
        if(early)++u_early_pdo3;
        if(ka_phase_probe){ka_pdo_prev=ka_pdo_time;ka_pdo_time=r->us;++ka_pdo_count;}
        uint32_t v=u_le32(&f->data[4]);
        if(w_live){
            /* J2 physical W result: signed32 whole RPM, not SDO tenths. */
            int32_t speed=0;memcpy(&speed,&v,4);
            int32_t limit=w_speed_limit()/10;
            if(speed>limit||speed< -limit)return reject(f,"W_TPDO3_SPEED_LIMIT");
            w_pdo_pos=u_le32(f->data);w_pdo_speed=v;w_pdo_time=r->us;++w_pdo3;
            return true;
        }
        return ((!u_neutral_valid||raw_diff(u_le32(f->data),u_neutral)<=8)&&
            (v==0U||v==1U||v==UINT32_MAX||v==65535U))||reject(f,"U_TPDO3_GUARD");
    }
    if(u_phase==U_OP&&f->id==0x480U+NODE){
        AvatarMFeedback fb={0};
        if(!u_pending||u_reply||r->us<u_rpdo_done||
           !avatar_m_parse_tpdo4(NODE,f,&fb))return reject(f,"U_TPDO4_MATCH");
        u_last_sw=fb.statusword;
        uint32_t raw=0;memcpy(&raw,&fb.actual_position,4);
        if(!u_status_ok(fb.statusword)||raw_diff(raw,u_neutral)>8)
            return reject(f,"U_TPDO4_GUARD");
        if(fb.statusword==0x0014U)++u_target_clear_tpdo4;
        u_reply=true;u_reply_time=r->us;++u_tpdo;return true;
    }
    return reject(f,"U_UNEXPECTED_RX");
}
static bool u_drain(void){
    D2dRx r;unsigned n=0;
    while(d2d_pop(&r)){
        if(++n>64U)return fail("U_BACKLOG");
        if(!u_observe(&r))return false;
    }
    return d2d_transport_ok()||fail("U_TRANSPORT");
}
static bool u_fresh(void){
    return (u_hb_last&&now()-u_hb_last<=u_fresh_limit)||fail("U_HB_STALE");
}
static bool u_service(int64_t deadline){
    if(a_position_readonly&&u_hb_due&&!(position_pdo_probe&&ap_heartbeat_authorized))return fail("A_HEARTBEAT_FORBIDDEN");
    if(g_silent&&u_hb_due)return fail("G_SILENT_HEARTBEAT_FORBIDDEN");
    if(!u_hb_due||now()<u_hb_due)return true;
    int64_t end=u_hb_due+2000LL;if(deadline<end)end=deadline;
    CanFrame f={0};int64_t done=0;
    if(now()>=end||!canopen_heartbeat_build(127U,CANOPEN_HEARTBEAT_OPERATIONAL,&f)||
       !d2d_send(&f,end,&done))return fail("U_CONTROLLER_HB");
    if(u_hb_tx_last){
        int64_t gap=done-u_hb_tx_last;
        if(gap>u_hb_gap)u_hb_gap=gap;
        if(gap>102000LL)return fail("U_HB_GAP");
    }
    u_hb_tx_last=done;u_hb_due+=100000LL;++u_hb_tx;return true;
}
static bool u_wait(int64_t end){
    while(now()<end){
        if(!u_drain()||!u_fresh()||!u_service(end+2000LL))return false;
        int64_t wake=end;if(u_hb_due&&u_hb_due<wake)wake=u_hb_due;
        if(now()<wake)(void)d2d_wait(wake);
    }
    return u_drain()&&u_fresh()&&u_clean();
}
static bool u_sdo(uint16_t idx,uint8_t sub,uint8_t width,uint32_t *value,bool write){
    CanFrame f={0};CanopenSdoResponse p={0};int64_t done=0;
    failed_index=idx;
    if(g_silent)return fail("G_SILENT_SDO_FORBIDDEN");
    if(!u_drain()||!u_fresh()||!u_clean())return false;
    int64_t sdo_budget=(w_live||k_stress)?8000LL:50000LL;
    if(w_live&&now()+sdo_budget>=w_end)return fail("W_STAGE_DEADLINE");
    if(u_hb_due&&u_hb_due-now()<sdo_budget+5000LL){
        if(w_live&&u_hb_due+sdo_budget>=w_end)return fail("W_STAGE_DEADLINE");
        if(!u_wait(u_hb_due)||!u_service(now()+2000LL))return false;
    }
    if(write){
        if(a_position_readonly)return fail("A_WRITE_FORBIDDEN");
        if(g_fault){
            /* Isolated reviewed recovery experiment: one disable-only SDO.
             * Never permit this in the original watchdog observation tests. */
            if(!r_disable_authorized||r_disable_attempted||g_state!=4U||u_hb_due||
               idx!=0x6040U||sub!=0U||width!=2U||*value!=2U)
                return fail("G_WRITE_FORBIDDEN");
            r_disable_attempted=true;
            if(!canopen_sdo_build_write_u16(NODE,idx,sub,2U,&f))return fail("R_DISABLE_BUILD");
        }else{
        if(u_phase!=U_PREOP)return fail("U_WRITE_STATE");
        bool built=false;
        if(u_config==0U&&idx==0x6081U&&sub==0U&&width==4U&&*value==0U)
            built=canopen_sdo_build_write_u32(NODE,idx,sub,*value,&f);
        else if(u_config==1U&&idx==0x6060U&&sub==0U&&width==1U&&*value==(w_mode?3U:7U))
            built=canopen_sdo_build_write_u8(NODE,idx,sub,(uint8_t)*value,&f);
        else if(u_config==2U&&idx==0x1017U&&sub==0U&&width==2U&&*value==100U)
            built=canopen_sdo_build_write_u16(NODE,idx,sub,(uint16_t)*value,&f);
        else if(u_config==3U&&idx==0x1403U&&sub==2U&&width==1U&&*value==1U)
            built=canopen_sdo_build_write_u8(NODE,idx,sub,(uint8_t)*value,&f);
        else if(u_config==4U&&idx==0x607AU&&sub==0U&&width==4U&&
                u_neutral_valid&&*value==u_neutral)
            built=canopen_sdo_build_write_u32(NODE,idx,sub,*value,&f);
        else if(w_mode&&u_config==5U&&idx==0x261CU&&sub==0U&&width==2U&&*value==0U)
            built=canopen_sdo_build_write_u16(NODE,idx,sub,0U,&f);
        if(!built)return fail("U_WRITE_ALLOWLIST");
        ++u_config;
        }
    }else if(!canopen_sdo_build_read(NODE,idx,sub,&f))return fail("U_SDO_BUILD");
    int64_t end=now()+sdo_budget;
    if(w_live&&end>w_end)end=w_end;
    if(z_read_deadline){
        if(!a_position_readonly||write||u_hb_due)return fail("Z_READ_ONLY_GUARD");
        if(end>z_read_deadline)end=z_read_deadline;
        if(now()>=end)return fail("Z_CYCLE_DEADLINE");
    }
    if(k_stress){k_sdo_index=idx;k_sdo_start=now();k_sdo_reply=0;}
    /* WL candidate: at most one classified arbitration retry per run,
     * only for live SDO uploads. All command/HB/NMT/write TX and subsequent
     * errors retain single-shot fail-closed behavior. No deadline extension. */
    bool wl_retry=w_live_changes&&w_live&&!write&&!d2d_arbitration_recovered();
    bool sent=((k_arb&&k_stress&&!write)||wl_retry)?
        d2d_send_read_retry(&f,end,&done):d2d_send(&f,end,&done);
    if(k_stress)k_tx=d2d_last_tx();
    if(!sent)return fail("U_SDO_TX");
    while(now()<end){
        D2dRx r;
        if(!d2d_pop(&r)){(void)d2d_wait(end);continue;}
        if(r.frame.id!=canopen_sdo_tx_id(NODE)){
            if(!u_observe(&r))return false;
            continue;
        }
        if(r.us<done||r.us>=end||now()>=end||
           !canopen_sdo_parse_response(NODE,&r.frame,&p)||p.index!=idx||p.subindex!=sub)
            return reject(&r.frame,"U_SDO_MISMATCH");
        if(write)return p.type==CANOPEN_SDO_RESPONSE_WRITE_OK||fail("U_SDO_ACK");
        if(p.type!=CANOPEN_SDO_RESPONSE_READ||p.data_size!=width)
            return reject(&r.frame,"U_SDO_TYPE_WIDTH");
        *value=p.value;
        if(k_stress){k_sdo_reply=r.us;++k_reads;int64_t dt=now()-k_sdo_start;if(dt>k_max_sdo_us)k_max_sdo_us=dt;}
        return true;
    }
    return fail("U_SDO_TIMEOUT");
}
static bool u_read(uint16_t idx,uint8_t sub,uint8_t w,uint32_t *value){
    return u_sdo(idx,sub,w,value,false);
}
static bool u_eq(uint16_t idx,uint8_t sub,uint8_t w,uint32_t expected){
    uint32_t v=0;
    if(!u_read(idx,sub,w,&v))return false;
    if(v!=expected){bad_value=v;return fail("U_REGISTER_MISMATCH");}
    return true;
}
static bool u_write(uint16_t idx,uint8_t sub,uint8_t w,uint32_t value){
    return u_sdo(idx,sub,w,&value,true)&&u_eq(idx,sub,w,value);
}
/* D08-W observed zero-demand encoder speed noise up to +/-0.3 rpm.
 * Use three spaced samples, <=2 raw-count position span and exact
 * CW/SW/zero target checks. A speed outside the observed noise band
 * or any displacement beyond the existing span fails immediately.
 * This is a diagnostic, not safety-rated standstill detection. */
static bool w_stationary_sample(uint32_t *pos,uint32_t *vel){
    w_stationary_n=0;++w_stationary_sets;
    memset(w_stationary_vel,0,sizeof w_stationary_vel);
    memset(w_stationary_pos,0,sizeof w_stationary_pos);
    for(unsigned i=0;i<3U;++i){
        uint32_t v=0,p=0;
        if(!u_read(0x606C,0,2,&v))return false;
        w_stationary_vel[i]=v;
        int32_t speed=w_signed16(v);
        int32_t mag=speed<0?-speed:speed;
        if(mag>w_stationary_peak)w_stationary_peak=mag;
        if(!u_read(0x6064,0,4,&p))return false;
        w_stationary_pos[i]=p;w_stationary_n=i+1U;
        if(mag>3){failed_index=0x606CU;bad_value=v;return fail("W_STATIONARY_SPEED");}
        if(u_neutral_valid&&raw_diff(p,u_neutral)>8){
            bad_value=p;return fail("W_STATIONARY_CACHE_DRIFT");
        }
        for(unsigned j=0;j<i;++j){
            if(raw_diff(p,w_stationary_pos[j])>2){
                bad_value=p;return fail("W_STATIONARY_POSITION_SPAN");
            }
        }
        if(i<2U&&!u_wait(now()+10000LL))return false;
    }
    *pos=w_stationary_pos[2];*vel=w_stationary_vel[2];
    return true;
}
static bool u_state(uint32_t mode,uint32_t target,uint32_t profile){
    uint32_t pos=0,vel=0,voltage=0,sw=0;
    if(!u_eq(0x6040,0,2,2U)||!u_read(0x6041,0,2,&sw))return false;
    if(!(w_mode?w_stationary_status(sw):u_status_ok(sw))){bad_value=sw;return fail("U_STATUS_SDO");}
    if(sw==0x0014U)++u_target_clear_sdo;
    if(
       !u_eq(0x260E,0,2,0U)||!u_eq(0x6060,0,1,mode)||
       !u_eq(0x607A,0,4,target)||!u_eq(0x60FF,0,4,0U)||
       !u_eq(0x6081,0,4,profile)||!u_eq(0x6083,0,4,100U)||
       !u_eq(0x261D,0,2,7003U)||!u_read(0x6079,0,2,&voltage))
        return fail("U_STATE_OR_LIMIT");
    if(voltage*10U<324U*327U||voltage*10U>396U*327U){
        bad_value=voltage;return fail("U_STATE_VOLTAGE");
    }
    if(w_mode){
        if(!w_stationary_sample(&pos,&vel))return false;
    }else{
        if(!u_read(0x606C,0,2,&vel))return false;
        if(vel!=0U&&vel!=1U&&vel!=65535U){bad_value=vel;return fail("U_STATE_SPEED");}
        if(!u_read(0x6064,0,4,&pos))return false;
        if(u_neutral_valid&&raw_diff(pos,u_neutral)>8){bad_value=pos;return fail("U_STATE_POSITION");}
    }
    if(!u_read(0x6078,0,2,&u_last_current))return false;
    u_last_voltage=voltage;u_last_velocity=vel;
    return true;
}
static bool u_nmt(CanopenNmtCommand cmd,unsigned phase,unsigned next){
    CanFrame f={0};int64_t done=0;
    if(!u_drain()||!u_fresh()||!u_clean()||!canopen_nmt_build(cmd,NODE,&f))
        return fail("U_NMT_GUARD");
    u_phase=phase;u_transition=false;
    if(!d2d_send(&f,now()+20000LL,&done))return fail("U_NMT_TX");
    int64_t end=now()+u_fresh_limit;
    while(now()<end&&!u_transition){
        if(!u_drain()||!u_service(end)||!u_fresh())return false;
        int64_t wake=end;if(u_hb_due&&u_hb_due<wake)wake=u_hb_due;
        if(!u_transition&&now()<wake)(void)d2d_wait(wake);
    }
    if(!u_transition||!u_drain())return fail("U_NMT_STATE");
    u_phase=next;return true;
}
static bool u_rpdo_target(uint32_t target,int64_t deadline){
    if(target!=u_neutral&&(!at_probe||raw_diff(target,u_neutral)>16))return fail("AT_TARGET_GUARD");
    CanFrame f={0};int32_t pos=0;memcpy(&pos,&target,4);
    if(!u_drain()||!u_fresh()||!u_clean()||!u_neutral_valid||
       !avatar_m_build_rpdo4(NODE,pos,&f))return fail("U_RPDO_GUARD");
    u_pending=true;u_reply=false;
    if(!d2d_send(&f,deadline,&u_rpdo_done))return fail("U_RPDO_TX");
    ++u_rpdo;
    while(now()<deadline&&!u_reply){
        if(!u_drain())return false;
        if(!u_reply)(void)d2d_wait(deadline);
    }
    if(!u_reply||u_reply_time>=deadline||now()>=deadline||!u_drain())
        return fail("U_MISSING_TPDO_BEFORE_SYNC");
    u_pending=false;
    return true;
}
static bool u_rpdo_once(int64_t deadline){return u_rpdo_target(u_neutral,deadline);}
/* Warm W accepts stationary known startup/retained profiles only.
 * Unknown alarms or stale interpolation demand fail before recovery.
 * No NMT reset or fault-reset controlword. */
static bool w_entry_snapshot(uint32_t expected_alarm){
    uint32_t v=0,pos=0,voltage=0,current=0;
    if(!u_eq(0x2615,0,2,NODE)||!u_read(0x6040,0,2,&w_entry_cw)||
       !u_read(0x6041,0,2,&w_entry_sw))return false;
    if(w_entry_cw!=2U){bad_value=w_entry_cw;return fail("W_ENTRY_CONTROLWORD");}
    if(!w_stationary_status(w_entry_sw)){bad_value=w_entry_sw;return fail("W_ENTRY_STATUSWORD");}
    if(!u_eq(0x260E,0,2,expected_alarm)||
       !u_read(0x6060,0,1,&w_entry_mode)||
       !u_read(0x607A,0,4,&w_entry_cache)||
       !u_read(0x6081,0,4,&w_entry_profile)||
       !u_read(0x1017,0,2,&w_entry_period)||
       !u_read(0x1403,2,1,&w_entry_type)||
       !u_eq(0x60FF,0,4,0U)||!u_eq(0x6083,0,4,100U)||
       !u_eq(0x261D,0,2,7003U)||!u_eq(0x1016,1,4,0x007F07D0U)||
       !u_read(0x6079,0,2,&voltage)||!u_read(0x6078,0,2,&current))
        return false;
    if((w_entry_mode!=1U&&w_entry_mode!=3U&&w_entry_mode!=7U)||
       (w_entry_profile!=0U&&w_entry_profile!=1500U)||
       (w_entry_period!=100U&&w_entry_period!=1000U)||
       (w_entry_type!=1U&&w_entry_type!=255U)||
       voltage*10U<324U*327U||voltage*10U>396U*327U||current>4000U)
        return fail("W_ENTRY_PROFILE");
    if(!w_stationary_sample(&pos,&v))return false;
    if(w_entry_mode==7U&&raw_diff(w_entry_cache,pos)>8)
        return fail("W_ENTRY_STALE_INTERPOLATION_CACHE");
    if(w_entry_mode==1U&&raw_diff(w_entry_cache,pos)>8&&
       !(w_entry_cache==0U&&expected_alarm==0U&&w_entry_period==1000U))
        return fail("W_ENTRY_STALE_POSITION_CACHE");
    return true;
}
static bool w_entry(void){
    w_entry_alarm=u_cold_state==4U?0x20U:0U;
    if(!w_entry_snapshot(w_entry_alarm))return false;
    w_warm=w_entry_period==100U||w_entry_mode!=1U||w_entry_alarm!=0U;
#if defined(DREG4W_IMAGE) || defined(DREG4V_IMAGE)
    if(w_warm||u_cold_state!=5U||w_entry_type!=255U||w_entry_cache!=0U)
        return fail("REG4W_COLD_BASELINE_REQUIRED");
#endif
#ifdef DREG4V_IMAGE
    uint32_t pos;
    if(!u_read(0x6064,0,4,&pos)||!velocity_in_travel(pos,true))return fail("VELOCITY_ENTRY_TRAVEL");
#endif
    if(w_entry_period==100U)u_fresh_limit=350000LL;
    if(w_entry_alarm){
        /* Only observed consumer-heartbeat timeout may recover, after
         * exact CW/SW, zero demand and stationary snapshot. */
        w_recovering=true;u_hb_due=now();
        int64_t end=now()+1500000LL;
        if(!u_service(now()+2000LL))return false;
        while(now()<end&&u_cold_state==4U){
            if(!u_drain()||!u_fresh()||!u_clean()||!u_service(end))return false;
            int64_t wake=u_hb_due<end?u_hb_due:end;
            if(u_cold_state==4U&&now()<wake)(void)d2d_wait(wake);
        }
        if(u_cold_state==4U)return fail("W_RECOVERY_TIMEOUT");
        w_recovering=false;
        if(!w_entry_snapshot(0U))return false;
    }
    if(u_cold_state==0x7FU){
        u_phase=U_PREOP;u_transition=true;
    }else if(u_cold_state==5U){
        if(!u_nmt(CANOPEN_NMT_PRE_OPERATIONAL,U_TO_PREOP,U_PREOP))return false;
    }else return fail("W_ENTRY_NMT");
    return u_state(w_entry_mode,w_entry_cache,w_entry_profile);
}

static bool u_prepare(void){
    uint32_t mode=w_mode?3U:7U;
    static const struct {uint16_t idx;uint8_t sub,width;uint32_t value;} mappings[]={
        {0x2615,0,2,NODE},{0x1005,0,4,0x80U},{0x1403,1,4,0x500U+NODE},
        {0x1603,0,1,1U},{0x1603,1,4,0x607A0020U},
        {0x1803,1,4,0x480U+NODE},{0x1803,2,1,255U},{0x1A03,0,1,2U},
        {0x1A03,1,4,0x60640020U},{0x1A03,2,4,0x60410010U},
        {0x261C,0,2,0U},{0x1016,0,1,1U},{0x1016,1,4,0x007F07D0U}
    };
    int64_t end=now()+4000000LL;
    while(now()<end&&u_hb_count<3U){
        if(!u_drain()||!u_clean())return false;
        if(u_hb_count<3U)(void)d2d_wait(end);
    }
    if(u_hb_count<3U||!u_fresh())return fail("U_ENTRY_HEARTBEAT");
    if(w_mode){
        if(!w_entry())return false;
    }else if(!u_eq(0x1017,0,2,1000U)||
             !u_eq(0x1403,2,1,255U)||!u_state(1U,0U,1500U))
        return fail("U_COLD_ENTRY");
    for(unsigned i=0;i<sizeof mappings/sizeof mappings[0];++i){
        if(w_mode&&mappings[i].idx==0x261CU){
            if(!u_read(0x261C,0,2,&w_sync_entry))return false;
            if(w_sync_entry>1U){bad_value=w_sync_entry;return fail("W_UNKNOWN_SYNC_CONTROL");}
        }else if(!u_eq(mappings[i].idx,mappings[i].sub,mappings[i].width,mappings[i].value))
            return false;
    }
    if(!w_mode&&(!u_nmt(CANOPEN_NMT_PRE_OPERATIONAL,U_TO_PREOP,U_PREOP)||
       !u_state(1U,0U,1500U)))return false;
    uint32_t existing=w_mode?w_entry_cache:0U;
    if(!u_write(0x6081,0,4,0U)||!u_write(0x6060,0,1,mode)||
       !u_write(0x1017,0,2,100U))return false;
    /* Allow producer rephase while measuring the real new cadence. */
    if(!u_wait(now()+1200000LL))return false;
    u_fresh_limit=350000LL;
    if(!u_fresh()||!u_write(0x1403,2,1,1U)||!u_state(mode,existing,0U))return false;
    uint32_t pos[3]={0},speed=0;
    if(w_mode){
        if(!w_stationary_sample(&pos[2],&speed))return false;
    }else{
        for(unsigned i=0;i<3U;++i){
            if(!u_read(0x606C,0,2,&speed)||(speed!=0U&&speed!=1U&&speed!=65535U)||
               !u_read(0x6064,0,4,&pos[i]))return fail("U_NEUTRAL_SAMPLE");
            for(unsigned j=0;j<i;++j){
                if(raw_diff(pos[i],pos[j])>2)return fail("U_NOT_STATIONARY");
            }
        }
    }
    u_neutral=pos[2];u_neutral_valid=true;
    if(!u_write(0x607A,0,4,u_neutral)||!u_state(mode,u_neutral,0U)||
       !u_eq(0x1017,0,2,100U)||!u_eq(0x1403,2,1,1U))return false;
    if(w_mode){
        /* Manual p14: 261C=0 disables synchronization. A retained value
         * of one after D08-U is known. Change only in verified PRE-OP,
         * after zero-demand mode3 and the fresh neutral cache readback.
         * No SYNC is transmitted in W. */
        if(!u_state(3U,u_neutral,0U)||!u_write(0x261C,0,2,0U)||
           !u_read(0x261C,0,2,&w_sync_final)||w_sync_final!=0U)
            return fail("W_SYNC_DISABLE");
        static const struct {uint16_t idx;uint8_t sub,width;uint32_t val;} velocity_maps[]={
            {0x1402,1,4,0x400U+NODE},{0x1402,2,1,255U},
            {0x1602,0,1,3U},{0x1602,1,4,0x60400010U},
            {0x1602,2,4,0x60600008U},{0x1602,3,4,0x60FF0020U},
            {0x1802,1,4,0x380U+NODE},{0x1802,2,1,255U},
            {0x1A02,0,1,2U},{0x1A02,1,4,0x60640020U},{0x1A02,2,4,0x606C0020U}
        };
        for(unsigned i=0;i<sizeof velocity_maps/sizeof velocity_maps[0];++i)
            if(!u_eq(velocity_maps[i].idx,velocity_maps[i].sub,
                velocity_maps[i].width,velocity_maps[i].val))return false;
    }
    if(!u_hb_due)u_hb_due=now();
    return u_service(now()+2000LL)&&u_nmt(CANOPEN_NMT_START,U_TO_OP,U_OP)&&
       u_state(mode,u_neutral,0U)&&(!w_mode||u_eq(0x261C,0,2,0U));
}
static bool u_run(void){
    if(!u_prepare())return false;
    /* The first same-cache RPDO is isolated. No SYNC until an independent
     * post-RPDO register snapshot proves the original CW/SW is unchanged. */
    if(!u_rpdo_once(now()+2000LL))return false;
    u_prime=1U;
    if(!u_state(7U,u_neutral,0U))return fail("U_FIRST_RPDO_STATE_CHANGED");
    /* Keep heartbeat at cycle boundaries. No SDO or console output inside
     * the stream; never send SYNC without a matched current-cycle TPDO4. */
    int64_t release=now()+2000LL;
    for(unsigned i=0;i<U_CYCLES;++i,release+=2000LL){
        while(now()<release){
            if(!u_drain()||!u_fresh())return false;
            if(now()<release)(void)d2d_wait(release);
        }
        int64_t start=now(),deadline=release+2000LL;
        if(start-release>250LL||start>=deadline)return fail("U_RELEASE_DEADLINE");
        if(start-release>u_release_max)u_release_max=start-release;
        if(!u_service(deadline)||!u_rpdo_once(deadline))return false;
        int64_t lag=u_reply_time-u_rpdo_done;
        u_latency_sum+=lag;++u_latency_n;if(lag>u_latency_max)u_latency_max=lag;
        if(!u_drain()||!u_fresh()||!u_clean()||now()>=deadline)
            return fail("U_PRE_SYNC_GUARD");
        CanFrame f={0};int64_t done=0;avatar_m_build_sync(&f);
        if(!d2d_send(&f,deadline,&done))return fail("U_SYNC_TX");
        ++u_sync;++u_completed;
        int64_t elapsed=done-release;if(elapsed>u_cycle_max)u_cycle_max=elapsed;
    }
    if(!u_state(7U,u_neutral,0U)||!u_nmt(CANOPEN_NMT_PRE_OPERATIONAL,U_TO_FINAL,U_FINAL))
        return false;
    return u_state(7U,u_neutral,0U)&&u_clean();
}
static void u_test(void){
    bool ok=d2d_bus_init();
    if(!ok){printf("D08_U_END,STOPPED,reason=INIT\n");return;}
    ok=u_clean()&&u_run();
    if(!ok)fail("U_STOPPED");
    u_hb_due=0;
    bool info=d2d_info(&u_bus),quiet=d2d_bus_quiet();
    if(!info||!quiet||u_bus.tec||u_bus.rec||u_bus.errors||u_bus.drops)ok=false;
    printf("D08_U_TIMING,release_max_us=%" PRId64 ",cycle_max_us=%" PRId64
        ",feedback_mean_us=%.2f,feedback_max_us=%" PRId64 ",hb_max_gap_us=%" PRId64 "\n",
        u_release_max,u_cycle_max,u_latency_n?(double)u_latency_sum/u_latency_n:0.0,u_latency_max,u_hb_gap);
    printf("D08_U_READBACK,current_raw=%" PRIu32 ",voltage_raw=%" PRIu32 ",velocity_raw=%04" PRIX32 ",latency_samples=%u\n",
        u_last_current,u_last_voltage,u_last_velocity,u_latency_n);
    printf("D08_U_DETAIL,phase=%u,config=%u,prime=%u,last_index=%04X,bad_value=%08" PRIX32
        ",last_sw=%04X,bad_id=%03X,bad_dlc=%u,neutral=%08" PRIX32 ",bad_data=",
        u_phase,u_config,u_prime,(unsigned)failed_index,bad_value,(unsigned)u_last_sw,
        (unsigned)bad_id,(unsigned)bad_dlc,u_neutral);
    for(unsigned i=0;i<bad_dlc&&i<8U;++i){
        printf("%02X",bad_data[i]);
    }
    putchar('\n');
    printf("D08_U_STATUS,target_clear_tpdo1=%u,target_clear_tpdo4=%u,target_clear_sdo=%u\n",
        u_target_clear_tpdo1,u_target_clear_tpdo4,u_target_clear_sdo);
    printf("D08_U_STARTUP,bootup=%u,early_tpdo1=%u,early_tpdo3=%u,first_state=%02X,heartbeats=%u\n",
        (unsigned)u_bootup_seen,u_early_pdo1,u_early_pdo3,(unsigned)u_cold_state,u_hb_count);
    printf("D08_U_BUS,tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u\n",
        (unsigned)u_bus.tec,(unsigned)u_bus.rec,(unsigned)u_bus.errors,
        (unsigned)u_bus.drops,(unsigned)quiet);
    printf("D08_U_END,%s,completed=%u,rpdo=%u,tpdo=%u,sync=%u,hb=%u,reason=%s\n",
        ok?"STATIONARY_TIMING_ONLY":"STOPPED",u_completed,u_rpdo,u_tpdo,u_sync,u_hb_tx,reason);
    printf("No further CAN commands. Switch motor power off using the local independent cutoff; on a fault or unexpected motion act immediately, not after the log. Verify safe state before another run. No automatic restart.\n");
}


/* W: actual velocity readback. Fixed ±30 motor rpm only, no SYNC or
 * changed position demand. Supervised free unloaded motor and independent
 * cutoff are mandatory; software monitors are not safety-rated limits.
 * No new nonzero command after any error. */
static bool w_command(uint16_t cw,int32_t target){
    bool allowed=(cw==0x000FU&&(target==0||
         (w_manual?(target==w_manual_rpm()||(w_live_changes&&(target==100||target==250))):(target==30||target== -30))))||
         ((cw==0x010FU||cw==2U)&&target==0);
    if(w_manual&&target!=0&&w_stop())return fail("W_STOP_BEFORE_TX");
    if(!w_mode||!w_live||u_phase!=U_OP||!allowed||
       !u_drain()||!u_fresh()||!u_clean())return fail("W_COMMAND_GUARD");
    uint32_t raw=(uint32_t)target;
    CanFrame f={.id=0x400U+NODE,.dlc=7U};
    f.data[0]=(uint8_t)cw;f.data[1]=(uint8_t)(cw>>8);f.data[2]=3U;
    for(unsigned i=0;i<4U;++i)f.data[3U+i]=(uint8_t)(raw>>(8U*i));
    int64_t t=0;
    w_cw=cw;w_target=target;
    if(!u_service(now()+2000LL)||!d2d_send(&f,now()+5000LL,&t))
        return fail("W_COMMAND_TX");
    if(w_stage<W_STAGE_CAP)w_cmd_time[w_stage]=t;
    ++w_commands;return true;
}
static bool w_sample(bool *zero,bool *reached){
    const unsigned capacity=(unsigned)(sizeof w_log/sizeof w_log[0]);
    if(w_samples==UINT32_MAX||(!w_continuous&&w_samples>=capacity))return fail("W_TRACE_FULL");
    uint32_t speed=0,position=0,sw=0,cw=0,cur=0,voltage=0,alarm=0,target=0;
    if(!u_read(0x606C,0,2,&speed))return false;
    int64_t sampled=now();
    int32_t rpm10=w_signed16(speed);
    if(rpm10>w_speed_limit()||rpm10< -w_speed_limit()){bad_value=speed;return fail("W_SPEED_LIMIT");}
    if(!u_read(0x6041,0,2,&sw)||
       !u_read(0x6040,0,2,&cw)||!u_read(0x260E,0,2,&alarm)||
       !u_read(0x60FF,0,4,&target)||!u_read(0x6064,0,4,&position)||
       !u_read(0x6078,0,2,&cur)||!u_read(0x6079,0,2,&voltage))return false;
    unsigned i=w_samples++%capacity;
    w_log[i].t=sampled;w_log[i].stage=w_stage;w_log[i].target=w_target;
    w_log[i].speed=rpm10;w_log[i].position=position;w_log[i].cw=cw;w_log[i].sw=sw;
    w_log[i].current=cur;w_log[i].voltage=voltage;
    w_log[i].target_read=target;w_log[i].alarm=alarm;
    w_log[i].pdo_t=w_pdo_time;w_log[i].pdo_position=w_pdo_pos;w_log[i].pdo_speed=w_pdo_speed;
    if(rpm10>w_peak_pos)w_peak_pos=rpm10;
    if(rpm10<w_peak_neg)w_peak_neg=rpm10;
    if(alarm||cur>4000U||voltage*10U<324U*327U||voltage*10U>396U*327U||
       rpm10>w_speed_limit()||rpm10< -w_speed_limit()||target!=(uint32_t)w_target||cw!=w_cw||
       (w_cw==2U?!w_stationary_status(sw):!w_sw_ok(sw)))
        return fail("W_REGISTER_GUARD");
    if((w_target>0&&rpm10< -10)||(w_target<0&&rpm10>10))
        return fail("W_DIRECTION");
    if(w_cw!=2U)w_enabled=true;
#ifdef DREG4V_IMAGE
    if(!velocity_in_travel(position,w_target!=0)||w_samples>W_TRACE_CAP)
        return fail("VELOCITY_TRAVEL_OR_TRACE_LIMIT");
#endif
    *zero=rpm10>= -10&&rpm10<=10;
    *reached=w_target>0?(rpm10>=w_target*9&&rpm10<=w_target*11):
        w_target<0?(rpm10>=w_target*11&&rpm10<=w_target*9):*zero;
    return u_fresh()&&u_clean();
}
static bool w_segment(unsigned stage,uint16_t cw,int32_t target,unsigned duration_ms){
    w_stage=stage;
    w_end=now()+(int64_t)duration_ms*1000LL+120000LL;
    if(!w_command(cw,target))return false;
    int64_t start=now(),end=start+(int64_t)duration_ms*1000LL;
    unsigned consecutive=0;bool attained=false,key_stop=false;
    /* Initial settle is bounded; command and all subsequent samples remain
     * in one absolute segment budget. No serial output while energized. */
    if(!u_wait(start+30000LL))return false;
    while(now()+85000LL<end){
        if(w_manual&&target!=0&&w_stop()){key_stop=true;break;}
        bool zero=false,reached=false;
        if(!w_sample(&zero,&reached))return false;
        if(target==0)consecutive=zero?consecutive+1U:0U;
        else if(reached)attained=true;
        if(w_manual&&target!=0&&w_stop()){key_stop=true;break;}
        int64_t next=now()+(w_high_speed?40000LL:(w_manual?25000LL:10000LL));
        if(next<end&&!u_wait(next))return false;
    }
    if(target==0&&consecutive<3U)return fail("W_ZERO_NOT_CONFIRMED");
    if(w_manual&&target!=0){
        w_manual_early_stop=key_stop;
        w_timeout_stop=!key_stop;
        w_manual_reached=attained;
        /* A user stop before reaching speed is a normal stop request,
         * not evidence of achieved speed. Always continue to zero demand. */
        return true;
    }
    if(target!=0&&!attained)return fail("W_SPEED_NOT_REACHED");
    return true;
}
/* Hold one verified 500 RPM demand, no periodic command replay.
 * The operator's zero key ends normal motion. Every feedback group has
 * a fresh finite deadline; no task or CAN receive can wait indefinitely.
 * Ring logging preserves recent fault/stop evidence regardless of duration. */
static bool w_continuous_segment(void){
    w_stage=2U;
    w_end=now()+200000LL;
    if(!w_command(0x000FU,w_manual_rpm()))return false;
    w_cont_start=w_cmd_time[2U];
    if(!u_wait(now()+30000LL))return false;
    unsigned outside=0;
    while(!w_stop()){
        w_end=now()+200000LL;
        bool zero=false,reached=false;
        if(!w_sample(&zero,&reached))return false;
        if(reached)w_manual_reached=true;
        const unsigned cap=(unsigned)(sizeof w_log/sizeof w_log[0]);
        const unsigned i=(w_samples-1U)%cap;
        if(w_log[i].t-w_cont_start>=7000000LL){
            /* 7s is a speed-acquisition deadline, not a run timeout. */
            if(!w_manual_reached)return fail("WC_SPEED_NOT_REACHED");
            outside=reached?0U:outside+1U;
            if(outside>=3U)return fail("WC_TRACKING");
            int32_t speed=w_log[i].speed;
            ++w_cont_steady_n;w_cont_steady_sum+=speed;
            if(speed<w_cont_steady_min)w_cont_steady_min=speed;
            if(speed>w_cont_steady_max)w_cont_steady_max=speed;
        }
        if(w_stop())break;
        if(!u_wait(now()+40000LL))return false;
    }
    w_cont_stop_seen=now();
    w_manual_early_stop=true;
    w_timeout_stop=false;
    return true;
}
/* Live changes use positive targets only; zero is a latched terminal
 * request. Queue at most one requested target and consume only after a
 * verified settled interval; never replay or send a target on a fault. */
static bool w_live_segment(void){
    w_stage=2U;w_end=now()+200000LL;
    (void)__atomic_exchange_n(&w_live_request,0,__ATOMIC_ACQ_REL);
    if(!w_command(0x000FU,500))return false;
    w_cont_start=w_cmd_time[2U];
    int64_t cmd=w_cont_start,stable_since=0;
    const int64_t run_end=w_cont_start+(int64_t)WL_RUN_LIMIT_MS*1000LL;
    unsigned outside=0;bool settled=false;
    static const int32_t auto_targets[]={500,250,100,500};
    for(;;){
        if(w_live_steps==UINT32_MAX)return fail("WL_COUNT");
        unsigned j=w_live_steps++%16U;
        memset(&w_live_trace[j],0,sizeof w_live_trace[j]);
        w_live_trace[j].rpm=w_target;w_live_trace[j].command_us=cmd;
        w_live_trace[j].min=INT32_MAX;w_live_trace[j].max=INT32_MIN;
        stable_since=0;outside=0;settled=false;
        if(!u_wait(now()+30000LL))return false;
        while(!w_stop()&&now()<run_end){
            w_end=now()+200000LL;
            bool zero=false,reached=false;
            if(!w_sample(&zero,&reached))return false;
            int64_t t=now();
            if(reached){if(!stable_since)stable_since=t;}
            else stable_since=0;
            if(!settled&&stable_since&&t-stable_since>=500000LL){
                settled=true;++w_live_settled;w_live_trace[j].settled_us=t;
                w_live_mask|=w_target==100?1U:(w_target==250?2U:4U);
                if(w_target==500)w_manual_reached=true;
                if(w_live_steps>1U)++w_live_changes_ok;
            }
            if(!settled&&t-cmd>=7000000LL)return fail("WL_ACQUIRE");
            if(settled){
                outside=reached?0U:outside+1U;
                if(outside>=3U)return fail("WL_TRACKING");
                const unsigned cap=(unsigned)(sizeof w_log/sizeof w_log[0]);
                int32_t speed=w_log[(w_samples-1U)%cap].speed;
                if(w_live_trace[j].samples==UINT32_MAX)return fail("WL_COUNT");
                ++w_live_trace[j].samples;w_live_trace[j].sum+=speed;
                if(speed<w_live_trace[j].min)w_live_trace[j].min=speed;
                if(speed>w_live_trace[j].max)w_live_trace[j].max=speed;
                if(w_stop())break;
                int32_t requested=__atomic_exchange_n(&w_live_request,0,__ATOMIC_ACQ_REL);
                if(w_auto){
                    requested=0;
                    /* Require 0.5s confirmed acquisition plus another 5s
                     * continuously in tolerance. A transient resets the dwell. */
                    if(stable_since&&t-stable_since>=5500000LL&&
                       t-w_live_trace[j].settled_us>=5000000LL&&now()<run_end){
                        if(w_live_steps==4U){w_auto_complete=true;break;}
                        if(w_live_steps>4U)return fail("WL_AUTO_SEQUENCE");
                        requested=auto_targets[w_live_steps];
                    }
                }
                if(requested&&requested!=w_target){
                    if(w_stop()||now()>=run_end)break;
                    w_end=now()+200000LL;
                    if(!w_command(0x000FU,requested))return false;
                    cmd=w_cmd_time[2U];break;
                }
            }
            if(w_stop())break;
            if(!u_wait(now()+40000LL))return false;
        }
        if(w_stop()||w_auto_complete||now()>=run_end)break;
    }
    w_cont_stop_seen=now();w_manual_early_stop=w_stop();w_timeout_stop=!w_manual_early_stop&&!w_auto_complete;
    return true;
}
#ifdef DREG4V_IMAGE
static bool w_velocity_suite(void){
    static const struct {unsigned stage;int32_t rpm;unsigned ms;} segments[]={
        {2,100,1800},{3,0,1800},{4,-100,1800},{5,0,1800},
        {8,50,1300},{9,100,1800},{10,50,3200}
    };
    if(!w_segment(1,0x000F,0,500))return false;
    for(unsigned i=0;i<sizeof segments/sizeof segments[0];++i){
        if(w_stop())break;
        if(!w_segment(segments[i].stage,0x000F,segments[i].rpm,segments[i].ms))return false;
        if(segments[i].rpm&&!w_stop()&&!w_manual_reached)return fail("VELOCITY_NOT_REACHED");
    }
    w_suite_complete=!w_stop();
    return w_segment(11,0x000F,0,1800)&&w_segment(7,2,0,600);
}
#endif

static bool w_run(void){
    if(!u_prepare())return false;
    if(w_manual&&w_stop())return fail("W_STOP_BEFORE_ENABLE");
    w_live=true;w_end=now()+1000000LL;
    /* Enable at zero first. Positive/reverse demand allowed only after
     * verified CW, SW, alarm, measured zero speed and target readback. */
#ifdef DREG4V_IMAGE
    if(w_suite_active){
        if(!w_velocity_suite())return false;
    }else
#endif
    if(w_manual){
        if(!w_segment(1U,0x000FU,0,500U))return false;
        if(!w_stop()){
            if(w_live_changes){if(!w_live_segment())return false;}
            else if(w_continuous){if(!w_continuous_segment())return false;}
            else if(!w_segment(2U,0x000FU,w_manual_rpm(),w_manual_ms()))return false;
        }
        /* No disputed halt command. Use zero-speed demand and a
         * speed-dependent settling budget at verified 100 rpm/s. */
        if(!w_segment(3U,0x000FU,0,w_manual_stop_ms())||!w_segment(7U,2U,0,600U))
            return false;
    }else if(!w_segment(1U,0x000FU,0,500U)||
       !w_segment(2U,0x000FU,30,800U)||
       !w_segment(3U,0x000FU,0,800U)||
       !w_segment(4U,0x000FU,-30,800U)||
       !w_segment(5U,0x000FU,0,800U)||
       !w_segment(6U,0x010FU,0,500U)||
       !w_segment(7U,2U,0,500U))return false;
    /* Do not compare post-motion encoder to the pre-motion cache.
     * Power-off follows this verified disabled/zero register snapshot. */
    w_enabled=false;w_live=false;u_neutral_valid=false;
    if(!u_nmt(CANOPEN_NMT_PRE_OPERATIONAL,U_TO_FINAL,U_FINAL))return false;
    return u_state(3U,u_neutral,0U)&&u_clean();
}
/* W-CAN-01: same eight-register order and SDO deadline as W, but
 * no enable, nonzero velocity, RPDO or SYNC transmission. Warm preparation
 * uses the existing W exact CW0002/zero demand and neutral cache checks.
 * First fault ends the test; no retransmission or automatic recovery. */
static bool k_run(void){
    if(!u_prepare())return false;
    k_stress=true;
    for(unsigned i=0;i<(k_arb?2000U:500U);++i){
        int64_t start=now();
        uint32_t v=0,sw=0,cw=0,alarm=0,target=0,pos=0,cur=0,voltage=0;
        if(!u_read(0x606C,0,2,&v)||!u_read(0x6041,0,2,&sw)||
           !u_read(0x6040,0,2,&cw)||!u_read(0x260E,0,2,&alarm)||
           !u_read(0x60FF,0,4,&target)||!u_read(0x6064,0,4,&pos)||
           !u_read(0x6078,0,2,&cur)||!u_read(0x6079,0,2,&voltage))return false;
        if(w_signed16(v)<-3||w_signed16(v)>3||cw!=2U||
           !w_stationary_status(sw)||alarm||target||raw_diff(pos,u_neutral)>8||
           cur>4000U||voltage*10U<324U*327U||voltage*10U>396U*327U){
            printf("D08_K_STATE,v=%04" PRIX32 ",cw=%04" PRIX32 ",sw=%04" PRIX32 ",alarm=%04" PRIX32 ",target=%08" PRIX32 ",pos=%08" PRIX32 ",current=%" PRIu32 ",voltage=%" PRIu32 "\n",v,cw,sw,alarm,target,pos,cur,voltage);
            return fail("K_STATIONARY_GUARD");
        }
        ++k_groups;int64_t dt=now()-start;if(dt>k_max_group_us)k_max_group_us=dt;
        if(!u_wait(now()+(k_arb?40000LL+(int64_t)(i%17U)*37LL:25000LL)))return false;
    }
    k_stress=false;
    return u_state(3U,u_neutral,0U)&&u_nmt(CANOPEN_NMT_PRE_OPERATIONAL,U_TO_FINAL,U_FINAL)&&u_state(3U,u_neutral,0U)&&u_clean();
}
/* G: mode3 zero-demand watchdog characterization, physical inhibition
 * required even before preparation. No nonzero command, no auto restart.
 * Stop transmitting controller heartbeat only after confirmed zero enable.
 * SDO uploads remain possible for observation; no claim of full bus loss. */
static bool g_run(void){
    if(!u_prepare())return false;
    if(!u_eq(0x1016,1,4,0x007F07D0U))return false;
    w_live=true;w_end=now()+1000000LL;
    if(!w_segment(1U,0x000FU,0,500U))return false;
    if(!w_samples||!u_hb_tx_last||w_log[w_samples-1U].target_read!=0U||
       w_log[w_samples-1U].cw!=0x000FU)return fail("G_ENTRY");
    g_anchor=w_log[w_samples-1U].position;
    if(raw_diff(g_anchor,u_neutral)>8)return fail("G_ENTRY_POSITION");
    g_last_hb=u_hb_tx_last;u_hb_due=0;g_state=5U;g_fault=true;w_live=false;
    int64_t end=g_last_hb+3400000LL;
    if(g_passive){
        /* CAN controller remains enabled to acknowledge received frames.
         * No application TX of any kind in this interval. Independent
         * torque inhibition is mandatory, not inferred from zero demand. */
        D2dTxDiagnostic before=d2d_last_tx();
        g_last_app_tx=before.callback_us;
        g_silent_start=now();unsigned initial_hb=u_hb_count;
        g_silent=true;
        bool observed=u_wait(g_silent_start+3200000LL);
        g_silent_end=now();g_passive_state=g_state;
        g_passive_hb=u_hb_count-initial_hb;
        D2dTxDiagnostic after=d2d_last_tx();
        g_silent=false;
        if(!observed)return false;
        if(after.start_us!=before.start_us||after.callback_us!=before.callback_us||
           u_hb_due)return fail("G_SILENCE_VIOLATION");
        /* Snapshot only after the passive window. A response to the
         * first upload could change the drive's vendor watchdog state;
         * the recorded passive NMT observation remains independent. */
        end=now()+600000LL;
    }
    while(now()+400000LL<end){
        if(!u_read(0x606C,0,2,&g_vel)||!u_read(0x6041,0,2,&g_sw)||
           !u_read(0x6040,0,2,&g_cw)||!u_read(0x260E,0,2,&g_alarm)||
           !u_read(0x60FF,0,4,&g_target)||!u_read(0x6064,0,4,&g_pos))return false;
        int64_t t=now();
        if(g_samples>=sizeof g_log/sizeof g_log[0])return fail("G_TRACE_FULL");
        unsigned i=g_samples++;
        g_log[i].us=t;g_log[i].cw=g_cw;g_log[i].sw=g_sw;
        g_log[i].alarm=g_alarm;g_log[i].vel=g_vel;g_log[i].pos=g_pos;
        g_log[i].target=g_target;g_log[i].state=g_state;
        if(g_alarm==0x20U&&!g_first_alarm)g_first_alarm=t;
        if((g_alarm!=0U&&g_alarm!=0x20U)||g_target||
           w_signed16(g_vel)<-3||w_signed16(g_vel)>3||
           raw_diff(g_pos,g_anchor)>8)return fail("G_STATIONARY_OR_ALARM");
        if(!u_wait(now()+25000LL))return false;
    }
    if(g_passive&&g_passive_state!=4U)return fail("G_PASSIVE_TIMEOUT_NOT_OBSERVED");
    if(!g_first_fault_hb||!g_first_alarm||g_state!=4U||g_alarm!=0x20U)
        return fail("G_TIMEOUT_NOT_OBSERVED");
    if(g_first_fault_hb-g_last_hb<1900000LL||g_first_fault_hb-g_last_hb>2300000LL)
        return fail("G_WATCHDOG_TIMING");
    return u_clean();
}
/* R: gate recovery on exact observed disabled fault baseline. The
 * independent fixture flag is a test input, NOT a hardware sensor.
 * This predicate does not certify torque removal or emergency stopping. */
typedef struct {
    bool fixture_ok,transport_ok,stationary,feedback_fresh,configuration_ok;
    unsigned state;
    uint32_t cw,sw,alarm,target,mode;
} RecoveryEvidence;
static bool r_may_restore(const RecoveryEvidence *e){
    return e->fixture_ok&&e->transport_ok&&e->stationary&&e->feedback_fresh&&
        e->configuration_ok&&e->state==4U&&e->cw==2U&&
        w_stationary_status(e->sw)&&e->alarm==0x20U&&e->target==0U&&e->mode==3U;
}
static void r_case(const char *name,RecoveryEvidence e,bool expected,unsigned *pass,unsigned *failures){
    bool got=r_may_restore(&e);
    bool ok=got==expected;
    if(ok)++*pass;else ++*failures;
    printf("R_CASE,%s,expected=%u,actual=%u,%s\n",name,(unsigned)expected,(unsigned)got,ok?"PASS":"FAIL");
}
static void r_offline_test(void){
    unsigned pass=0,failures=0;
    RecoveryEvidence base={true,true,true,true,true,4U,2U,0x0434U,0x20U,0U,3U},e;
    r_case("DISABLED_KNOWN_FAULT",base,true,&pass,&failures);
    e=base;e.sw=0x0414U;r_case("DISABLED_ALT_STATUS",e,true,&pass,&failures);
    e=base;e.cw=0x000FU;e.sw=0x0437U;r_case("OBSERVED_GP_ENABLED_FAULT",e,false,&pass,&failures);
    e=base;e.cw=0x000FU;r_case("STALE_ENABLED_CONTROLWORD",e,false,&pass,&failures);
    e=base;e.sw=0x0437U;r_case("ENABLE_LIKE_STATUS",e,false,&pass,&failures);
    e=base;e.fixture_ok=false;r_case("NO_INDEPENDENT_INHIBITION",e,false,&pass,&failures);
    e=base;e.transport_ok=false;r_case("CAN_TRANSPORT_FAULT",e,false,&pass,&failures);
    e=base;e.stationary=false;r_case("MOVEMENT",e,false,&pass,&failures);
    e=base;e.feedback_fresh=false;r_case("STALE_FEEDBACK",e,false,&pass,&failures);
    e=base;e.configuration_ok=false;r_case("UNVERIFIED_CONFIGURATION",e,false,&pass,&failures);
    e=base;e.state=5U;r_case("UNEXPECTED_NMT_STATE",e,false,&pass,&failures);
    e=base;e.alarm=0U;r_case("ALARM_ALREADY_CLEARED",e,false,&pass,&failures);
    e=base;e.alarm=0x40U;r_case("UNKNOWN_ALARM",e,false,&pass,&failures);
    e=base;e.target=100U;r_case("NONZERO_DEMAND",e,false,&pass,&failures);
    e=base;e.mode=7U;r_case("WRONG_MODE",e,false,&pass,&failures);
    printf("D08_R_END,%s,pass=%u,fail=%u,physical_can_tx=0\n",failures?"FAIL":"PASS",pass,failures);
}
/* Hardware candidate is deliberately excluded from ordinary bench builds.
 * Requires a separately reviewed, independently inhibited fixture.
 * Never run this candidate with only a power-supply plug as a stop.
 * No enable after fault recovery, no nonzero command, no reset/retry. */
#if defined(D08_REVIEWED_RECOVERY_FIXTURE) && D08_REVIEWED_RECOVERY_FIXTURE == 1
static bool r_hardware_run(void){
    /* Reproduce the exact G-P fault with verified zero demand under
     * independent torque inhibition, then attempt the one disable SDO. */
    g_passive=true;
    if(!g_run())return false;
    if(g_state!=4U||g_cw!=0x000FU||g_sw!=0x0437U||g_alarm!=0x20U||
       g_target||w_signed16(g_vel)<-3||w_signed16(g_vel)>3||
       raw_diff(g_pos,g_anchor)>8||!u_clean()||!u_fresh())return fail("R_FAULT_ENTRY");
    if(!u_eq(0x6060,0,1,3U)||!u_eq(0x6040,0,2,0x000FU)||
       !u_eq(0x6041,0,2,0x0437U)||!u_eq(0x260E,0,2,0x20U)||
       !u_eq(0x60FF,0,4,0U)||!u_eq(0x1016,1,4,0x007F07D0U)||
       !u_eq(0x261C,0,2,0U)||!w_stationary_sample(&g_pos,&g_vel))return false;
    if(g_state!=4U||u_hb_due||!u_clean()||!u_fresh())return fail("R_ENTRY_CHANGED");
    r_disable_authorized=true;
    uint32_t disable=2U;
    r_disable_ack=u_sdo(0x6040,0,2,&disable,true);
    r_disable_authorized=false;
    if(!r_disable_ack)return fail("R_DISABLE_ACK");
    /* Before recovery, read the same complete W entry profile three
     * times. No heartbeat TX until the disable and alarm are confirmed. */
    for(unsigned i=0;i<3U;++i){
        if(!w_entry_snapshot(0x20U)||!u_eq(0x261C,0,2,0U))return false;
        RecoveryEvidence e={true,u_clean(),true,u_fresh(),true,g_state,
            w_entry_cw,w_entry_sw,0x20U,0U,w_entry_mode};
        if(!r_may_restore(&e))return fail("R_RECOVERY_GATE");
        if(i<2U&&!u_wait(now()+100000LL))return false;
    }
    /* Existing W recovery verifies disabled/zero state before and after
     * restoring heartbeat, then selects PRE-OP. It does NOT enable. */
    g_fault=false;u_phase=U_COLD;u_cold_state=4U;u_transition=false;
    if(!w_entry())return false;
    if(u_phase!=U_PREOP||!u_state(3U,w_entry_cache,0U)||
       !u_eq(0x261C,0,2,0U)||!u_clean())return fail("R_FINAL_STATE");
    return true;
}
static void r_hardware_test(void){
    w_mode=true;
    if(!d2d_bus_init()){printf("D08_R_HW_END,STOPPED,reason=INIT\n");return;}
    bool ok=u_clean()&&r_hardware_run();
    u_hb_due=0;
    bool info=d2d_info(&u_bus),quiet=d2d_bus_quiet();
    if(!info||!quiet||u_bus.tec||u_bus.rec||u_bus.errors||u_bus.drops)ok=false;
    printf("D08_R_HW_END,%s,disable_attempted=%u,disable_ack=%u,phase=%u,reason=%s\n",
       ok?"RECOVERED_DISABLED_REGISTER_ONLY":"STOPPED",(unsigned)r_disable_attempted,(unsigned)r_disable_ack,u_phase,reason);
    printf("Maintain independent torque inhibition and switch off motor power. No restart or motion authorization. Heartbeat cessation after exit may relatch alarm.\n");
}
#endif

static void g_test(void){
    w_mode=true;
    if(!d2d_bus_init()){printf("D08_G_END,STOPPED,reason=INIT\n");return;}
    bool ok=u_clean()&&g_run();
    u_hb_due=0;
    bool info=d2d_info(&u_bus),quiet=d2d_bus_quiet();
    if(!info||!quiet||u_bus.tec||u_bus.rec||u_bus.errors||u_bus.drops)ok=false;
    printf("D08_G_END,%s,samples=%u,commands=%u,hb=%u,state=%02X,reason=%s\n",
       ok?"WATCHDOG_REGISTER_ONLY":"STOPPED",g_samples,w_commands,u_hb_tx,g_state,reason);
    printf("Switch off motor power using independent cutoff. No heartbeat restoration or restart.\n");
    printf("D08_G_PASSIVE,active=%u,start_us=%" PRId64 ",end_us=%" PRId64 ",last_app_tx_us=%" PRId64 ",state=%02X,hb_rx=%u\n",
       (unsigned)g_passive,g_silent_start,g_silent_end,g_last_app_tx,g_passive_state,g_passive_hb);
    printf("D08_G_TIMING,last_hb_us=%" PRId64 ",fault_hb_us=%" PRId64 ",alarm_sample_us=%" PRId64 ",fault_hb_delay_us=%" PRId64 "\n",
       g_last_hb,g_first_fault_hb,g_first_alarm,g_first_fault_hb?g_first_fault_hb-g_last_hb:0);
    printf("D08_G_FINAL,cw=%04" PRIX32 ",sw=%04" PRIX32 ",alarm=%04" PRIX32 ",vel=%04" PRIX32 ",target=%08" PRIX32 ",pos=%08" PRIX32 ",tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,index=%04X\n",
       g_cw,g_sw,g_alarm,g_vel,g_target,g_pos,(unsigned)u_bus.tec,(unsigned)u_bus.rec,(unsigned)u_bus.errors,(unsigned)u_bus.drops,(unsigned)quiet,(unsigned)failed_index);
    printf("G_SAMPLE,t_us,state,cw,sw,alarm,vel_raw,pos_raw,target_raw\n");
    for(unsigned i=0;i<g_samples;++i){
        printf("G_SAMPLE,%" PRId64 ",%02X,%04" PRIX32 ",%04" PRIX32 ",%04" PRIX32 ",%04" PRIX32 ",%08" PRIX32 ",%08" PRIX32 "\n",
           g_log[i].us,g_log[i].state,g_log[i].cw,g_log[i].sw,g_log[i].alarm,g_log[i].vel,g_log[i].pos,g_log[i].target);
    }
    printf("Register-level watchdog evidence only, not physical stopping or torque removal.\n");
}

/* A: cold disabled read-only position interface audit. No recovery,
 * NMT, heartbeat producer, SYNC, RPDO or SDO download on this path.
 * Raw values are not an independently calibrated motion envelope. */
static bool a_position_run(void){
    int64_t end=now()+4000000LL;
    while(now()<end&&u_hb_count<3U){
        if(!u_drain()||!u_clean())return false;
        if(u_hb_count<3U)(void)d2d_wait(end);
    }
    if(u_hb_count<3U||!u_fresh()||(u_cold_state!=5U&&u_cold_state!=0x7FU))
        return fail("A_COLD_HEARTBEAT");
    uint32_t cw=0,sw=0,alarm=0,mode=0,cache=0,profile=0,accel=0,num=0,den=0,vel=0,pos=0;
    if(!u_eq(0x2615,0,2,NODE)||!u_read(0x6040,0,2,&cw)||
       !u_read(0x6041,0,2,&sw)||!u_read(0x260E,0,2,&alarm)||
       !u_read(0x6060,0,1,&mode))return false;
    printf("D08_A_ENTRY,state=%02X,cw=%04" PRIX32 ",sw=%04" PRIX32 ",alarm=%04" PRIX32 ",mode=%" PRIu32 "\n",(unsigned)u_cold_state,cw,sw,alarm,mode);
    if(cw!=2U||!w_stationary_status(sw)||alarm||mode!=1U)
        return fail("A_COLD_DISABLED_REQUIRED");
    if(!u_read(0x607A,0,4,&cache)||!u_read(0x6081,0,4,&profile)||
       !u_read(0x6083,0,4,&accel)||!u_read(0x260A,0,2,&num)||
       !u_read(0x260B,0,2,&den)||!u_eq(0x60FF,0,4,0U)||
       !w_stationary_sample(&pos,&vel))return false;
    int32_t signed_pos=0,signed_cache=0;memcpy(&signed_pos,&pos,4);memcpy(&signed_cache,&cache,4);
    printf("D08_A_POSITION,mode=%" PRIu32 ",cw=%04" PRIX32 ",sw=%04" PRIX32 ",alarm=%04" PRIX32 ",target_raw=%" PRId32 ",actual_raw=%" PRId32 ",profile_raw=%" PRIu32 ",accel_raw=%" PRIu32 ",gear_num=%" PRIu32 ",gear_den=%" PRIu32 "\n",
       mode,cw,sw,alarm,signed_cache,signed_pos,profile,accel,num,den);
    u_neutral=pos;u_neutral_valid=true;
    static const struct {uint16_t idx;uint8_t sub,width;uint32_t expected;bool compare;} checks[]={
        {0x1400,1,4,0x200U+NODE,true},{0x1400,2,1,0,false},
        {0x1600,0,1,3,true},{0x1600,1,4,0x60400010U,true},
        {0x1600,2,4,0x60600008U,true},{0x1600,3,4,0x607A0020U,true},
        {0x1401,1,4,0x300U+NODE,true},{0x1401,2,1,0,false},
        {0x1601,0,1,2,true},{0x1601,1,4,0x607A0020U,true},
        {0x1601,2,4,0x60810020U,true},
        {0x1800,1,4,0x180U+NODE,true},{0x1800,2,1,0,false},
        {0x1A00,0,1,2,true},{0x1A00,1,4,0x60640020U,true},
        {0x1A00,2,4,0x60410010U,true},
        {0x1403,1,4,0x500U+NODE,true},{0x1403,2,1,0,false},
        {0x1603,0,1,1,true},{0x1603,1,4,0x607A0020U,true},
        {0x1803,1,4,0x480U+NODE,true},{0x1803,2,1,0,false},
        {0x1A03,0,1,2,true},{0x1A03,1,4,0x60640020U,true},
        {0x1A03,2,4,0x60410010U,true}
    };
    unsigned matched=0,mismatched=0,observed=0;
    for(unsigned i=0;i<sizeof checks/sizeof checks[0];++i){
        uint32_t v=0;
        if(!u_read(checks[i].idx,checks[i].sub,checks[i].width,&v))return false;
        bool equal=v==checks[i].expected;
        printf("A_MAP,%04X,%02X,%u,%08" PRIX32 ",%08" PRIX32 ",%s\n",
            (unsigned)checks[i].idx,(unsigned)checks[i].sub,(unsigned)checks[i].width,v,checks[i].expected,
            !checks[i].compare?"OBSERVED":equal?"MATCH":"MISMATCH");
        if(!checks[i].compare)++observed;
        else if(equal)++matched;
        else ++mismatched;
    }
    printf("D08_A_MAP_SUMMARY,matched=%u,mismatched=%u,observed=%u\n",matched,mismatched,observed);
    if(!u_eq(0x6040,0,2,2U)||!u_eq(0x6041,0,2,sw)||
       !u_eq(0x260E,0,2,0U)||!u_eq(0x6060,0,1,1U)||
       !u_eq(0x607A,0,4,cache)||!u_eq(0x60FF,0,4,0U)||
       !w_stationary_sample(&pos,&vel))return false;
    return !mismatched||fail("A_MAPPING_MISMATCH");
}
static void a_position_test(void){
    a_position_readonly=true;
    if(!d2d_bus_init()){printf("D08_A_END,STOPPED,reason=INIT\n");return;}
    bool ok=u_clean()&&a_position_run();
    bool info=d2d_info(&u_bus),quiet=d2d_bus_quiet();
    if(!info||!quiet||u_bus.tec||u_bus.rec||u_bus.errors||u_bus.drops)ok=false;
    printf("D08_A_END,%s,config_writes=%u,hb_tx=%u,rpdo=%u,sync=%u,tec=%u,rec=%u,errors=%u,drops=%u,index=%04X,bad_value=%08" PRIX32 ",reason=%s\n",
       ok?"POSITION_MAPPING_READ_ONLY":"STOPPED",u_config,u_hb_tx,u_rpdo,u_sync,(unsigned)u_bus.tec,(unsigned)u_bus.rec,(unsigned)u_bus.errors,(unsigned)u_bus.drops,(unsigned)failed_index,bad_value,reason);
    printf("D08_A_RX,state=%02X,hb=%u,sw=%04X,bad_id=%03X,bad_dlc=%u,data=",(unsigned)u_cold_state,u_hb_count,(unsigned)u_last_sw,(unsigned)bad_id,(unsigned)bad_dlc);
    for(unsigned i=0;i<bad_dlc&&i<8U;++i)printf("%02X",(unsigned)bad_data[i]);
    putchar('\n');
#ifdef DREG2R_IMAGE
    printf("Maintain independent inhibition. Follow the host commissioning or shutdown checkpoint.\n");
#else
    printf("No movement or enable authorized. Switch off motor supply safely after the read-only capture.\n");
#endif
}

/* D08-AP: disabled, independently torque-inhibited register-level
 * RPDO1/RPDO2 acceptance. Manual sections 8.2 and 10.1. No position
 * enable/trigger, SYNC, NMT or SDO downloads. Heartbeat only after full disabled entry gate.
 * Separate from D08-A, whose application TX remains SDO uploads only. */
static bool ap_state(uint32_t target,uint32_t profile){
    uint32_t sw=0,pos=0,vel=0;
    return u_eq(0x6040,0,2,2U)&&u_read(0x6041,0,2,&sw)&&
        w_stationary_status(sw)&&u_eq(0x260E,0,2,0U)&&
        u_eq(0x6060,0,1,1U)&&u_eq(0x607A,0,4,target)&&
        u_eq(0x6081,0,4,profile)&&u_eq(0x60FF,0,4,0U)&&
        w_stationary_sample(&pos,&vel)&&raw_diff(pos,u_neutral)<=8;
}
static bool ap_run(void){
    if(!a_position_run()||u_cold_state!=5U||
       !u_eq(0x1400,2,1,255U)||!u_eq(0x1401,2,1,255U)||
       !u_eq(0x1801,1,4,0x280U+NODE)||!u_eq(0x1A01,0,1,2U)||
       !u_eq(0x1A01,1,4,0x60640020U)||!u_eq(0x1A01,2,4,0x60410010U))
        return fail("AP_ENTRY");
    uint32_t original=0,raw=0,vel=0,voltage=0;
    if(!u_read(0x607A,0,4,&original)||!u_read(0x6079,0,2,&voltage)||
       voltage*10U<324U*327U||voltage*10U>396U*327U||
       !u_eq(0x6083,0,4,100U)||!u_eq(0x261C,0,2,0U)||
       !w_stationary_sample(&raw,&vel)||raw_diff(raw,u_neutral)>8||
       !ap_state(original,1500U)||original==raw||
       !u_eq(0x1016,0,1,1U)||!u_eq(0x1016,1,4,0x007F07D0U)||
       !u_drain()||!u_fresh()||!u_clean()||u_cold_state!=5U)
        return fail("AP_BASELINE");
    /* No recovery from 04 or an enabled state. Heartbeat permitted only
     * after the full disabled, operational, alarm-free entry gate. */
    ap_heartbeat_authorized=true;u_hb_due=now();
    if(!u_service(now()+2000LL)||!ap_state(original,1500U))return fail("AP_HB_ENTRY");
    /* Fresh actual position only; controlword stays 0002, mode stays 1.
     * Never send a non-neutral target or an execution bit. */
    CanFrame one={.id=0x200U+NODE,.dlc=7U,
        .data={2U,0U,1U,(uint8_t)raw,(uint8_t)(raw>>8),
            (uint8_t)(raw>>16),(uint8_t)(raw>>24)}};
    int64_t done=0;
    if(!u_drain()||!u_fresh()||!u_clean()||
       !d2d_send(&one,now()+8000LL,&done))return fail("AP_RPDO1_TX");
    ++u_rpdo;
    if(!ap_state(raw,1500U))return fail("AP_RPDO1_READBACK");
    printf("D08_AP_RPDO1,PASS_REGISTER_ONLY,id=%03X,dlc=7,cw=0002,mode=1,target=%08" PRIX32 "\n",
        (unsigned)one.id,raw);
    /* Change only the profile speed downward; neutral cache unchanged. */
    CanFrame two={.id=0x300U+NODE,.dlc=8U,
        .data={(uint8_t)raw,(uint8_t)(raw>>8),(uint8_t)(raw>>16),
            (uint8_t)(raw>>24),100U,0U,0U,0U}};
    if(!u_drain()||!u_fresh()||!u_clean()||
       !d2d_send(&two,now()+8000LL,&done))return fail("AP_RPDO2_TX");
    ++u_rpdo;
    if(!ap_state(raw,100U))return fail("AP_RPDO2_READBACK");
    printf("D08_AP_RPDO2,PASS_REGISTER_ONLY,id=%03X,dlc=8,target=%08" PRIX32 ",profile=100\n",
        (unsigned)two.id,raw);
    ap_target=raw;
    return u_wait(now()+200000LL)&&ap_state(raw,100U);
}
/* Keep the same disabled session alive through repeated idle status
 * checks. Automatic, bounded, no additional PDOs or target writes.
 * No heartbeat restoration after a fault, no enable path. */
static bool ap_idle(void){
    int64_t start=now();
    for(unsigned i=1;i<=20U;++i){
        if(!u_wait(start+(int64_t)i*1000000LL)||
           !ap_state(ap_target,100U))return fail("AP_IDLE_STATE");
        ++ap_idle_checks;
    }
    return u_clean()&&u_fresh();
}
static void ap_test(void){
    a_position_readonly=true;position_pdo_probe=true;
    if(!d2d_bus_init()){printf("D08_AP_END,FAIL,reason=INIT\n");return;}
    bool ok=u_clean()&&ap_run()&&ap_idle();
    u_hb_due=0;ap_heartbeat_authorized=false;
    bool info=d2d_info(&u_bus),quiet=d2d_bus_quiet();
    if(!info||!quiet||u_bus.tec||u_bus.rec||u_bus.errors||u_bus.drops||
       u_rpdo!=2U||u_config||!u_hb_tx||u_hb_gap>102000LL||u_sync||
       ap_idle_checks!=20U)ok=false;
    printf("D08_AP_IDLE,checks=%u,expected=20,hb_tx=%u,hb_max_gap_us=%" PRId64 "\n",
        ap_idle_checks,u_hb_tx,u_hb_gap);
    printf("D08_AP_END,%s,rpdo=%u,tpdo2_observed=%u,sdo_writes=%u,hb_tx=%u,sync=%u,tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,reason=%s\n",
        ok?"PASS_REGISTER_ONLY":"STOPPED",u_rpdo,position_pdo2_rx,u_config,u_hb_tx,u_sync,
        (unsigned)u_bus.tec,(unsigned)u_bus.rec,(unsigned)u_bus.errors,(unsigned)u_bus.drops,(unsigned)quiet,reason);
    printf("D08_AP_RX,state=%02X,hb_rx=%u,bad_id=%03X,bad_dlc=%u,data=",
        (unsigned)u_cold_state,u_hb_count,(unsigned)bad_id,(unsigned)bad_dlc);
    for(unsigned i=0;i<bad_dlc&&i<8U;++i)printf("%02X",bad_data[i]);
    putchar('\n');
    printf("Session finished: heartbeat stopped. Switch off motor power safely. No enable or movement authorized; cache/profile may have changed. No automatic restore or restart.\n");
}

/* D08-AS: changed RPDO4 cache markers, independently torque-inhibited.
 * Mode7/CW0002 throughout the PDO phase. No controlword/enable writes.
 * Manual 8.5/10.3 distinguishes execution from visible cache; classify
 * before/after cache separately, never claim physical synchronization. */
static bool as_entry(uint32_t alarm,uint32_t *cache,uint32_t *profile,uint32_t *period){
    uint32_t sw=0,pos=0,vel=0,v=0,current=0,type=0,mode=0,sync=0;
    if(!u_eq(0x2615,0,2,NODE)||!u_eq(0x6040,0,2,2U)||
       !u_read(0x6041,0,2,&sw)||!(w_stationary_status(sw)||(at_probe&&sw==0x0014U))||
       !u_eq(0x260E,0,2,alarm)||!u_read(0x6060,0,1,&mode)||
       !u_read(0x607A,0,4,cache)||!u_read(0x6081,0,4,profile)||
       !u_read(0x1017,0,2,period)||!u_read(0x1403,2,1,&type)||
       !u_eq(0x6083,0,4,100U)||!u_eq(0x60FF,0,4,0U)||
       !u_eq(0x261D,0,2,7003U)||!u_read(0x261C,0,2,&sync)||
       !u_eq(0x1016,0,1,1U)||!u_eq(0x1016,1,4,0x007F07D0U)||
       !u_read(0x6079,0,2,&v)||!u_read(0x6078,0,2,&current)||
       !w_stationary_sample(&pos,&vel))
        return fail("AS_ENTRY_READ");
    const int64_t gap=raw_diff(*cache,pos);
    printf("D08_AS_ENTRY,state=%02X,cw=0002,sw=%04" PRIX32 ",alarm=%04" PRIX32 ",mode=%" PRIu32 ",sync_control=%" PRIu32 ",cache=%08" PRIX32 ",actual=%08" PRIX32 ",cache_gap=%" PRId64 ",profile=%" PRIu32 ",period=%" PRIu32 ",type=%" PRIu32 ",voltage_raw=%" PRIu32 ",current_raw=%" PRIu32 ",velocity_raw=%04" PRIX32 "\n",
        (unsigned)u_cold_state,sw,alarm,mode,sync,*cache,pos,gap,*profile,*period,type,v,current,vel);
    if(!((mode==1U&&sync==0U)||(at_probe&&mode==7U&&sync<=1U&&*profile==0U&&type==1U&&gap<=8)||
         (ar_probe&&mode==3U&&sync==0U&&*profile==0U&&type==1U&&gap<=8)))
        return fail("AS_PROFILE_MODE_SYNC");
    as_entry_mode=mode;as_entry_sync=sync;
    /* AP ended at profile100; actual warm NMT04 snapshot retained
     * neutral cache but reported profile0. Admit zero only with the
     * already checked disabled mode1 snapshot and near-neutral cache.
     * Recheck the same profile after heartbeat recovery. */
    if(*profile!=100U&&*profile!=1500U&&
       !(*profile==0U&&gap<=8)){bad_value=*profile;return fail("AS_PROFILE_SPEED");}
    if(*period!=100U&&*period!=1000U){bad_value=*period;return fail("AS_PROFILE_HEARTBEAT");}
    if(type!=1U&&type!=255U){bad_value=type;return fail("AS_PROFILE_RPDO4_TYPE");}
    if(v*10U<324U*327U||v*10U>396U*327U){bad_value=v;return fail("AS_PROFILE_VOLTAGE");}
    if(current>4000U){bad_value=current;return fail("AS_PROFILE_CURRENT");}
    if(gap>8&&!(alarm==0U&&*cache==0U)){bad_value=*cache;return fail("AS_PROFILE_CACHE_GAP");}
    if(!u_neutral_valid){u_neutral=pos;u_neutral_valid=true;}
    return true;
}
static bool as_prepare(void){
    uint32_t cache=0,profile=0,period=0;
    int64_t end=now()+4000000LL;
    while(now()<end&&u_hb_count<3U){
        if(!u_drain()||!u_clean())return false;
        if(u_hb_count<3U)(void)d2d_wait(end);
    }
    if(u_hb_count<3U||!u_fresh()||!u_clean())return fail("AS_ENTRY_HB");
    uint32_t alarm=u_cold_state==4U?0x20U:0U;
    if(!as_entry(alarm,&cache,&profile,&period))return false;
    if(period==100U)u_fresh_limit=350000LL;
    const uint32_t entry_mode=as_entry_mode,entry_sync=as_entry_sync;
    /* Only the exact disabled AP-like snapshot may resume a known
     * heartbeat timeout. Never restore heartbeat to an enabled drive. */
    if(alarm){
        w_recovering=true;
        u_hb_due=now();
        if(!u_service(now()+2000LL))return false;
        int64_t limit=now()+1500000LL;
        while(now()<limit&&u_cold_state==4U){
            if(!u_drain()||!u_fresh()||!u_clean()||!u_service(limit))return false;
            if(u_cold_state==4U)(void)d2d_wait(u_hb_due<limit?u_hb_due:limit);
        }
        if(u_cold_state==4U)return fail("AS_HB_RECOVERY_TIMEOUT");
        w_recovering=false;
        uint32_t ca=0,pr=0,pe=0;
        if(!as_entry(0U,&ca,&pr,&pe)||ca!=cache||pr!=profile||pe!=period||as_entry_mode!=entry_mode||as_entry_sync>entry_sync)
            return fail("AS_RECOVERY_CHANGED");
    }else{
        u_hb_due=now();
        if(!u_service(now()+2000LL)||!as_entry(0U,&cache,&profile,&period))
            return fail("AS_HB_ENTRY");
    }
    if(u_cold_state==0x7FU){u_phase=U_PREOP;u_transition=true;}
    else if(u_cold_state==5U){
        if(!u_nmt(CANOPEN_NMT_PRE_OPERATIONAL,U_TO_PREOP,U_PREOP))return false;
    }else return fail("AS_ENTRY_NMT");
    static const struct {uint16_t idx;uint8_t sub,width;uint32_t value;} checks[]={
        {0x1005,0,4,0x80U},{0x1403,1,4,0x500U+NODE},
        {0x1603,0,1,1U},{0x1603,1,4,0x607A0020U},
        {0x1803,1,4,0x480U+NODE},{0x1803,2,1,255U},
        {0x1A03,0,1,2U},{0x1A03,1,4,0x60640020U},
        {0x1A03,2,4,0x60410010U}
    };
    for(unsigned i=0;i<sizeof checks/sizeof checks[0];++i)
        if(!u_eq(checks[i].idx,checks[i].sub,checks[i].width,checks[i].value))return false;
    /* Existing U write allowlist and readback. No CW write or enable.
     * Torque inhibition required through every stage. */
    if(!u_state(as_entry_mode,cache,profile)||!u_write(0x6081,0,4,0U)||
       !u_write(0x6060,0,1,7U)||!u_write(0x1017,0,2,100U)||
       !u_wait(now()+1200000LL))return false;
    u_fresh_limit=350000LL;
    if(!u_fresh()||!u_write(0x1403,2,1,1U)||
       !u_state(7U,cache,0U)||!u_write(0x607A,0,4,u_neutral)||
       !u_state(7U,u_neutral,0U)||!u_eq(0x1403,2,1,1U)||
       !u_eq(0x1017,0,2,100U))return false;
    return u_nmt(CANOPEN_NMT_START,U_TO_OP,U_OP)&&u_state(7U,u_neutral,0U);
}
static bool as_marker(uint32_t target,uint32_t old,unsigned step){
    CanFrame f={0};int32_t signed_target=0;memcpy(&signed_target,&target,4);
    if(step>=2U||u_phase!=U_OP||!u_neutral_valid||
       raw_diff(target,u_neutral)>16||!u_state(7U,old,0U)||
       !u_drain()||!u_fresh()||!u_clean()||
       !avatar_m_build_rpdo4(NODE,signed_target,&f))return fail("AS_MARKER_GUARD");
    int64_t deadline=now()+8000LL;
    u_pending=true;u_reply=false;
    if(!d2d_send(&f,deadline,&u_rpdo_done))return fail("AS_RPDO_TX");
    ++u_rpdo;
    while(now()<deadline&&!u_reply){
        if(!u_drain())return false;
        if(!u_reply)(void)d2d_wait(deadline);
    }
    if(!u_reply||u_reply_time>=deadline||now()>=deadline||!u_drain())
        return fail("AS_TPDO_MISSING");
    u_pending=false;
    as_sent[step]=target;
    /* Observe cache while deliberately withholding SYNC. A cache may
     * expose staged data before execution; neither value proves motion. */
    uint32_t before=0,after=0;
    if(!u_wait(now()+20000LL)||!u_read(0x607A,0,4,&before))return false;
    as_before[step]=before;
    if((before!=old&&before!=target)||!u_state(7U,before,0U))
        return fail("AS_BEFORE_SYNC");
    /* No SYNC if a fresh correlated TPDO4 or any guard failed. */
    int64_t done=0;avatar_m_build_sync(&f);
    if(!u_drain()||!u_fresh()||!u_clean()||!d2d_send(&f,now()+8000LL,&done))
        return fail("AS_SYNC_TX");
    ++u_sync;
    if(!u_wait(now()+10000LL)||!u_read(0x607A,0,4,&after))return false;
    as_after[step]=after;
    if(after!=target||!u_state(7U,target,0U))return fail("AS_AFTER_SYNC");
    ++as_steps;
    return true;
}
static void as_test(void){
    as_probe=true;
    if(!d2d_bus_init()){printf("D08_AS_END,STOPPED,reason=INIT\n");return;}
    bool ok=u_clean()&&as_prepare();
    int32_t anchor=0;memcpy(&anchor,&u_neutral,4);
    if(ok&&anchor>INT32_MAX-16)ok=fail("AS_RAW_OVERFLOW");
    uint32_t marker=ok?(uint32_t)(anchor+16):0U;
    if(ok)ok=as_marker(marker,u_neutral,0U)&&as_marker(u_neutral,marker,1U);
    if(ok)ok=u_read(0x261C,0,2,&as_sync_control)&&
        u_nmt(CANOPEN_NMT_PRE_OPERATIONAL,U_TO_FINAL,U_FINAL)&&u_state(7U,u_neutral,0U);
    u_hb_due=0;
    bool info=d2d_info(&u_bus),quiet=d2d_bus_quiet();
    if(!info||!quiet||u_bus.tec||u_bus.rec||u_bus.errors||u_bus.drops||
       as_steps!=2U||u_rpdo!=2U||u_tpdo!=2U||u_sync!=2U||
       u_config!=5U||!u_hb_tx||u_hb_gap>102000LL||u_phase!=U_FINAL)ok=false;
    for(unsigned i=0;i<as_steps;++i)
        printf("D08_AS_STEP,%u,target=%08" PRIX32 ",before_sync=%08" PRIX32 ",after_sync=%08" PRIX32 "\n",
            i+1U,as_sent[i],as_before[i],as_after[i]);
    printf("D08_AS_END,%s,steps=%u,rpdo=%u,tpdo=%u,sync=%u,config=%u,neutral=%08" PRIX32 ",sync_control=%" PRIu32 ",phase=%u,hb=%u,hb_max_gap_us=%" PRId64 ",tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,reason=%s\n",
        ok?"PASS_CACHE_ONLY":"STOPPED",as_steps,u_rpdo,u_tpdo,u_sync,u_config,u_neutral,as_sync_control,u_phase,u_hb_tx,u_hb_gap,
        (unsigned)u_bus.tec,(unsigned)u_bus.rec,(unsigned)u_bus.errors,(unsigned)u_bus.drops,(unsigned)quiet,reason);
    printf("D08_AS_RX,state=%02X,last_index=%04X,bad_value=%08" PRIX32 ",bad_id=%03X,bad_dlc=%u,data=",
        (unsigned)u_cold_state,(unsigned)failed_index,bad_value,(unsigned)bad_id,(unsigned)bad_dlc);
    for(unsigned i=0;i<bad_dlc&&i<8U;++i)printf("%02X",bad_data[i]);
    putchar('\n');
    printf("Session ended; maintain independent torque inhibition and safely switch off motor supply. On fault, target may be staged or retained; no additional SYNC or restart. Physical motion not qualified.\n");
}

/* AT: reuse AS guarded initialization and original U 2ms cycle order.
 * No in-cycle SDO or prints. All 5000 targets differ from preceding
 * target, bounded +1..+16 raw counts, not a calibrated motion profile.
 * One final non-neutral readback then separate neutral restoration. */
static bool at_run(void){
    if(!as_prepare())return false;
    int32_t anchor=0;memcpy(&anchor,&u_neutral,4);
    if(anchor>INT32_MAX-16)return fail("AT_RAW_OVERFLOW");
    if(!u_rpdo_once(now()+2000LL)||!u_state(7U,u_neutral,0U))
        return fail("AT_PRIME");
    u_prime=1U;
    at_last_target=u_neutral;
    int64_t release=now()+2000LL;
    for(unsigned i=0;i<AT_CYCLES;++i,release+=2000LL){
        while(now()<release){
            if(!u_drain()||!u_fresh())return false;
            if(now()<release)(void)d2d_wait(release);
        }
        int64_t start=now(),deadline=release+2000LL;
        if(start-release>250LL||start>=deadline)return fail("AT_RELEASE_DEADLINE");
        if(start-release>u_release_max)u_release_max=start-release;
        uint32_t target=(uint32_t)(anchor+1+(int32_t)(i%16U));
        if(target==at_last_target||!u_service(deadline)||!u_rpdo_target(target,deadline))
            return fail("AT_TARGET_OR_FEEDBACK");
        int64_t lag=u_reply_time-u_rpdo_done;
        u_latency_sum+=lag;++u_latency_n;if(lag>u_latency_max)u_latency_max=lag;
        if(!u_drain()||!u_fresh()||!u_clean()||now()>=deadline)
            return fail("AT_PRE_SYNC_GUARD");
        CanFrame f={0};int64_t done=0;avatar_m_build_sync(&f);
        if(!d2d_send(&f,deadline,&done))return fail("AT_SYNC_TX");
        if(done>=deadline||now()>=deadline)return fail("AT_SYNC_DEADLINE");
        ++u_sync;++u_completed;++at_changes;at_last_target=target;
        int64_t elapsed=done-release;if(elapsed>u_cycle_max)u_cycle_max=elapsed;
    }
    if(!u_read(0x607A,0,4,&at_cache_readback)||at_cache_readback!=at_last_target||
       !u_state(7U,at_last_target,0U))return fail("AT_FINAL_CACHE");
    if(!as_marker(u_neutral,at_last_target,0U)||!u_read(0x261C,0,2,&as_sync_control)||
       as_sync_control!=1U||!u_nmt(CANOPEN_NMT_PRE_OPERATIONAL,U_TO_FINAL,U_FINAL)||
       !u_state(7U,u_neutral,0U))return fail("AT_NEUTRAL_RESTORE");
    return u_clean();
}
static void at_test(void){
    as_probe=true;at_probe=true;
    if(!d2d_bus_init()){printf("D08_AT_END,STOPPED,reason=INIT\n");return;}
    bool ok=u_clean()&&at_run();
    u_hb_due=0;
    bool info=d2d_info(&u_bus),quiet=d2d_bus_quiet();
    if(!info||!quiet||u_bus.tec||u_bus.rec||u_bus.errors||u_bus.drops||
       u_completed!=AT_CYCLES||at_changes!=AT_CYCLES||
       u_rpdo!=AT_CYCLES+2U||u_tpdo!=AT_CYCLES+2U||u_sync!=AT_CYCLES+1U||
       u_config!=5U||u_prime!=1U||as_steps!=1U||u_phase!=U_FINAL||
       u_hb_gap>102000LL||u_hb_tx<100U)ok=false;
    printf("D08_AT_TIMING,release_max_us=%" PRId64 ",cycle_max_us=%" PRId64 ",feedback_mean_us=%.2f,feedback_max_us=%" PRId64 ",hb_max_gap_us=%" PRId64 "\n",
        u_release_max,u_cycle_max,u_latency_n?(double)u_latency_sum/u_latency_n:0.0,u_latency_max,u_hb_gap);
    printf("D08_AT_CACHE,neutral=%08" PRIX32 ",last_target=%08" PRIX32 ",readback=%08" PRIX32 ",restore_before=%08" PRIX32 ",restore_after=%08" PRIX32 ",sync_control=%" PRIu32 "\n",
        u_neutral,at_last_target,at_cache_readback,as_before[0],as_after[0],as_sync_control);
    printf("D08_AT_END,%s,completed=%u,expected=%u,changes=%u,rpdo=%u,tpdo=%u,sync=%u,config=%u,phase=%u,hb=%u,tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,reason=%s\n",
        ok?"PASS_STREAM_CACHE_ONLY":"STOPPED",u_completed,AT_CYCLES,at_changes,u_rpdo,u_tpdo,u_sync,u_config,u_phase,u_hb_tx,
        (unsigned)u_bus.tec,(unsigned)u_bus.rec,(unsigned)u_bus.errors,(unsigned)u_bus.drops,(unsigned)quiet,reason);
    printf("D08_AT_RX,state=%02X,last_index=%04X,bad_value=%08" PRIX32 ",last_sw=%04X,bad_id=%03X,bad_dlc=%u,data=",
        (unsigned)u_cold_state,(unsigned)failed_index,bad_value,(unsigned)u_last_sw,(unsigned)bad_id,(unsigned)bad_dlc);
    for(unsigned i=0;i<bad_dlc&&i<8U;++i)printf("%02X",bad_data[i]);
    putchar('\n');
    printf("Session ended; maintain independent torque inhibition and safely switch off motor supply. A failed stream may leave a staged target. No extra SYNC or restart. No physical tracking qualification.\n");
}

/* AF: characterize inhibited cache handling with a withheld SYNC,
 * replacement of a staged target, and a duplicate SYNC. No drive
 * enable, no fault recovery after a failed check, no motion claim.
 * The duplicate is intentional only in this diagnostic path. */
static unsigned af_checks;
static uint32_t af_held,af_replaced,af_applied,af_duplicate,af_restored;
static bool af_snapshot(uint32_t expected,uint32_t *observed){
    if(!u_read(0x607A,0,4,observed))return false;
    if(*observed!=expected){bad_value=*observed;return fail("AF_CACHE_MISMATCH");}
    return u_state(7U,expected,0U)&&u_fresh()&&u_clean();
}
static bool af_sync(void){
    CanFrame f={0};int64_t done=0;
    if(u_phase!=U_OP||!u_neutral_valid||u_pending||
       !u_drain()||!u_fresh()||!u_clean()||!u_service(now()+8000LL))
        return fail("AF_SYNC_GUARD");
    avatar_m_build_sync(&f);
    if(!d2d_send(&f,now()+8000LL,&done))return fail("AF_SYNC_TX");
    ++u_sync;
    return u_wait(now()+10000LL);
}
static bool af_run(void){
    if(!as_prepare())return false;
    int32_t anchor=0;memcpy(&anchor,&u_neutral,4);
    if(anchor>INT32_MAX-16)return fail("AF_RAW_OVERFLOW");
    const uint32_t first=(uint32_t)(anchor+16),replacement=(uint32_t)(anchor+8);
    uint32_t ignored=0;
    if(!af_snapshot(u_neutral,&ignored)||
       !u_rpdo_target(first,now()+8000LL)||
       !u_wait(now()+100000LL)||!af_snapshot(u_neutral,&af_held))
        return fail("AF_MISSING_SYNC");
    ++af_checks;
    /* Replace the staged first target before any SYNC is transmitted.
     * Require a fresh TPDO4 for this replacement. */
    if(!u_rpdo_target(replacement,now()+8000LL)||
       !u_wait(now()+20000LL)||!af_snapshot(u_neutral,&af_replaced))
        return fail("AF_REPLACEMENT_STAGING");
    ++af_checks;
    if(u_rpdo!=2U||u_tpdo!=2U||u_sync!=0U||
       !af_sync()||!af_snapshot(replacement,&af_applied))
        return fail("AF_REPLACEMENT_SYNC");
    ++af_checks;
    /* Deliberately send one additional SYNC without a new RPDO.
     * Check visible cache only, not internal execution/idempotence. */
    if(!af_sync()||!af_snapshot(replacement,&af_duplicate))
        return fail("AF_DUPLICATE_SYNC");
    ++af_checks;
    if(!as_marker(u_neutral,replacement,0U)||
       !af_snapshot(u_neutral,&af_restored))
        return fail("AF_RESTORE");
    ++af_checks;
    return u_read(0x261C,0,2,&as_sync_control)&&as_sync_control==1U&&
        u_nmt(CANOPEN_NMT_PRE_OPERATIONAL,U_TO_FINAL,U_FINAL)&&
        u_state(7U,u_neutral,0U)&&u_clean();
}
static void af_test(void){
    as_probe=true;at_probe=true;
    if(!d2d_bus_init()){printf("D08_AF_END,STOPPED,reason=INIT\n");return;}
    bool ok=u_clean()&&af_run();
    u_hb_due=0;
    bool info=d2d_info(&u_bus),quiet=d2d_bus_quiet();
    if(!info||!quiet||u_bus.tec||u_bus.rec||u_bus.errors||u_bus.drops||
       af_checks!=5U||u_rpdo!=3U||u_tpdo!=3U||u_sync!=3U||
       u_config!=5U||u_phase!=U_FINAL||!u_hb_tx||u_hb_gap>102000LL)ok=false;
    printf("D08_AF_CACHE,neutral=%08" PRIX32 ",held=%08" PRIX32 ",replaced_before_sync=%08" PRIX32 ",applied=%08" PRIX32 ",duplicate=%08" PRIX32 ",restored=%08" PRIX32 "\n",
        u_neutral,af_held,af_replaced,af_applied,af_duplicate,af_restored);
    printf("D08_AF_END,%s,checks=%u,expected=5,rpdo=%u,tpdo=%u,sync=%u,config=%u,phase=%u,hb=%u,hb_max_gap_us=%" PRId64 ",tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,reason=%s\n",
        ok?"PASS_CACHE_ONLY":"STOPPED",af_checks,u_rpdo,u_tpdo,u_sync,u_config,u_phase,u_hb_tx,u_hb_gap,
        (unsigned)u_bus.tec,(unsigned)u_bus.rec,(unsigned)u_bus.errors,(unsigned)u_bus.drops,(unsigned)quiet,reason);
    printf("D08_AF_RX,state=%02X,last_index=%04X,bad_value=%08" PRIX32 ",last_sw=%04X,bad_id=%03X,bad_dlc=%u,data=",
        (unsigned)u_cold_state,(unsigned)failed_index,bad_value,(unsigned)u_last_sw,(unsigned)bad_id,(unsigned)bad_dlc);
    for(unsigned i=0;i<bad_dlc&&i<8U;++i)printf("%02X",bad_data[i]);
    putchar('\n');
    printf("Session ended; maintain independent torque inhibition and safely switch off motor supply. No extra SYNC or automatic restart. Physical fault-stop behavior not qualified.\n");
}

/* AR: intentional controller software reboot with an uncommitted
 * diagnostic marker. Independent continuous torque inhibition is
 * mandatory. Post-reboot branch is passive then SDO uploads ONLY;
 * no automatic heartbeat restore, SYNC, NMT, RPDO or enable. */
static void ar_before_reset(void){
    as_probe=true;at_probe=true;ar_probe=true;
    if(!d2d_bus_init()){printf("D08_AR_PRE,STOPPED,reason=INIT\n");return;}
    bool ok=u_clean()&&as_prepare();
    int32_t anchor=0;memcpy(&anchor,&u_neutral,4);
    if(ok&&anchor>INT32_MAX-16)ok=fail("AR_RAW_OVERFLOW");
    uint32_t marker=ok?(uint32_t)(anchor+16):0U,held=0;
    if(ok)ok=u_rpdo_target(marker,now()+8000LL)&&
        u_wait(now()+20000LL)&&af_snapshot(u_neutral,&held)&&
        u_rpdo==1U&&u_tpdo==1U&&u_sync==0U&&u_config==5U&&u_clean();
    u_hb_due=0;
    if(!ok){
        bool quiet=d2d_bus_quiet();
        printf("D08_AR_PRE,STOPPED,rpdo=%u,tpdo=%u,sync=%u,quiet=%u,reason=%s\n",u_rpdo,u_tpdo,u_sync,(unsigned)quiet,reason);
        printf("Maintain inhibition and use independent shutdown; no extra SYNC or restart.\n");
        return;
    }
    ar_retained.neutral=u_neutral;ar_retained.marker=marker;
    ar_retained.check=AR_MAGIC^u_neutral^marker^UINT32_C(0xC3AC95E1);
    ar_retained.magic=AR_MAGIC;
    printf("D08_AR_PRE,RESETTING,neutral=%08" PRIX32 ",staged=%08" PRIX32 ",held=%08" PRIX32 ",rpdo=%u,tpdo=%u,sync=%u\n",u_neutral,marker,held,u_rpdo,u_tpdo,u_sync);
    fflush(stdout);
    esp_restart();
}
static void ar_after_reset(void){
    const uint32_t neutral=ar_retained.neutral,marker=ar_retained.marker;
    const uint32_t check=ar_retained.check;
    ar_retained.magic=0U;
    const int reset=(int)esp_reset_reason();
    int32_t signed_neutral=0;memcpy(&signed_neutral,&neutral,4);
    if(reset!=(int)ESP_RST_SW||signed_neutral>INT32_MAX-16||
       marker!=(uint32_t)(signed_neutral+16)||
       check!=(AR_MAGIC^neutral^marker^UINT32_C(0xC3AC95E1))){
        printf("D08_AR_POST,STOPPED,reset_reason=%d,reason=RESET_RECORD_OR_CAUSE\n",reset);
        printf("No CAN initialized. Maintain inhibition and use independent shutdown.\n");
        return;
    }
    ar_post=true;g_fault=true;g_silent=true;g_state=5U;
    g_anchor=neutral;u_neutral=neutral;u_neutral_valid=true;
    u_fresh_limit=350000LL;a_position_readonly=true;
    printf("D08_AR_BOOT,reset_reason=%d,neutral=%08" PRIX32 ",staged=%08" PRIX32 ",application_tx=0\n",reset,neutral,marker);
    if(!d2d_bus_init()){printf("D08_AR_POST,STOPPED,reason=INIT\n");return;}
    bool ok=u_clean();
    int64_t end=now()+1500000LL;
    while(ok&&!u_hb_count&&now()<end){
        ok=u_drain()&&u_clean();
        if(ok&&!u_hb_count)(void)d2d_wait(end);
    }
    if(ok&&!u_hb_count)ok=fail("AR_NO_HEARTBEAT");
    if(ok)ok=u_wait(now()+3200000LL);
    D2dTxDiagnostic silent_tx=d2d_last_tx();
    const unsigned passive_state=g_state,passive_hb=u_hb_count;
    if(ok&&(!g_first_fault_hb||g_state!=4U||silent_tx.start_us||u_hb_tx||u_sync||u_rpdo))
        ok=fail("AR_PASSIVE_TIMEOUT_OR_TX");
    g_silent=false;
    uint32_t cw=0,sw=0,alarm=0,mode=0,cache=0,profile=0,vel_target=0,pos=0,vel=0,sync_control=0;
    if(ok)ok=u_read(0x6040,0,2,&cw)&&u_read(0x6041,0,2,&sw)&&
        u_read(0x260E,0,2,&alarm)&&u_read(0x6060,0,1,&mode)&&
        u_read(0x607A,0,4,&cache)&&u_read(0x6081,0,4,&profile)&&
        u_read(0x60FF,0,4,&vel_target)&&u_read(0x261C,0,2,&sync_control)&&
        w_stationary_sample(&pos,&vel);
    if(ok&&(cw!=2U||(!w_stationary_status(sw)&&sw!=0x0014U)||
       alarm!=0x20U||mode!=7U||cache!=neutral||profile||vel_target||
       sync_control>1U||g_state!=4U||u_hb_due||u_hb_tx||u_sync||u_rpdo||u_config))
        ok=fail("AR_POST_STATE_OR_CACHE");
    bool info=d2d_info(&u_bus),quiet=d2d_bus_quiet();
    if(!info||!quiet||u_bus.tec||u_bus.rec||u_bus.errors||u_bus.drops)ok=false;
    printf("D08_AR_POST,%s,reset_reason=%d,passive_state=%02X,passive_hb=%u,passive_tx=%u,cw=%04" PRIX32 ",sw=%04" PRIX32 ",alarm=%04" PRIX32 ",mode=%" PRIu32 ",neutral=%08" PRIX32 ",staged=%08" PRIX32 ",cache=%08" PRIX32 ",actual=%08" PRIX32 ",velocity=%04" PRIX32 ",profile=%" PRIu32 ",velocity_target=%" PRIu32 ",sync_control=%" PRIu32 ",hb_tx=%u,rpdo=%u,sync=%u,config=%u,tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,reason=%s\n",
        ok?"PASS_RESET_CACHE_ONLY":"STOPPED",reset,passive_state,passive_hb,(unsigned)(silent_tx.start_us!=0),
        cw,sw,alarm,mode,neutral,marker,cache,pos,vel,profile,vel_target,sync_control,u_hb_tx,u_rpdo,u_sync,u_config,
        (unsigned)u_bus.tec,(unsigned)u_bus.rec,(unsigned)u_bus.errors,(unsigned)u_bus.drops,(unsigned)quiet,reason);
    printf("Maintain independent inhibition and switch off motor supply. The staged target may remain pending even if active cache is unchanged. No further SYNC, automatic recovery or motion release.\n");
}

/* D08-Z: sustained paired feedback uploads, no actuation-capable
 * frames. Distinct from burst T and short RPDO/SYNC U. No controller
 * heartbeat is sent and any NMT/status change stops the experiment. */
#define Z_CYCLES 5000U
static unsigned z_cycles,z_reads;
static int64_t z_release_max,z_cycle_max,z_cycle_sum,z_elapsed;
static uint32_t z_pos,z_sw;
static bool z_run(void){
    int64_t end=now()+4000000LL;
    while(now()<end&&u_hb_count<3U){
        if(!u_drain()||!u_clean())return false;
        if(u_hb_count<3U)(void)d2d_wait(end);
    }
    if(u_hb_count<3U||!u_fresh()||(u_cold_state!=5U&&u_cold_state!=0x7FU))
        return fail("Z_COLD_HEARTBEAT");
    uint32_t entry_sw=0,vel=0,cache=0;
    if(!u_eq(0x2615,0,2,NODE)||!u_eq(0x6040,0,2,2U)||
       !u_read(0x6041,0,2,&entry_sw)||!u_eq(0x260E,0,2,0U)||
       !u_eq(0x6060,0,1,1U)||!u_eq(0x1017,0,2,1000U)||
       !u_eq(0x60FF,0,4,0U)||!u_read(0x607A,0,4,&cache)||
       !w_stationary_sample(&z_pos,&vel))return false;
    if(!w_stationary_status(entry_sw))return fail("Z_COLD_DISABLED_REQUIRED");
    u_neutral=z_pos;u_neutral_valid=true;
    const int64_t start=now()+2000LL;
    for(unsigned i=0;i<Z_CYCLES;++i){
        const int64_t release=start+(int64_t)i*PERIOD_US;
        if(!u_wait(release))return false;
        const int64_t actual_release=now();
        int64_t lag=actual_release-release;
        if(lag>z_release_max)z_release_max=lag;
        z_read_deadline=release+PERIOD_US;
        if(actual_release>=z_read_deadline)return fail("Z_RELEASE_DEADLINE");
        if(!u_read(0x6064,0,4,&z_pos))return false;
        ++z_reads;
        if(raw_diff(z_pos,u_neutral)>8)return fail("Z_POSITION_CHANGED");
        if(!u_read(0x6041,0,2,&z_sw))return false;
        ++z_reads;
        if(z_sw!=entry_sw){bad_value=z_sw;return fail("Z_STATUS_CHANGED");}
        if(!u_drain()||!u_fresh()||!u_clean())return false;
        int64_t finish=now();
        if(finish>=z_read_deadline)return fail("Z_CYCLE_DEADLINE");
        int64_t duration=finish-release;
        if(duration>z_cycle_max)z_cycle_max=duration;
        z_cycle_sum+=duration;
        z_elapsed=finish-start;
        ++z_cycles;
        z_read_deadline=0;
    }
    if(!u_wait(start+(int64_t)Z_CYCLES*PERIOD_US))return false;
    z_elapsed=now()-start;
    return u_eq(0x6040,0,2,2U)&&u_eq(0x6041,0,2,entry_sw)&&
           u_eq(0x260E,0,2,0U)&&u_eq(0x6060,0,1,1U)&&
           u_eq(0x60FF,0,4,0U)&&u_eq(0x607A,0,4,cache)&&
           w_stationary_sample(&z_pos,&vel)&&raw_diff(z_pos,u_neutral)<=8&&u_clean();
}
static void z_test(void){
    a_position_readonly=true;
    if(!d2d_bus_init()){printf("D08_Z_END,STOPPED,reason=INIT\n");return;}
    bool ok=u_clean()&&z_run();
    z_read_deadline=0;
    bool info=d2d_info(&u_bus),quiet=d2d_bus_quiet();
    if(!info||!quiet||u_bus.tec||u_bus.rec||u_bus.errors||u_bus.drops||
       u_config||u_hb_tx||u_rpdo||u_sync||z_cycles!=Z_CYCLES||
       z_reads!=2U*Z_CYCLES)ok=false;
    printf("D08_Z_END,%s,cycles=%u,reads=%u,elapsed_us=%" PRId64
           ",release_max_us=%" PRId64 ",cycle_max_us=%" PRId64
           ",cycle_mean_us=%" PRId64 ",reason=%s\n",
           ok?"COMPLETE_READ_ONLY":"STOPPED",z_cycles,z_reads,z_elapsed,z_release_max,
           z_cycle_max,z_cycles?z_cycle_sum/z_cycles:0,reason);
    printf("D08_Z_BUS,config=%u,hb_tx=%u,rpdo=%u,sync=%u,hb_rx=%u,tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,index=%04X,state=%02X,sw=%04" PRIX32 ",pos=%08" PRIX32 ",bad_id=%03X,bad_dlc=%u,data=",
           u_config,u_hb_tx,u_rpdo,u_sync,u_hb_count,(unsigned)u_bus.tec,(unsigned)u_bus.rec,
           (unsigned)u_bus.errors,(unsigned)u_bus.drops,(unsigned)quiet,(unsigned)failed_index,
           (unsigned)u_cold_state,z_sw,z_pos,(unsigned)bad_id,(unsigned)bad_dlc);
    for(unsigned i=0;i<bad_dlc&&i<8U;++i)printf("%02X",(unsigned)bad_data[i]);
    putchar('\n');
    printf("Read-only SDO timing; not movement, PDO/SYNC or physical fault-stop qualification. Safely switch off motor supply.\n");
}

static void k_test(void){
    w_mode=true;
    if(!d2d_bus_init()){printf("D08_K_END,STOPPED,reason=INIT\n");return;}
    bool ok=u_clean()&&k_run();
    u_hb_due=0;
    D2dTxDiagnostic d=d2d_last_tx();
    bool info=d2d_info(&u_bus),quiet=d2d_bus_quiet();
    if(!info||!quiet||u_bus.tec||u_bus.rec||u_bus.errors!=(k_arb?d2d_arbitration_recovered():0U)||u_bus.drops)ok=false;
    printf("D08_K_END,%s,groups=%u,reads=%u,max_sdo_us=%" PRId64 ",max_group_us=%" PRId64 ",hb=%u,hb_max_gap_us=%" PRId64 ",rpdo=0,sync=0,reason=%s\n",
       ok?"COMPLETE":"STOPPED",k_groups,k_reads,k_max_sdo_us,k_max_group_us,u_hb_tx,u_hb_gap,reason);
    printf("D08_K_BUS,tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,phase=%u,config=%u,index=%04X\n",
       (unsigned)u_bus.tec,(unsigned)u_bus.rec,(unsigned)u_bus.errors,(unsigned)u_bus.drops,(unsigned)quiet,u_phase,u_config,(unsigned)failed_index);
    printf("D08_K_SDO,index=%04X,start=%" PRId64 ",reply=%" PRId64 ",tx_id=%03X,stage=%u,submit_rc=%d,callback_seen=%u,callback_ok=%u,callback_us=%" PRId64 ",deadline_us=%" PRId64 ",return_us=%" PRId64 "\n",
       (unsigned)k_sdo_index,k_sdo_start,k_sdo_reply,(unsigned)k_tx.id,k_tx.stage,k_tx.submit_rc,(unsigned)k_tx.callback_seen,(unsigned)k_tx.callback_ok,k_tx.callback_us,k_tx.deadline_us,k_tx.return_us);
    printf("D08_K_LAST_TX,id=%03X,stage=%u,submit_rc=%d,callback_seen=%u,callback_ok=%u,start_us=%" PRId64 ",callback_us=%" PRId64 ",deadline_us=%" PRId64 ",return_us=%" PRId64 "\n",
       (unsigned)d.id,d.stage,d.submit_rc,(unsigned)d.callback_seen,(unsigned)d.callback_ok,d.start_us,d.callback_us,d.deadline_us,d.return_us);
    printf("D08_K_ENTRY,state=%02X,hb_rx=%u,bootup=%u,early_tpdo1=%u,early_tpdo3=%u,phase=%u\n",(unsigned)u_cold_state,u_hb_count,(unsigned)u_bootup_seen,u_early_pdo1,u_early_pdo3,u_phase);
    printf("D08_K_RX,bad_id=%03X,bad_dlc=%u,data=",(unsigned)bad_id,(unsigned)bad_dlc);
    for(unsigned i=0;i<bad_dlc&&i<8U;++i){printf("%02X",bad_data[i]);}putchar('\n');
    d2d_print_errors();d2d_print_arbitration();
    if(k_arb)printf("D08_KA_END,%s,groups=%u,reads=%u,arbitration_recovered=%" PRIu32 ",unclassified_errors=%u\n",
        !ok?"FAIL":d2d_arbitration_recovered()?"PASS":"NO_ARBITRATION_OBSERVED",k_groups,k_reads,d2d_arbitration_recovered(),
        (unsigned)(u_bus.errors>=d2d_arbitration_recovered()?u_bus.errors-d2d_arbitration_recovered():u_bus.errors));
    printf("Switch off motor power using independent cutoff. No motion authorization or automatic recovery.\n");
}

/* Passive reproduction of the exact K/W startup observer, before
 * u_prepare can send any SDO, heartbeat or NMT. No guard changes. */
static void k_startup_probe(void){
    w_mode=true;
    if(!d2d_bus_init()){printf("D08_KP_END,STOPPED,reason=INIT\n");return;}
    bool ok=u_clean();
    int64_t end=now()+4000000LL;
    while(ok&&now()<end&&u_hb_count<3U){
        ok=u_drain()&&u_clean();
        if(ok&&u_hb_count<3U)(void)d2d_wait(end);
    }
    if(ok&&(u_hb_count<3U||!u_fresh()))ok=fail("U_ENTRY_HEARTBEAT");
    bool info=d2d_info(&u_bus),quiet=d2d_bus_quiet();
    if(!info||!quiet||u_bus.tec||u_bus.rec||u_bus.errors||u_bus.drops)ok=false;
    printf("D08_KP_END,%s,reason=%s,state=%02X,hb_rx=%u,bootup=%u,early_tpdo1=%u,early_tpdo3=%u,phase=%u,config=%u,hb_tx=%u,tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u\n",
        ok?"OBSERVED":"STOPPED",reason,(unsigned)u_cold_state,u_hb_count,(unsigned)u_bootup_seen,u_early_pdo1,u_early_pdo3,u_phase,u_config,u_hb_tx,
        (unsigned)u_bus.tec,(unsigned)u_bus.rec,(unsigned)u_bus.errors,(unsigned)u_bus.drops,(unsigned)quiet);
    printf("D08_KP_RX,bad_id=%03X,bad_dlc=%u,data=",(unsigned)bad_id,(unsigned)bad_dlc);
    for(unsigned i=0;i<bad_dlc&&i<8U;++i)printf("%02X",bad_data[i]);
    putchar('\n');
    printf("Passive startup observer only; no application TX or motion authorization.\n");
}
/* Cold, read-only phase-targeted SDO uploads. No configuration,
 * heartbeat producer, recovery, NMT, PDO, SYNC or enable. Sweep a
 * finite interval around the next observed periodic TPDO3 arrival.
 * Callback timestamps are estimates, not wire-level trigger times. */
static bool ka_phase_run(void){
    int64_t end=now()+4000000LL;
    while(now()<end&&u_hb_count<3U){
        if(!u_drain()||!u_clean())return false;
        if(u_hb_count<3U)(void)d2d_wait(end);
    }
    if(u_hb_count<3U||!u_fresh()||u_cold_state!=5U)
        return fail("KA_PHASE_COLD_OPERATIONAL_REQUIRED");
    uint32_t sw=0,pos=0,vel=0,cache=0;
    if(!u_eq(0x2615,0,2,NODE)||!u_eq(0x6040,0,2,2U)||
       !u_read(0x6041,0,2,&sw)||!w_stationary_status(sw)||
       !u_eq(0x260E,0,2,0U)||!u_eq(0x6060,0,1,1U)||
       !u_eq(0x1017,0,2,1000U)||!u_eq(0x60FF,0,4,0U)||
       !u_read(0x607A,0,4,&cache)||!w_stationary_sample(&pos,&vel))
        return fail("KA_PHASE_ENTRY");
    u_neutral=pos;u_neutral_valid=true;
    for(unsigned i=0;i<120U&&!d2d_arbitration_recovered();++i){
        int64_t old=ka_pdo_time;
        end=now()+250000LL;
        while(now()<end&&ka_pdo_time==old){
            if(!u_drain()||!u_fresh()||!u_clean())return false;
            if(ka_pdo_time==old)(void)d2d_wait(end);
        }
        if(ka_pdo_time==old||!ka_pdo_prev)return fail("KA_PHASE_NO_PDO");
        ka_period=ka_pdo_time-ka_pdo_prev;
        if(ka_period<90000LL||ka_period>110000LL)return fail("KA_PHASE_PERIOD");
        int64_t offset=-400LL+(int64_t)(i%41U)*20LL;
        int64_t release=ka_pdo_time+ka_period+offset;
        if(now()>=release||!u_wait(release))return fail("KA_PHASE_RELEASE");
        int64_t lag=now()-release;
        if(lag>ka_release_late_max)ka_release_late_max=lag;
        if(lag<ka_release_late_min)ka_release_late_min=lag;
        if(lag>1000LL)return fail("KA_PHASE_RELEASE_LATE");
        uint32_t value=0;
        ++ka_attempts;k_stress=true;
        bool ok=u_read(0x6041,0,2,&value);
        k_stress=false;
        if(!ok||value!=sw||!u_clean())return fail("KA_PHASE_READ");
    }
    return u_eq(0x6040,0,2,2U)&&u_eq(0x6041,0,2,sw)&&
        u_eq(0x260E,0,2,0U)&&u_eq(0x6060,0,1,1U)&&
        u_eq(0x60FF,0,4,0U)&&u_eq(0x607A,0,4,cache)&&
        w_stationary_sample(&pos,&vel)&&u_clean();
}
static void ka_phase_test(void){
    a_position_readonly=true;ka_phase_probe=true;k_arb=true;
    if(!d2d_bus_init()){printf("D08_KT_END,STOPPED,reason=INIT\n");return;}
    bool ok=u_clean()&&ka_phase_run();
    k_stress=false;
    bool info=d2d_info(&u_bus),quiet=d2d_bus_quiet();
    if(!info||!quiet||u_bus.tec||u_bus.rec||u_bus.drops||
       u_bus.errors!=d2d_arbitration_recovered()||u_config||u_hb_tx||u_rpdo||u_sync||
       k_reads!=ka_attempts)ok=false;
    printf("D08_KT_END,%s,attempts=%u,reads=%u,pdo3=%u,period_us=%" PRId64 ",release_late_min_us=%" PRId64 ",release_late_max_us=%" PRId64 ",max_sdo_us=%" PRId64 ",recovered=%" PRIu32 ",reason=%s\n",
        !ok?"STOPPED":d2d_arbitration_recovered()?"PASS":"NO_ARBITRATION_OBSERVED",
        ka_attempts,k_reads,ka_pdo_count,ka_period,ka_attempts?ka_release_late_min:0,
        ka_release_late_max,k_max_sdo_us,d2d_arbitration_recovered(),reason);
    printf("D08_KT_BUS,state=%02X,hb_rx=%u,config=%u,hb_tx=%u,rpdo=%u,sync=%u,tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,index=%04X,bad_id=%03X,bad_dlc=%u,data=",
        (unsigned)u_cold_state,u_hb_count,u_config,u_hb_tx,u_rpdo,u_sync,(unsigned)u_bus.tec,
        (unsigned)u_bus.rec,(unsigned)u_bus.errors,(unsigned)u_bus.drops,(unsigned)quiet,
        (unsigned)failed_index,(unsigned)bad_id,(unsigned)bad_dlc);
    for(unsigned i=0;i<bad_dlc&&i<8U;++i)printf("%02X",bad_data[i]);
    putchar('\n');d2d_print_errors();d2d_print_arbitration();
    printf("Read-only arbitration test. No motion authorization. Switch off motor power safely.\n");
}
static void w_test(void){
    w_mode=true;
    if(!d2d_bus_init()){printf("D08_W_END,STOPPED,reason=INIT\n");return;}
    bool ok=true;
    if(w_manual&&xTaskCreate(w_console_stop,"w_stop",3072,NULL,2,NULL)!=pdPASS)
        ok=fail("W_CONSOLE_TASK");
    if(ok)ok=u_clean()&&w_run();
    D2dTxDiagnostic last_before_cleanup=d2d_last_tx();
    __atomic_store_n(&w_console_done,true,__ATOMIC_RELEASE);
    if(!ok)fail("W_STOPPED");
    /* One best-effort non-enable zero-demand RPDO3 on a failed active
     * experiment, only if transport still healthy. No retry or recovery.
     * It is NOT a verified stop; independent cutoff remains mandatory. */
    u_hb_due=0;
    if(!ok&&w_live&&w_commands&&u_phase==U_OP&&u_clean()){
        CanFrame stop={.id=0x400U+NODE,.dlc=7U,.data={2U,0U,3U,0U,0U,0U,0U}};
        int64_t done=0;w_abort_attempt=true;
        w_abort_tx=d2d_send(&stop,now()+5000LL,&done);
    }
    bool info=d2d_info(&u_bus),quiet=d2d_bus_quiet();
    if(!info||!quiet||u_bus.tec||u_bus.rec||u_bus.errors!=(w_live_changes?d2d_arbitration_recovered():0U)||u_bus.drops)ok=false;
    if(w_auto&&(!w_auto_complete||w_stop()||w_timeout_stop||w_live_steps!=4U||w_live_settled!=4U||w_live_changes_ok!=3U||w_live_mask!=7U||u_hb_gap>102000LL||w_stage!=7U||u_phase!=U_FINAL))ok=false;
    printf("D08_W_END,%s,stage=%u,commands=%u,samples=%u,tpdo3=%u,hb=%u,hb_max_gap_us=%" PRId64 ",peak_pos_raw=%" PRId32 ",peak_neg_raw=%" PRId32 ",reason=%s\n",
        ok?"COMPLETE":"STOPPED",w_stage,w_commands,w_samples,w_pdo3,u_hb_tx,u_hb_gap,w_peak_pos,w_peak_neg,reason);
    printf("Switch off motor power NOW using independent cutoff; no further CAN commands. On unexpected motion/fault use cutoff immediately, not after logging.\n");
    printf("D08_W_DETAIL,index=%04X,bad_value=%08" PRIX32 ",bad_id=%03X,sw=%04X,config=%u,phase=%u,tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u\n",
        (unsigned)failed_index,bad_value,(unsigned)bad_id,(unsigned)u_last_sw,u_config,u_phase,
        (unsigned)u_bus.tec,(unsigned)u_bus.rec,(unsigned)u_bus.errors,(unsigned)u_bus.drops,(unsigned)quiet);
    printf("D08_W_RX,first_state=%02X,heartbeats=%u,early_tpdo1=%u,early_tpdo3=%u,bad_id=%03X,bad_dlc=%u,bad_data=",
        (unsigned)u_cold_state,u_hb_count,u_early_pdo1,u_early_pdo3,
        (unsigned)bad_id,(unsigned)bad_dlc);
    for(unsigned i=0;i<bad_dlc&&i<8U;++i){
        printf("%02X",bad_data[i]);
    }
    putchar('\n');
    printf("D08_W_ENTRY,warm=%u,mode=%" PRIu32 ",alarm=%04" PRIX32 ",cache=%08" PRIX32 ",profile=%" PRIu32 ",period=%" PRIu32 ",type=%" PRIu32 "\n",
        (unsigned)w_warm,w_entry_mode,w_entry_alarm,w_entry_cache,w_entry_profile,w_entry_period,w_entry_type);
    printf("D08_W_ENTRY_STATE,cw=%04" PRIX32 ",sw=%04" PRIX32 "\n",w_entry_cw,w_entry_sw);
    printf("D08_W_STATIONARY,sets=%u,n=%u,peak_raw=%" PRId32
           ",vel_raw=%04" PRIX32 "/%04" PRIX32 "/%04" PRIX32
           ",pos_raw=%08" PRIX32 "/%08" PRIX32 "/%08" PRIX32 "\n",
        w_stationary_sets,w_stationary_n,w_stationary_peak,
        w_stationary_vel[0],w_stationary_vel[1],w_stationary_vel[2],
        w_stationary_pos[0],w_stationary_pos[1],w_stationary_pos[2]);
    printf("D08_W_SYNC,entry=%" PRIu32 ",final=%" PRIu32 "\n",w_sync_entry,w_sync_final);
    printf("D08_W_MANUAL,active=%u,stop_key=%u,timeout=%u,early_stop=%u,max_ms=%u\n",
        (unsigned)w_manual,(unsigned)w_stop(),(unsigned)w_timeout_stop,
        (unsigned)w_manual_early_stop,w_manual_ms());
    printf("D08_W_MANUAL_PROFILE,requested_rpm=%" PRId32 ",reached=%u,stop_budget_ms=%u\n",w_manual_rpm(),(unsigned)w_manual_reached,w_manual_stop_ms());
    if(w_continuous){
        const unsigned cap=(unsigned)(sizeof w_log/sizeof w_log[0]);
        printf("D08_WC,continuous=1,run_limit_ms=0,demand_us=%" PRId64 ",stop_seen_us=%" PRId64 ",zero_tx_us=%" PRId64 ",steady_samples=%" PRIu64 ",mean_rpm=%.3f,min_raw=%" PRId32 ",max_raw=%" PRId32 ",overwritten=%u\n",
            w_cont_start&&w_cmd_time[3]?w_cmd_time[3]-w_cont_start:0,
            w_cont_stop_seen,w_cmd_time[3],w_cont_steady_n,
            w_cont_steady_n?(double)w_cont_steady_sum/(10.0*(double)w_cont_steady_n):0.0,
            w_cont_steady_n?w_cont_steady_min:0,w_cont_steady_n?w_cont_steady_max:0,
            w_samples>cap?w_samples-cap:0U);
    }
    printf("D08_W_LAST_TX_BEFORE_CLEANUP,id=%03X,stage=%u,submit_rc=%d,callback_seen=%u,callback_ok=%u,start_us=%" PRId64 ",callback_us=%" PRId64 ",deadline_us=%" PRId64 ",return_us=%" PRId64 "\n",(unsigned)last_before_cleanup.id,last_before_cleanup.stage,last_before_cleanup.submit_rc,(unsigned)last_before_cleanup.callback_seen,(unsigned)last_before_cleanup.callback_ok,last_before_cleanup.start_us,last_before_cleanup.callback_us,last_before_cleanup.deadline_us,last_before_cleanup.return_us);
    d2d_print_errors();
    d2d_print_arbitration();
    printf("D08_W_ABORT,attempt=%u,tx_done=%u,stop_unverified=1\n",(unsigned)w_abort_attempt,(unsigned)w_abort_tx);
    for(unsigned i=1U;i<W_STAGE_CAP;++i){
        if(w_cmd_time[i])printf("W_COMMAND,%u,%" PRId64 "\n",i,w_cmd_time[i]);
    }
    printf("W_SAMPLE,t_us,stage,target_rpm,sdo_velocity_raw,position_raw,cw,sw,current_raw,voltage_raw,tpdo3_t_us,tpdo3_position_raw,tpdo3_speed_hex,target_read_hex,alarm\n");
    const unsigned cap=(unsigned)(sizeof w_log/sizeof w_log[0]);
    const unsigned retained=w_samples>cap?cap:w_samples;
    const unsigned printed=w_continuous&&retained>64U?64U:retained;
    for(unsigned k=retained-printed;k<retained;++k){
        unsigned i=(w_samples-retained+k)%cap;
        printf("W_SAMPLE,%" PRId64 ",%u,%" PRId32 ",%" PRId32 ",%" PRIu32 ",%04" PRIX32 ",%04" PRIX32 ",%" PRIu32 ",%" PRIu32 ",%" PRId64 ",%" PRIu32 ",%08" PRIX32 ",%08" PRIX32 ",%04" PRIX32 "\n",
            w_log[i].t,w_log[i].stage,w_log[i].target,w_log[i].speed,w_log[i].position,w_log[i].cw,w_log[i].sw,
            w_log[i].current,w_log[i].voltage,w_log[i].pdo_t,w_log[i].pdo_position,w_log[i].pdo_speed,w_log[i].target_read,w_log[i].alarm);
    }
#ifdef DREG4V_IMAGE
    w_suite_pass=ok;
#endif
    if(w_auto)printf("D08_WA_END,%s,sequence_complete=%u,steps=%u,settled=%u,manual_abort=%u,timeout=%u\n",ok?"PASS":"FAIL",(unsigned)w_auto_complete,w_live_steps,w_live_settled,(unsigned)w_stop(),(unsigned)w_timeout_stop);
    if(w_live_changes){
        unsigned retained_steps=w_live_steps>16U?16U:w_live_steps;
        for(unsigned k=0;k<retained_steps;++k){
            unsigned j=(w_live_steps-retained_steps+k)%16U;
            printf("D08_WL_STEP,seq=%u,rpm=%" PRId32 ",cmd_us=%" PRId64 ",settled_us=%" PRId64 ",n=%u,mean_rpm=%.3f,min_raw=%" PRId32 ",max_raw=%" PRId32 "\n",
                w_live_steps-retained_steps+k+1U,w_live_trace[j].rpm,w_live_trace[j].command_us,w_live_trace[j].settled_us,w_live_trace[j].samples,
                w_live_trace[j].samples?(double)w_live_trace[j].sum/(10.0*w_live_trace[j].samples):0.0,
                w_live_trace[j].samples?w_live_trace[j].min:0,w_live_trace[j].samples?w_live_trace[j].max:0);
        }
        printf("D08_WL,steps=%u,settled=%u,changed_settled=%u,target_mask=%u,run_limit_ms=%u,classified_arbitration=%" PRIu32 "\n",w_live_steps,w_live_settled,w_live_changes_ok,w_live_mask,WL_RUN_LIMIT_MS,d2d_arbitration_recovered());
    }
    /* Repeat compact evidence at the end so terminal scrollback cannot
     * hide it behind the raw trace. */
    if(w_continuous){
        printf("D08_W_FINAL,%s,reason=%s,stage=%u,samples=%u,peak_raw=%" PRId32 ",manual_stop=%u,timeout=%u,reached=%u,demand_us=%" PRId64 ",zero_tx_us=%" PRId64 ",hb=%u,hb_max_gap_us=%" PRId64 ",tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,steady_n=%" PRIu64 ",mean_rpm=%.3f\n",
            ok?"COMPLETE":"STOPPED",reason,w_stage,w_samples,w_peak_pos,(unsigned)w_stop(),(unsigned)w_timeout_stop,(unsigned)w_manual_reached,
            w_cont_start&&w_cmd_time[3]?w_cmd_time[3]-w_cont_start:0,w_cmd_time[3],u_hb_tx,u_hb_gap,(unsigned)u_bus.tec,(unsigned)u_bus.rec,(unsigned)u_bus.errors,(unsigned)u_bus.drops,(unsigned)quiet,
            w_cont_steady_n,w_cont_steady_n?(double)w_cont_steady_sum/(10.0*(double)w_cont_steady_n):0.0);
    }
}

/* One isolated no-peer read: validate capture of a failed transmission,
 * not the cause of the original deceleration event. No motor power or
 * CAN peer; no NMT, enable, write, PDO, SYNC, heartbeat or retries. */
static void x_no_ack_test(void){
    if(!d2d_bus_init()){printf("D08_X_END,STOPPED,reason=INIT\n");return;}
    D2dBusInfo before={0},after={0};
    bool entry=d2d_info(&before)&&!before.errors&&!before.tec&&!before.rec&&!before.drops;
    CanFrame f={0};int64_t done=0;bool attempted=false,sent=false;
    if(entry&&canopen_sdo_build_read(NODE,0x6041U,0U,&f)){
        attempted=true;sent=d2d_send(&f,now()+8000LL,&done);
    }
    D2dTxDiagnostic tx=d2d_last_tx();
    bool info=d2d_info(&after),quiet=d2d_bus_quiet();
    printf("D08_X_TX,attempted=%u,sent=%u,id=%03X,stage=%u,submit_rc=%d,callback_seen=%u,callback_ok=%u,start_us=%" PRId64 ",callback_us=%" PRId64 ",deadline_us=%" PRId64 ",return_us=%" PRId64 "\n",(unsigned)attempted,(unsigned)sent,(unsigned)tx.id,tx.stage,tx.submit_rc,(unsigned)tx.callback_seen,(unsigned)tx.callback_ok,tx.start_us,tx.callback_us,tx.deadline_us,tx.return_us);
    printf("D08_X_BUS,tec=%u,rec=%u,errors=%u,drops=%u,state=%d,quiet=%u\n",(unsigned)after.tec,(unsigned)after.rec,(unsigned)after.errors,(unsigned)after.drops,after.state,(unsigned)quiet);
    d2d_print_errors();
    printf("D08_X_END,%s,attempted=%u,physical_motion_commands=0\n",entry&&attempted&&!sent&&info&&quiet?"EXPECTED_TX_FAILURE_REVIEW_FLAGS":"INCONCLUSIVE",(unsigned)attempted);
}
/* Single-board real driver regression; no motor or other node may be
 * connected. Self-test removes ACK dependence, not physical TX. Exercises
 * actual timed transport callbacks and same read-retry entry point, but
 * cannot induce external arbitration or establish its recovery. */
static void y_loopback_test(void){
    const unsigned total=12000U;
    unsigned completed=0;int64_t max_tx=0,max_cycle=0;
    if(!d2d_bus_init_loopback()){
        printf("D08_Y_END,FAIL,reason=INIT\n");return;
    }
    bool ok=true;
    D2dBusInfo b={0};
    printf("D08_Y_BEGIN,frames=%u,isolated_self_reception=1,actuator_commands=0\n",total);
    fflush(stdout);
    for(unsigned i=0;i<total&&ok;++i){
        int64_t start=now(),deadline=start+8000LL,done=0;
        /* Only SDO-upload shaped requests, no writes or PDO commands.
         * Index/subindex variation enables exact byte comparison. */
        CanFrame f={0};
        uint16_t idx=(i&1U)?0x6041U:0x6064U;
        if(!canopen_sdo_build_read(NODE,idx,0U,&f)||
           !d2d_send_read_retry(&f,deadline,&done)){ok=fail("Y_TX");break;}
        int64_t dt=done-start;if(dt>max_tx)max_tx=dt;
        bool received=false;
        while(now()<deadline){
            D2dRx r;
            if(!d2d_pop(&r)){(void)d2d_wait(deadline);continue;}
            if(r.us<start||r.us>=deadline||r.frame.id!=f.id||
               r.frame.dlc!=f.dlc||memcmp(r.frame.data,f.data,f.dlc)){
                ok=fail("Y_RX_MISMATCH");break;
            }
            received=true;break;
        }
        if(!ok||!received){if(ok)ok=fail("Y_RX_TIMEOUT");break;}
        if(!d2d_transport_ok()||!d2d_info(&b)||b.tec||b.rec||b.errors||b.drops||
           d2d_arbitration_recovered()){ok=fail("Y_BUS");break;}
        dt=now()-start;if(dt>max_cycle)max_cycle=dt;
        ++completed;
        /* Three pacing regimes: 2ms, 1ms and back-to-back. Yield each
         * 32 frames to keep idle task service during the burst phase. */
        int64_t release=start+(i<4000U?2000LL:i<8000U?1000LL:0LL);
        while(now()<release&&d2d_transport_ok())(void)d2d_wait(release);
        if((i&31U)==31U)vTaskDelay(1);
        D2dRx unexpected;
        if(d2d_pop(&unexpected)){ok=fail("Y_DUPLICATE_RX");break;}
    }
    bool info=d2d_info(&b),quiet=d2d_bus_quiet();
    if(!info||!quiet||b.tec||b.rec||b.errors||b.drops||completed!=total)ok=false;
    d2d_print_errors();d2d_print_arbitration();
    printf("D08_Y_END,%s,completed=%u,expected=%u,max_tx_us=%" PRId64 ",max_cycle_us=%" PRId64 ",tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,reason=%s\n",
        ok?"PASS":"FAIL",completed,total,max_tx,max_cycle,(unsigned)b.tec,(unsigned)b.rec,
        (unsigned)b.errors,(unsigned)b.drops,(unsigned)quiet,reason);
}
/* D08-O: isolated two-board contention experiment. Neither endpoint may
 * share a bus with an actuator. Only synthetic upload requests/responses
 * and marker frames, no NMT, heartbeat, downloads, RPDO or SYNC. */
#define O_READS 2000U
#define O_MARKER 0x123U
#define O_INDEX_BASE 0x4000U
static bool o_same(const CanFrame *a,const CanFrame *b){
    return a->id==b->id&&a->dlc==b->dlc&&!memcmp(a->data,b->data,a->dlc);
}
static bool o_request(unsigned seq,CanFrame *f){
    return seq<O_READS&&canopen_sdo_build_read(NODE,(uint16_t)(O_INDEX_BASE+seq),0U,f);
}
static CanFrame o_reply(unsigned seq){
    uint16_t index=(uint16_t)(O_INDEX_BASE+seq);
    CanFrame f={.id=0x580U+NODE,.dlc=8U,
        .data={0x43U,(uint8_t)index,(uint8_t)(index>>8),0U,
            (uint8_t)seq,(uint8_t)(seq>>8),0xA5U,0x5AU}};
    return f;
}
static CanFrame o_marker(unsigned seq){
    CanFrame f={.id=O_MARKER,.dlc=4U,.data={(uint8_t)seq,(uint8_t)(seq>>8),
        (uint8_t)(seq>>16),(uint8_t)(seq>>24)}};
    return f;
}
static bool o_mark(const CanFrame *f,unsigned *markers){
    CanFrame expected=o_marker(*markers+1U);
    if(!o_same(f,&expected))return false;
    ++*markers;return true;
}
static bool o_bus(bool controller){
    D2dBusInfo b={0};
    return d2d_transport_ok()&&d2d_info(&b)&&!b.tec&&!b.rec&&!b.drops&&
        b.errors==(controller?d2d_arbitration_recovered():0U);
}
static bool o_drain(unsigned *markers){
    D2dRx r;
    while(d2d_pop(&r))if(!o_mark(&r.frame,markers))return fail("O_UNEXPECTED_RX");
    return o_bus(true)||fail("O_BUS");
}
static void o_controller(void){
    unsigned reads=0,markers=0;int64_t max_sdo=0;
    if(!d2d_bus_init()){printf("D08_O_CTRL_END,FAIL,reason=INIT\n");return;}
    bool ok=o_bus(true);
    printf("D08_O_CTRL_BEGIN,limit=%u\n",O_READS);fflush(stdout);
    int64_t release=now();
    for(unsigned i=0;i<O_READS&&ok;++i){
        while(now()<release&&ok){
            ok=o_drain(&markers);
            if(ok)(void)d2d_wait(release);
        }
        if(!ok||!o_drain(&markers)){ok=false;break;}
        int64_t start=now(),deadline=start+8000LL,done=0;
        CanFrame tx={0},reply=o_reply(i);
        if(!o_request(i,&tx)||!d2d_send_read_retry(&tx,deadline,&done)){
            ok=fail("O_TX");break;
        }
        bool got=false;
        while(now()<deadline&&ok&&!got){
            D2dRx rx;
            if(!d2d_pop(&rx)){(void)d2d_wait(deadline);continue;}
            if(rx.frame.id==O_MARKER){if(!o_mark(&rx.frame,&markers))ok=fail("O_MARKER");}
            else if(rx.us>=start&&rx.us<deadline&&o_same(&rx.frame,&reply))got=true;
            else ok=fail("O_REPLY_MISMATCH");
        }
        if(!ok||!got||!o_bus(true)){if(ok)ok=fail("O_REPLY_TIMEOUT_OR_BUS");break;}
        ++reads;
        int64_t elapsed=now()-start;if(elapsed>max_sdo)max_sdo=elapsed;
        /* Stop after the first fully correlated recovered upload. */
        if(d2d_arbitration_recovered())break;
        /* Different nominal periods sweep relative phase without an external timer. */
        release=start+1703LL;
        if((i&31U)==31U)vTaskDelay(1);
    }
    /* No TX after the run. ACK bounded peer tail traffic on successful runs. */
    int64_t tail=now()+40000LL;
    while(ok&&now()<tail){
        ok=o_drain(&markers);
        if(ok)(void)d2d_wait(tail);
    }
    if(ok)ok=o_drain(&markers);
    D2dBusInfo b={0};bool info=d2d_info(&b),quiet=d2d_bus_quiet();
    unsigned classified=d2d_arbitration_recovered();
    if(!info||!quiet||b.tec||b.rec||b.drops||b.errors!=classified||
       classified>1U||!markers||(!classified&&reads!=O_READS))ok=false;
    d2d_print_errors();d2d_print_arbitration();
    printf("D08_O_CTRL_END,%s,reads=%u,markers=%u,classified=%u,max_sdo_us=%" PRId64 ",tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,reason=%s\n",
        !ok?"FAIL":classified?"RECOVERED_PENDING_PEER":"NO_ARBITRATION_OBSERVED",
        reads,markers,classified,max_sdo,(unsigned)b.tec,(unsigned)b.rec,(unsigned)b.errors,(unsigned)b.drops,(unsigned)quiet,reason);
}
static void o_peer(void){
    unsigned reads=0,markers=0;int64_t done=0,last=0,due=0;
    if(!d2d_bus_init()){printf("D08_O_PEER_END,FAIL,reason=INIT\n");return;}
    bool ok=o_bus(false);
    int64_t end=now()+60000000LL;
    printf("D08_O_PEER_READY\n");fflush(stdout);
    while(ok&&now()<end){
        if(last&&now()-last>=25000LL)break;
        D2dRx rx;
        if(d2d_pop(&rx)){
            CanFrame expected={0};
            if(!o_request(reads,&expected)||!o_same(&rx.frame,&expected)){ok=fail("O_PEER_REQUEST");break;}
            CanFrame reply=o_reply(reads);
            if(!d2d_send(&reply,rx.us+5000LL,&done)){ok=fail("O_PEER_REPLY");break;}
            last=now();++reads;
            if(reads==1U){due=last;end=last+15000000LL;}
        }else if(last&&now()>=due){
            CanFrame marker=o_marker(markers+1U);
            if(!d2d_send(&marker,now()+2000LL,&done)){ok=fail("O_PEER_MARKER");break;}
            ++markers;due+=1000LL;
            if(due<now())due=now()+1000LL;
        }else{
            int64_t wake=last?due:end;
            if(last&&last+25000LL<wake)wake=last+25000LL;
            if(wake>end)wake=end;
            (void)d2d_wait(wake);
        }
        if(!o_bus(false)){ok=fail("O_PEER_BUS");break;}
    }
    D2dBusInfo b={0};bool info=d2d_info(&b),quiet=d2d_bus_quiet();
    if(!info||!quiet||b.tec||b.rec||b.errors||b.drops||!reads||!markers||
       now()>=end)ok=false;
    d2d_print_errors();d2d_print_arbitration();
    printf("D08_O_PEER_END,%s,reads=%u,markers=%u,tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,reason=%s\n",
        ok?"COMPLETE":"FAIL",reads,markers,(unsigned)b.tec,(unsigned)b.rec,(unsigned)b.errors,(unsigned)b.drops,(unsigned)quiet,reason);
}

#if defined(DREG3R_IMAGE) || defined(DREG4P_IMAGE)
/* Dedicated read-only campaign. Preserve the actual disabled-state snapshot
 * instead of configuring every motor to the historical J2 alarm profile.
 * No writes, controller heartbeat, NMT, PDO or SYNC. Unknown state stops. */
enum { R3_NODE,R3_CW,R3_SW,R3_ALARM,R3_MODE,R3_HB,R3_CONSUMER,
       R3_PROFILE,R3_VTARGET,R3_TYPE,R3_SYNC,R3_CACHE,R3_COUNT };
static uint32_t r3_snapshot[R3_COUNT];
static bool r3_captured;
static const struct {uint16_t index;uint8_t sub,width;} r3_od[R3_COUNT]={
    {0x2615,0,2},{0x6040,0,2},{0x6041,0,2},{0x260E,0,2},
    {0x6060,0,1},{0x1017,0,2},{0x1016,1,4},{0x6081,0,4},
    {0x60FF,0,4},{0x1403,2,1},{0x261C,0,2},{0x607A,0,4}
};
static bool disabled_snapshot_guard(bool (*clean)(void))
{
    if(!clean()||!fresh())return fail("REG3_TRANSPORT");
    uint32_t values[R3_COUNT]={0},velocity=0;
    for(unsigned i=0;i<R3_COUNT;++i){
        if(!read_slow(r3_od[i].index,r3_od[i].sub,r3_od[i].width,&values[i]))return false;
        if(r3_captured&&values[i]!=r3_snapshot[i]){
            bad_value=values[i];return fail("REG3_SNAPSHOT_CHANGED");
        }
    }
    if(!read_slow(0x606C,0,2,&velocity)||!read_slow(0x6064,0,4,&actual))return false;
    /* These are the previously observed disabled register patterns, not
     * proof of physical inhibition. Do not admit other states by analogy. */
    if(values[R3_NODE]!=NODE||(values[R3_CW]!=0U&&values[R3_CW]!=2U)||
       (values[R3_SW]!=0x0414U&&values[R3_SW]!=0x0434U)||
       (values[R3_ALARM]!=0U&&values[R3_ALARM]!=0x20U)||
       values[R3_VTARGET]||!values[R3_HB]||values[R3_HB]>2000U||
       (velocity>3U&&velocity<65533U))return fail("REG3_UNREVIEWED_DISABLED_PROFILE");
    if(!r3_captured){
        memcpy(r3_snapshot,values,sizeof values);r3_captured=true;
        reg3_hb_limit_us=(int64_t)values[R3_HB]*3000LL;
        mode1_cache=cache=values[R3_CACHE];
        mode1_rpdo_type=values[R3_TYPE];mode1_sync_control=values[R3_SYNC];
    }
    return (fresh()&&clean())||fail("REG3_GUARD");
}
#endif

#ifdef DREG3R_IMAGE
static bool reg3_guard(void){return disabled_snapshot_guard(can_twai_diag_clean);}
static bool reg3_read(uint16_t idx,uint8_t width,int64_t deadline,
                      uint32_t *v,int64_t *lat)
{
    int64_t t=0,td=0,tr=0;
    if(!read_od(idx,0,width,v,deadline,&t,&td,&tr))return false;
    *lat=tr-t;
    if((idx==0x6041U&&*v!=r3_snapshot[R3_SW])||
       (idx==0x6060U&&*v!=r3_snapshot[R3_MODE])||
       (idx==0x607AU&&*v!=mode1_cache))
        return fail("REG3_REGISTER_CHANGED");
    return true;
}
static bool reg3_paired(unsigned *cycles,unsigned *reads,int64_t *worst)
{
    for(unsigned burst=0;burst<100U;++burst){
        int64_t release=now()+PERIOD_US;
        for(unsigned j=0;j<50U;++j,release+=PERIOD_US){
            while(now()<release){if(!drain())return false;}
            uint32_t v=0;int64_t lat=0;
            if(!reg3_read(0x6064U,4U,release+PERIOD_US,&v,&lat))return false;
            ++*reads;
            if(!reg3_read(0x6041U,2U,release+PERIOD_US,&v,&lat))return false;
            ++*reads;
            if(now()>=release+PERIOD_US)return fail("REG3_PAIR_DEADLINE");
            int64_t duration=now()-release;
            if(duration>*worst)*worst=duration;
            ++*cycles;
        }
        if(!wait_idle(20)||!reg3_guard())return false;
    }
    return true;
}
static bool reg3_stress(unsigned *reads,int64_t *worst)
{
    static const uint16_t idx[]={0x6064U,0x6041U,0x607AU,0x6060U};
    static const uint8_t width[]={4U,2U,4U,1U};
    for(unsigned burst=0;burst<40U;++burst){
        for(unsigned j=0;j<100U;++j){
            unsigned k=j%4U;uint32_t v=0;int64_t lat=0;
            if(!reg3_read(idx[k],width[k],now()+PERIOD_US,&v,&lat))return false;
            ++*reads;
            if(lat>*worst)*worst=lat;
        }
        if(!wait_idle(20)||!reg3_guard())return false;
    }
    return true;
}
static void reg3_readonly_campaign(void)
{
    if(TEST_JOINT<1U||TEST_JOINT>6U||NODE<1U||NODE>126U){printf("REG3_BLOCKED,invalid_joint_or_node\n");return;}
    setvbuf(stdin,NULL,_IONBF,0);
    printf("DREG3R: selected single-node read-only batch, cold or warm disabled snapshot.\n");
    printf("Confirm rated supply, secured unloaded fixture, independent continuous torque inhibition, sole controller and independent stop. No writes, heartbeat recovery, NMT, PDO, SYNC or motion. Enter R to authorize.\n");
    fflush(stdout);
    unsigned count=0,ticks=100;int first=0;
    for(;;){
        if(!count&&ticks>=100U){
            printf("REG3R_READY,joint=%u,node=%u\n",(unsigned)TEST_JOINT,(unsigned)NODE);
            fflush(stdout);ticks=0;
        }
        int ch=getchar();
        if(ch==EOF){clearerr(stdin);++ticks;vTaskDelay(1);continue;}
        if(ch=='\r'||ch=='\n'){if(count)break;continue;}
        if(!count)first=ch;
        if(count<2U)++count;
    }
    if(count!=1U||first!='R'){printf("REG3_CANCELLED\n");return;}
    reg3_dynamic=true;
    can_twai_init(&bus);
    bool entry=can_backend_valid(&bus);
    int64_t entry_deadline=now()+8000000LL;
    while(entry&&hb<3U&&now()<entry_deadline)entry=wait_idle(10);
    entry=entry&&hb>=3U&&reg3_guard();
    if(!entry){
        printf("REG3_RESULT,ENTRY,BLOCKED,reason=%s,index=%04X,value=%08" PRIX32 "\n",reason,(unsigned)failed_index,bad_value);
        printf("REG3_RESULT,PAIRED,NOT_RUN\nREG3_RESULT,STRESS,NOT_RUN\n");
        can_twai_print_status();
        printf("REG3_END,STOPPED\n");return;
    }
    printf("REG3_PROFILE,joint=%u,node=%u,nmt=%02X,cw=%04" PRIX32 ",sw=%04" PRIX32 ",alarm=%04" PRIX32 ",producer_ms=%" PRIu32 "\n",(unsigned)TEST_JOINT,(unsigned)NODE,(unsigned)reg3_nmt,r3_snapshot[R3_CW],r3_snapshot[R3_SW],r3_snapshot[R3_ALARM],r3_snapshot[R3_HB]);
    printf("REG3_RESULT,ENTRY,PASS,mode=%" PRIu32 ",rpdo4_type=%" PRIu32 ",sync_control=%" PRIu32 ",cache=%08" PRIX32 "\n",r3_snapshot[R3_MODE],mode1_rpdo_type,mode1_sync_control,mode1_cache);
    unsigned cycles=0,reads=0,stress_reads=0;
    int64_t pair_max=0,stress_max=0;
    bool paired=reg3_paired(&cycles,&reads,&pair_max)&&cycles==5000U&&reads==10000U&&reg3_guard();
    printf("REG3_RESULT,PAIRED,%s,cycles=%u,reads=%u,max_release_to_pair_us=%" PRId64 ",reason=%s\n",paired?"PASS":"FAIL",cycles,reads,pair_max,reason);
    bool stress=false;
    if(paired){
        stress=reg3_stress(&stress_reads,&stress_max)&&stress_reads==4000U&&reg3_guard();
        printf("REG3_RESULT,STRESS,%s,reads=%u,max_request_to_rx_us=%" PRId64 ",reason=%s\n",stress?"PASS":"FAIL",stress_reads,stress_max,reason);
    }else printf("REG3_RESULT,STRESS,NOT_RUN\n");
    can_twai_print_status();
    bool clean=can_twai_diag_clean();
    printf("REG3_END,%s,hb=%u,cache=%08" PRIX32 ",actual=%08" PRIX32 "\n",paired&&stress&&clean?"COMPLETE_READ_ONLY":"STOPPED",hb,cache,actual);
    printf("Read-only burst qualification only. No continuous or six-axis streaming, physical motion or automatic restart.\n");
}
#endif

#ifdef DREG4P_IMAGE
/* Motion-path transport qualification only. Keep all actuation paths locked.
 * Uses the exact eight W feedback OD reads, timed driver and one correlated
 * arbitration-only retry per run. No heartbeat or recovery traffic. */
static bool reg4_clean(void){
    D2dBusInfo info={0};
    return (d2d_info(&info)&&info.state==0&&!info.tec&&!info.rec&&!info.drops&&
            info.errors==d2d_arbitration_recovered()&&d2d_arbitration_recovered()<=1U&&
            d2d_transport_ok())||fail("REG4_TRANSPORT");
}
static void reg4_preflight(void){
    if(TEST_JOINT<1U||TEST_JOINT>6U||NODE<1U||NODE>126U){printf("REG4P_BLOCKED,invalid_joint_or_node\n");return;}
    setvbuf(stdin,NULL,_IONBF,0);
    printf("DREG4P: timed motion-path transport preflight, read-only disabled-state snapshot.\n");
    printf("Keep continuous independent physical torque inhibition, rated supply, secured unloaded fixture, sole controller and independent cutoff. No writes or motion. Enter P to authorize.\n");
    fflush(stdout);
    unsigned n=0,ticks=100U;int first=0;
    for(;;){
        if(!n&&ticks>=100U){
            printf("REG4P_READY,joint=%u,node=%u\n",(unsigned)TEST_JOINT,(unsigned)NODE);
            fflush(stdout);ticks=0;
        }
        int ch=getchar();if(ch==EOF){clearerr(stdin);++ticks;vTaskDelay(1);continue;}
        if(ch=='\r'||ch=='\n'){if(n)break;continue;}
        if(!n)first=ch;
        if(n<2U)++n;
    }
    if(n!=1U||first!='P'){printf("REG4P_END,CANCELLED\n");return;}
    reg3_dynamic=true;reg4_timed_readonly=true;
    if(!d2d_bus_init()){printf("REG4P_END,STOPPED,reason=INIT\n");return;}
    bool entry=true;int64_t entry_deadline=now()+8000000LL;
    while(entry&&hb<3U&&now()<entry_deadline)entry=wait_idle(10);
    entry=entry&&hb>=3U&&disabled_snapshot_guard(reg4_clean);
    printf("REG4P_RESULT,ENTRY,%s,reason=%s\n",entry?"PASS":"BLOCKED",reason);
    bool ok=entry;
    unsigned groups=0,reads=0;
    int64_t max_read=0,max_group=0;
    static const uint16_t indices[]={0x606CU,0x6041U,0x6040U,0x260EU,0x60FFU,0x6064U,0x6078U,0x6079U};
    static const uint8_t widths[]={2,2,2,2,4,4,2,2};
    for(unsigned i=0;ok&&i<2000U;++i){
        int64_t start=now();
        for(unsigned j=0;j<8U;++j){
            uint32_t value=0;int64_t t=0,td=0,tr=0;
            if(!read_od(indices[j],0,widths[j],&value,now()+8000LL,&t,&td,&tr)){ok=false;break;}
            ++reads;if(tr-t>max_read)max_read=tr-t;
            if((j==0U&&value>3U&&value<65533U)||
               (j==1U&&value!=r3_snapshot[R3_SW])||
               (j==2U&&value!=r3_snapshot[R3_CW])||
               (j==3U&&value!=r3_snapshot[R3_ALARM])||(j==4U&&value!=0U)){
                bad_value=value;ok=fail("REG4_REGISTER_CHANGED");break;
            }
        }
        if(!ok||!reg4_clean()){ok=false;break;}
        ++groups;
        if(now()-start>max_group)max_group=now()-start;
        /* Vary release phase relative to existing drive heartbeat;
         * keep RX serviced and yield between groups. */
        if(!wait_idle(8U+i%7U)){ok=false;break;}
        if(i%50U==49U&&!disabled_snapshot_guard(reg4_clean)){ok=false;break;}
    }
    if(ok)ok=groups==2000U&&reads==16000U&&disabled_snapshot_guard(reg4_clean);
    /* Drain the console after the silent workload; no further CAN TX.
     * Preserve the measured latencies and capture final diagnostics after settling. */
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(50));
    D2dTxDiagnostic last=d2d_last_tx();
    D2dBusInfo info={0};bool snapshot=d2d_info(&info),quiet=d2d_bus_quiet();
    d2d_print_errors();d2d_print_arbitration();
    printf("REG4P_RESULT,W_FEEDBACK_ORDER,%s,groups=%u,reads=%u,max_read_us=%" PRId64 ",max_group_us=%" PRId64 "\n",ok?"PASS":"FAIL",groups,reads,max_read,max_group);
    printf("REG4P_LAST_TX,stage=%u,id=%03X,index=%04X\n",(unsigned)last.stage,(unsigned)last.id,(unsigned)failed_index);
    printf("REG4P_END,%s,tec=%u,rec=%u,errors=%u,drops=%u,arb=%" PRIu32 ",quiet=%u,reason=%s\n",
           ok&&snapshot&&quiet?"COMPLETE_READ_ONLY":"STOPPED",(unsigned)info.tec,(unsigned)info.rec,(unsigned)info.errors,(unsigned)info.drops,d2d_arbitration_recovered(),(unsigned)quiet,reason);
    printf("No motion release; read-only traffic only, no controller heartbeat TX.\n");
}
#endif

#ifdef DREG4W_IMAGE
/* Separate supervised bounded motion candidate. No general W menu,
 * no indefinite demand, no 500 RPM/live-change/restart authorization.
 * Existing W preparation, limits, feedback, zero/disable and fault
 * handling are retained. Passing is not production release. */
static void reg4_bounded_velocity(void){
    if(TEST_JOINT!=2U||NODE!=2U){printf("REG4W_BLOCKED,unreviewed_joint\n");return;}
    setvbuf(stdin,NULL,_IONBF,0);
    printf("DREG4W: supervised J2 bounded +100 motor RPM, at most 10s demand then zero and disable.\n");
    printf("Start from known cold disabled motor state. Verify M8025B rated supply, secure unloaded mounting, guarded rotation/travel clearance, sole CAN controller and tested independent motor-power cutoff at hand. Do not arm unless verified. Press 0 for ordinary early stop; use independent cutoff immediately on unexpected motion, lost feedback, controller reset or fault. Cut power after completion. Enter W to authorize once.\n");
    fflush(stdout);
    unsigned n=0,ticks=100U;int first=0;
    for(;;){
        if(!n&&ticks>=100U){
            printf("REG4W_READY,joint=%u,node=%u\n",(unsigned)TEST_JOINT,(unsigned)NODE);
            fflush(stdout);ticks=0;
        }
        int ch=getchar();if(ch==EOF){clearerr(stdin);++ticks;vTaskDelay(1);continue;}
        if(ch=='\r'||ch=='\n'){if(n)break;continue;}
        if(!n)first=ch;
        if(n<2U)++n;
    }
    if(n!=1U||first!='W'){printf("REG4W_EVIDENCE,CANCELLED\n");return;}
    w_manual=true;
    w_test();
    printf("REG4W_EVIDENCE,reached=%u,final_stage=%u,manual_stop=%u,timeout=%u; assess D08_W_END and physical observations before further motion.\n",
        (unsigned)w_manual_reached,w_stage,(unsigned)w_stop(),(unsigned)w_timeout_stop);
}
#endif

#ifdef DREG4K_IMAGE
/* Original active-mode stationary transport test: no logical enable or
 * nonzero demand. Independent physical inhibition remains mandatory. */
static void reg4_stationary(void){
    if(TEST_JOINT!=2U||NODE!=2U){printf("REG4K_END,BLOCKED\n");return;}
    setvbuf(stdin,NULL,_IONBF,0);
    unsigned n=0,ticks=100U;int first=0;
    for(;;){
        if(!n&&ticks>=100U){
            printf("REG4K_READY,joint=%u,node=%u\n",(unsigned)TEST_JOINT,(unsigned)NODE);
            fflush(stdout);ticks=0;
        }
        int ch=getchar();if(ch==EOF){clearerr(stdin);++ticks;vTaskDelay(1);continue;}
        if(ch=='\r'||ch=='\n'){if(n)break;continue;}
        if(!n)first=ch;
        if(n<2U)++n;
    }
    if(n!=1U||first!='K'){printf("REG4K_END,CANCELLED\n");return;}
    k_test();
    printf("REG4K_END,RETURNED\n");
}
#endif

#ifdef DREG3O_IMAGE
extern void reg_d05_offline_suite(void);
static void reg3_offline_suite(void){
    setvbuf(stdin,NULL,_IONBF,0);
    unsigned ticks=100U,n=0;int first=0;
    for(;;){
        if(!n&&ticks>=100U){
            printf("REG3O_READY,joint=%u,node=%u,physical_can_tx=0\n",(unsigned)TEST_JOINT,(unsigned)NODE);
            fflush(stdout);ticks=0;
        }
        int ch=getchar();
        if(ch==EOF){clearerr(stdin);++ticks;vTaskDelay(1);continue;}
        if(ch=='\r'||ch=='\n'){if(n)break;continue;}
        if(!n)first=ch;
        if(n<2U)++n;
    }
    if(n!=1U||first!='O'){printf("REG3O_END,CANCELLED\n");return;}
    printf("REG3O_BEGIN\n");
    reg_d05_offline_suite();
    d2d_simulate();
    d2d_simulate_heartbeat();
    d2d_simulate_trajectory();
    d2d_realtime_dryrun();
    r_offline_test();
    printf("REG3O_END,COMPLETE_OFFLINE,physical_can_tx=0\n");
}
#endif
#ifdef REG_DIAGNOSTIC_IMAGE
static void reg_diagnostic(void){
    setvbuf(stdin,NULL,_IONBF,0);
    unsigned count=0,ticks=100U;
    int first=0;
    for(;;){
        if(!count&&ticks>=100U){
            printf("%s_READY,joint=%u,node=%u\n",REG_DIAGNOSTIC_IMAGE,
                   (unsigned)TEST_JOINT,(unsigned)NODE);
            fflush(stdout);
            ticks=0;
        }
        int ch=getchar();
        if(ch==EOF){clearerr(stdin);++ticks;vTaskDelay(1);continue;}
        if(ch=='\r'||ch=='\n'){if(count)break;continue;}
        if(!count)first=ch;
        if(count<2U)++count;
    }
    if(count!=1U||first!='r'){
        printf("%s_END,CANCELLED\n",REG_DIAGNOSTIC_IMAGE);
        return;
    }
#if defined(DREG2R_IMAGE)
    a_position_test();
#elif defined(DREG3X_IMAGE)
    x_no_ack_test();
#elif defined(DREG3Y_IMAGE)
    y_loopback_test();
#elif defined(DREG3A_IMAGE)
    ar_before_reset();
#endif
    printf("%s_END,RETURNED\n",REG_DIAGNOSTIC_IMAGE);
    fflush(stdout);
}
#endif

void app_main(void){
#ifdef DREG4S_IMAGE
    d2d_run(12);return;
#endif
#ifdef DREG4V_IMAGE
    setvbuf(stdin,NULL,_IONBF,0);
    if(TEST_JOINT!=2U||NODE!=2U||!velocity_travel.stopping_reserve_raw||
       (int64_t)velocity_travel.upper_raw-velocity_travel.lower_raw<=2LL*velocity_travel.stopping_reserve_raw){
        printf("DREG4V_BLOCKED,reviewed_J2_travel_required\n");return;
    }
    if(!test_confirm_motion()){printf("DREG4V_END,CANCELLED\n");return;}
    w_manual=true;
    w_suite_active=true;
    w_test();
    printf("DREG4V_END,%s,sequence_complete=%u\n",w_suite_pass?"COMPLETE":"FAIL",(unsigned)w_suite_complete);
    fflush(stdout);
    return;
#endif
#ifdef DREG3A_IMAGE
    if(TEST_JOINT!=2U||NODE!=2U){printf("DREG3A_END,BLOCKED\n");return;}
    if(ar_retained.magic==AR_MAGIC){
        ar_after_reset();
        printf("DREG3A_END,RETURNED\n");
        fflush(stdout);
        return;
    }
#endif
#ifdef REG_DIAGNOSTIC_IMAGE
    reg_diagnostic();return;
#endif
#ifdef DREG4K_IMAGE
    reg4_stationary();return;
#endif
#ifdef DREG3O_IMAGE
    reg3_offline_suite();return;
#endif
#ifdef DREG4W_IMAGE
    reg4_bounded_velocity();return;
#endif
#ifdef DREG4P_IMAGE
    reg4_preflight();return;
#endif
#ifdef DREG3R_IMAGE
    reg3_readonly_campaign();return;
#endif
    setvbuf(stdin,NULL,_IONBF,0);
    if(ar_retained.magic==AR_MAGIC){ar_after_reset();return;}
    printf("\n===== D08: TIMING CHARACTERIZATION =====\n");
    printf("J%u node%u. t = read-only 2ms SDO benchmark; s = virtual six-joint scheduler and fault tests (no CAN); h = virtual heartbeat integration (no CAN); q = virtual moving trajectory (no CAN); j = real-clock stationary scheduler dry run (no CAN); u = supervised powered J2 stationary CAN timing; w = supervised low-speed velocity motion; k = stationary CAN TX stress; x = isolated no-ACK diagnostic; y = isolated real-driver self-reception regression; o = isolated two-board contention regression; g = inhibited velocity watchdog; r = offline recovery gate; a = cold read-only position interface; A = inhibited position PDO register acceptance; S = inhibited changed-target RPDO4/SYNC cache test; T = inhibited 500Hz changed-cache stream; F = inhibited missing/duplicate SYNC cache regression; U = inhibited controller-reset containment; z = sustained 500Hz paired read-only feedback; e = isolated synthetic CAN peer; l = isolated nominal CAN scheduler; f = isolated missing-feedback fault; b = inhibited hardware heartbeat and timed read-only SDO; p = read-only motion-limit preflight; i = inhibited cold-start configuration; c = guarded cold PRE-OP neutral cache; n = inhibited one-shot cache initialization; v = read-only post-write verification; m = existing locked streaming path.\n",(unsigned)TEST_JOINT,(unsigned)NODE);
    printf("Verify independent torque inhibition, secured fixture, rated supply, stop/brake and isolated controller. No heartbeat, NMT, RPDO, SYNC or SDO writes in t.\n");
    printf("10 bursts of 100 alternating position/status uploads at 2ms; guard/idle interval between bursts. Abort on first missing/late response or unexpected state.\n");
    printf("L = separate mode1 alarm-state read-only 2ms benchmark, same burst schedule; no configuration writes.\n");
    int c=0;unsigned n=0;
    for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(n)break;continue;}if(!n)c=ch;if(n<2U)++n;}
    if(n!=1U)return;
    if(c=='o'){
        printf("D08-O: TWO ESP32s/transceivers only, all motor power OFF and motor CAN cables physically disconnected, correctly terminated isolated 1 Mbit/s bus. Enter P on peer first, wait READY, then C on controller. Confirm physical isolation before choosing role. No actuator commands.\n");
        fflush(stdout);unsigned count=0;int first=0;
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(count)break;continue;}if(!count)first=ch;if(count<2U)++count;}
        if(count==1U&&first=='P')o_peer();else if(count==1U&&first=='C')o_controller();else printf("D08_O_CANCELLED\n");return;
    }
    if(c=='y'){
        printf("D08-Y: MOTOR POWER OFF and motor CAN cable physically disconnected. ESP32/transceiver only, correctly terminated isolated bus, no other CAN node. Self-reception transmits real CAN frames; no actuator may be connected. Confirm Y to start automatic 12000-frame regression.\n");
        fflush(stdout);unsigned count=0;int first=0;
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(count)break;continue;}if(!count)first=ch;if(count<2U)++count;}
        if(count==1U&&first=='Y')y_loopback_test();else printf("D08_Y_CANCELLED\n");return;
    }
    if(c=='x'){
        printf("D08-X: power OFF motor and physically isolate its CAN connector before this test; ESP32/transceiver only with correct bus termination. One read-only SDO, intentionally no ACK. Confirm X.\n");
        fflush(stdout);unsigned count=0;int first=0;
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(count)break;continue;}if(!count)first=ch;if(count<2U)++count;}
        if(count==1U&&first=='X')x_no_ack_test();else printf("D08_X_CANCELLED\n");return;
    }
    if(c=='s'){d2d_simulate();return;}
    if(c=='h'){d2d_simulate_heartbeat();return;}
    if(c=='q'){d2d_simulate_trajectory();return;}
    if(c=='j'){d2d_realtime_dryrun();return;}
    if(c=='e'){d2d_hil_peer();return;}
    if(c=='l'){d2d_hil_controller(false);return;}
    if(c=='f'){d2d_hil_controller(true);return;}
    if(c=='m'){d2d_run(8);return;}
    if(c=='r'){r_offline_test();return;}
    if(c=='R'){
#if defined(D08_REVIEWED_RECOVERY_FIXTURE) && D08_REVIEWED_RECOVERY_FIXTURE == 1
        if(TEST_JOINT!=2U||NODE!=2U){printf("D08_R_HW_BLOCKED_JOINT\n");return;}
        printf("D08-R hardware candidate: independent physical torque inhibition throughout and verified independent emergency cutoff mandatory. Zero-demand watchdog reproduction, single disable-only SDO, verify disabled state, then heartbeat recovery to PRE-OP. Never run on an unreviewed fixture. Confirm R only after independent fixture verification.\n");
        fflush(stdout);
        unsigned count=0;int first=0;
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(count)break;continue;}if(!count)first=ch;if(count<2U)++count;}
        if(count==1U&&first=='R')r_hardware_test();else printf("D08_R_HW_CANCELLED\n");
#else
        printf("D08_R_HW_BLOCKED: independent recovery fixture not reviewed; no CAN initialized.\n");
#endif
        return;
    }
    if(c=='z'){
        if(TEST_JOINT!=2U||NODE!=2U){printf("D08_Z_BLOCKED_JOINT\n");return;}
        printf("D08-Z: cold disabled J2, secured unloaded fixture, clear area, rated supply, sole CAN controller. 5000 consecutive 2ms cycles, two read-only SDO uploads each. No downloads, heartbeat TX, NMT, PDO, SYNC or enable. Do not handle the actuator while powered. Confirm Z only with verified safe stationary bench state.\n");
        fflush(stdout);
        unsigned count=0;int first=0;
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(count)break;continue;}if(!count)first=ch;if(count<2U)++count;}
        if(count==1U&&first=='Z')z_test();else printf("D08_Z_CANCELLED\n");
        return;
    }
    if(c=='U'){
        if(TEST_JOINT!=2U||NODE!=2U){printf("D08_AR_BLOCKED_JOINT\n");return;}
        printf("D08-AR: continuous independently verified physical torque inhibition with CAN alive mandatory throughout, including controller reboot. Secured unloaded fixture, rated supply, sole controller, independent cutoff. Stage one +16 raw target without SYNC, deliberately restart ESP32, observe passive watchdog and read-only cache/state; no automatic heartbeat restoration or enable. Keep inhibition until safe shutdown. Enter U to authorize entire two-stage test; otherwise cancel.\n");
        fflush(stdout);unsigned count=0;int first=0;
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(count)break;continue;}if(!count)first=ch;if(count<2U)++count;}
        if(count==1U&&first=='U')ar_before_reset();else printf("D08_AR_CANCELLED\n");
        return;
    }
    if(c=='F'){
        if(TEST_JOINT!=2U||NODE!=2U){printf("D08_AF_BLOCKED_JOINT\n");return;}
        printf("D08-AF: independent continuous physical torque inhibition with CAN alive mandatory. Secured unloaded fixture, rated supply, sole controller, independent cutoff. Known disabled cold or warm baseline. Stage +16 raw counts and withhold SYNC for 100ms, replace with +8, verify cache after SYNC and one duplicate SYNC, restore neutral. No enable or CW writes. Enter F only with all safeguards verified; otherwise cancel.\n");
        fflush(stdout);unsigned count=0;int first=0;
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(count)break;continue;}if(!count)first=ch;if(count<2U)++count;}
        if(count==1U&&first=='F')af_test();else printf("D08_AF_CANCELLED\n");
        return;
    }
    if(c=='T'){
        if(TEST_JOINT!=2U||NODE!=2U){printf("D08_AT_BLOCKED_JOINT\n");return;}
        printf("D08-AT: continuous independently verified physical torque inhibition with CAN alive mandatory throughout. Secured unloaded fixture, rated supply, sole controller, independent cutoff. Warm disabled mode7 or known mode1 baseline. 5000 changing raw cache targets within +1..+16 counts at 2ms, matched TPDO4 before each SYNC; final cache readback and neutral restoration. No enable or CW writes, no physical movement intended. Enter T only if safeguards verified; otherwise cancel.\n");
        fflush(stdout);unsigned count=0;int first=0;
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(count)break;continue;}if(!count)first=ch;if(count<2U)++count;}
        if(count==1U&&first=='T')at_test();else printf("D08_AT_CANCELLED\n");
        return;
    }
    if(c=='S'){
        if(TEST_JOINT!=2U||NODE!=2U){printf("D08_AS_BLOCKED_JOINT\n");return;}
        printf("D08-AS: independent continuous physical torque inhibition with CAN alive is mandatory. Secured unloaded fixture, rated supply, sole controller, accessible independent cutoff. Warm disabled mode1 AP profile or cold disabled mode1; only exact disabled known heartbeat timeout may recover. Mode7 configuration, one +16 raw cache marker then neutral, matched TPDO4 and one SYNC each. No enable or CW writes. No physical movement intended. Enter S only if all safeguards verified; otherwise cancel.\n");
        fflush(stdout);unsigned count=0;int first=0;
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(count)break;continue;}if(!count)first=ch;if(count<2U)++count;}
        if(count==1U&&first=='S')as_test();else printf("D08_AS_CANCELLED\n");
        return;
    }
    if(c=='A'){
        if(TEST_JOINT!=2U||NODE!=2U){printf("D08_AP_BLOCKED_JOINT\n");return;}
        printf("D08-AP: RPDO1/RPDO2 REGISTER ACCEPTANCE ONLY. Independently verified continuous physical torque inhibition while CAN remains alive is mandatory; cutoff alone is not inhibition. Secured unloaded fixture, rated supply, independent cutoff, sole controller, verified disabled operational mode1. Exactly two PDOs: CW0002/fresh neutral cache, then same neutral cache with lower profile speed. After full entry checks, maintain 100ms controller heartbeat through both PDO checks and 20 seconds of disabled supervision. No enable or trigger, NMT, SDO writes or SYNC. No power cycle between stages. No recovery from faults. Enter A only if every prerequisite is verified; otherwise cancel.\n");
        fflush(stdout);unsigned count=0;int first=0;
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(count)break;continue;}if(!count)first=ch;if(count<2U)++count;}
        if(count==1U&&first=='A')ap_test();else printf("D08_AP_CANCELLED\n");
        return;
    }
    if(c=='a'){
        if(TEST_JOINT!=2U||NODE!=2U){printf("D08_A_BLOCKED_JOINT\n");return;}
        printf("D08-A: cold disabled J2 position interface SDO uploads only. No NMT, heartbeat TX, downloads, RPDO, SYNC or enable. Motor must be safely power-cycled from previous fault with secured unloaded fixture, rated supply, clear area and sole controller. Do not handle the actuator while powered. Enter A only with verified safe stationary bench state; otherwise cancel.\n");
        fflush(stdout);
        unsigned count=0;int first=0;
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(count)break;continue;}if(!count)first=ch;if(count<2U)++count;}
        if(count==1U&&first=='A')a_position_test();else printf("D08_A_CANCELLED\n");
        return;
    }
    if(c=='g'){
        if(TEST_JOINT!=2U||NODE!=2U){printf("D08_G_BLOCKED_JOINT\n");return;}
        printf("D08-G: mode3 zero-demand enable then heartbeat withdrawal. G = original SDO observation; P = 3.2s passive capture with no application CAN TX, then read-only snapshot. Independent physical torque inhibition throughout, secured unloaded fixture, rated supply, sole controller and independent cutoff required. No nonzero command, no heartbeat restoration or restart. Cut power immediately on unexpected movement/fault beyond expected watchdog. Confirm G or P only when all safeguards verified.\n");
        fflush(stdout);
        unsigned count=0;int first=0;
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(count)break;continue;}if(!count)first=ch;if(count<2U)++count;}
        if(count==1U&&(first=='G'||first=='P')){g_passive=first=='P';g_test();}else printf("D08_G_CANCELLED\n");
        return;
    }
    if(c=='k'){
        if(TEST_JOINT!=2U||NODE!=2U){printf("D08_K_BLOCKED_JOINT\n");return;}
        printf("D08-K: stationary J2 CAN stress, same W read order, 500 groups of eight SDOs, 100ms heartbeat, 8ms SDO budget. Existing warm configuration with CW0002, zero demand, fresh neutral cache. No RPDO/SYNC/enable. Secured unloaded actuator, verified independent torque inhibition, rated supply, sole controller and independent cutoff required. K = original 4000 reads; A = 16000 reads with phase sweep and one classified arbitration-only retry per read. P = passive startup observer only, no application TX. T = cold read-only phase-targeted arbitration probe, no configuration or heartbeat TX. Confirm K, A, P or T only when all safeguards verified.\n");
        fflush(stdout);
        unsigned count=0;int first=0;
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(count)break;continue;}if(!count)first=ch;if(count<2U)++count;}
        if(count==1U&&first=='T')ka_phase_test();
        else if(count==1U&&first=='P')k_startup_probe();
        else if(count==1U&&(first=='K'||first=='A')){k_arb=first=='A';k_test();}else printf("D08_K_CANCELLED\n");
        return;
    }
    if(c=='w'){
        if(!w_motion_release){printf("D08_W_BLOCKED,WL-PANIC-01; motion qualification pending driver investigation. No CAN initialized.\n");return;}
        if(TEST_JOINT!=2U||NODE!=2U){printf("D08_W_BLOCKED_JOINT\n");return;}
        printf("D08-W INTENTIONAL MOTION: J2 only, unloaded securely mounted motor, clear guarded rotation area, no arm/load, rated supply, sole CAN controller and verified independent cutoff within reach. ±30 motor rpm, zero-speed enable, forward/zero/reverse/zero/halt/disable. Keep operator at cutoff; cut power immediately on unexpected movement, overspeed, fault or STOPPED, and after completion. Confirm W for original test or s for +100 motor rpm up to 10 seconds, 0 to stop (ordinary zero velocity command, not emergency stop). V selects bounded 500 rpm; C selects supervised continuous 500 rpm until 0; L selects live changes using keys 1=100, 2=250, 5=500, 0=stop. All require separate physical-stop confirmation. Warm start only from verified stationary known state; no forced reset. Confirm only with all safeguards; otherwise cancel.\n");
        fflush(stdout);
        unsigned count=0;int first=0;
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(count)break;continue;}if(!count)first=ch;if(count<2U)++count;}
        if(count==1U&&(first=='V'||first=='C'||first=='L'||first=='A')){
            const bool continuous=first!='V';
            /* Operator reports a secured bench, checked wiring and added emergency
             * power cutoff; local verification remains mandatory before arming. */
            printf("D08-W%s: 500 MOTOR rpm, %s, 0 requests ordinary stop. Confirm independently rated emergency power cutoff tested at standstill, within reach and independent of ESP32/CAN; secured unloaded actuator, guarded free rotation, rated supply and sole CAN controller. Continuous operation must be attended; monitor motor/supply temperature. Do not arm if any condition is unverified. Enter %c to certify all conditions locally.\n",first=='A'?"A":(first=='L'?"L":(continuous?"C":"V")),(first=='L'||first=='A')?"60 s maximum live demand":(continuous?"no fixed run duration":"8 s maximum nonzero demand"),first);
            fflush(stdout);unsigned n=0;int ch0=0;
            for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(n)break;continue;}if(!n)ch0=ch;if(n<2U)++n;}
            if(n!=1U||ch0!=first){printf("D08_WV_WC_CANCELLED\n");return;}
            w_auto=first=='A';w_live_changes=first=='L'||w_auto;w_continuous=continuous;w_high_speed=true;w_manual=true;
            if(w_auto){printf("Automatic WL regression, 500/250/100/500 RPM, verified dwell; 0 requests terminal stop.\n");fflush(stdout);}
            else if(w_live_changes){printf("Live commands: 1=100, 2=250, 5=500 motor RPM; 0=terminal normal stop. Wait for each speed to settle. Initial target 500. Live demand limited to 60s then ordinary zero/disable sequence; only one classified read arbitration retry per run.\n");fflush(stdout);}
            w_test();return;
        }
        if(count!=1U||(first!='W'&&first!='s')){printf("D08_W_CANCELLED\n");return;}
        w_manual=first=='s';
        w_test();return;
    }
    if(c=='u'){
        if(TEST_JOINT!=2U||NODE!=2U){printf("D08_U_BLOCKED_JOINT\n");return;}
        printf("D08-U: powered unloaded actuator test; RPDO4 may energize the drive. Secure motor, no attached arm/load, clear free-rotation exclusion area, rated supply, sole CAN controller and verified independent motor-power cutoff within operator reach. No intentional movement; cutoff immediately on unexpected torque/motion, abnormal sound or fault. Start only after cold power cycle. No explicit enable or changed target. Enter U only if all bench safeguards verified, otherwise cancel.\n");
        fflush(stdout);
        unsigned count=0;int first=0;
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(count)break;continue;}if(!count)first=ch;if(count<2U)++count;}
        if(count!=1U||first!='U'){printf("D08_U_CANCELLED\n");return;}
        u_test();return;
    }
    if(c!='t'&&c!='L'&&c!='n'&&c!='v'&&c!='b'&&c!='p'&&c!='i'&&c!='c')return;
    if(c=='L'&&(TEST_JOINT!=2U||NODE!=2U)){printf("D08_L_BLOCKED_JOINT\n");return;}
    mode1_benchmark=c=='L';
    if(TEST_JOINT!=2U||NODE!=2U){printf("D08_BLOCKED: reviewed J2/node2 baseline only.\n");return;}
    if(c=='c'){
        printf("D08-C: one neutral-cache SDO write from fresh actual position, exact PRE-OP D08-I state only. No movement intended; unexpected torque/motion possible. Only secured unloaded actuator, no attached arm/load, clear exclusion area and locally accessible independent motor power cutoff. Operator remains at cutoff; disconnect immediately on unexpected motion. No enable, heartbeat TX, NMT, RPDO, SYNC or save. Enter C only if these conditions are verified; otherwise cancel.\n");
        fflush(stdout);
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n')continue;if(ch!='C'){printf("D08_C_CANCELLED\n");return;}break;}
        init_only=true;cold_cache_only=true;init_preop_requested=true;init_fast_hb=true;
        can_twai_init(&bus);
        bool ok=cold_cache_initialize();
        can_twai_print_status();
        printf("D08_C_END,%s,attempted=%u,ack=%u,samples=%u,initialized=%08" PRIX32 ",last_cache=%08" PRIX32 ",last_actual=%08" PRIX32 ",last_index=%04X,reason=%s\n",
            ok?"COMPLETE_REGISTER_ONLY":"STOPPED",(unsigned)cold_cache_attempted,(unsigned)cold_cache_ack,
            cold_cache_samples,neutral_value,cache,actual,(unsigned)failed_index,reason);
        printf("No motion authorization, no automatic retry/recovery. Cache may be changed on failure. Actual mode and physical motion limits not qualified. Do not start streaming.\n");return;
    }
    if(c=='i'){
        printf("D08-I: configuration ONLY. Three volatile writes after verified PRE-OP. No target/controlword/enable, heartbeat TX, NMT START, RPDO, SYNC or save. Independent physical torque inhibition, rated supply, secured unloaded fixture, independent stop/brake and isolated controller required. If any prerequisite is unverified cancel. Enter I only if independently verified.\n");
        fflush(stdout);
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n')continue;if(ch!='I'){printf("D08_I_CANCELLED\n");return;}break;}
        init_only=true;can_twai_init(&bus);
        bool ok=init_configuration();
        can_twai_print_status();
        printf("D08_I_END,%s,attempted=%u,ack=%u,verified=%u,preop_hb=%u,hb_gap_min_us=%" PRId64 ",hb_gap_max_us=%" PRId64 ",last_index=%04X,bad_value=%08" PRIX32 ",reason=%s\n",
            ok?"CONFIG_READBACK_ONLY":"STOPPED",init_writes,init_acks,init_verified,init_preop_hb,
            init_gap_min,init_gap_max,(unsigned)failed_index,bad_value,reason);
        printf("Target remains uninitialized; actual mode and motion readiness NOT VERIFIED. No automatic recovery or advance. Maintain independent inhibition and verify state after any failure.\n");return;
    }
    if(c=='p'){
        printf("D08-P: read-only configured limits and feedback; maintain secured fixture, rated supply, independent stop and isolated controller. No heartbeat recovery or writes.\n");
        can_twai_init(&bus);preflight();return;
    }
    if(c=='b'){
        printf("D08-B: heartbeat recovery may change internal drive state. Verify continuous independent physical torque inhibition, secured unloaded fixture, rated supply, independent stop/brake and no other controller. No target, enable, mode, NMT, RPDO or SYNC. Enter B only if every prerequisite is independently verified; otherwise cancel.\n");
        fflush(stdout);
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n')continue;if(ch!='B'){printf("D08_B_CANCELLED\n");return;}break;}
        hardware_hb=true;
        if(!d2d_bus_init()){printf("D08_B_STOPPED,reason=TIMED_INIT\n");return;}
        bool ok=hardware_benchmark();
        hardware_final_info=d2d_info(&hardware_after);
        if(!hardware_final_info||hardware_after.tec||hardware_after.rec||
           hardware_after.errors||hardware_after.drops||!d2d_transport_ok()){
            fail("B_FINAL_BUS");ok=false;
        }
        hardware_quiet=d2d_bus_quiet();
        if(!hardware_quiet){fail("B_QUIET_FAILED");ok=false;}
        hardware_report(ok);return;
    }
    neutral_only=c=='n';verify_only=c=='v';
    if(verify_only){
        printf("D08-V: read-only verification of previously acknowledged cache write. Maintain independent physical torque inhibition and all bench safeguards. No SDO downloads, heartbeat, NMT, RPDO or SYNC. Not a motion-readiness test.\n");
        can_twai_init(&bus);
        bool ok=can_backend_valid(&bus)&&neutral_verify();
        can_twai_print_status();neutral_report(ok);
        return;
    }
    if(neutral_only){
        printf("D08-N: one 607A download of freshly read actual position under exact disabled alarm baseline. A register write may have internal effects. Do not proceed without independently verified continuous physical torque inhibition, secured unloaded fixture, rated supply, independent stop/brake and no other controller. No heartbeat, NMT, RPDO, SYNC, enable or mode writes.\n");
        printf("Enter N only if all physical prerequisites are independently verified; any other non-newline key cancels.\n");
        fflush(stdout);
        for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n')continue;if(ch!='N'){printf("D08_N_CANCELLED\n");return;}break;}
        can_twai_init(&bus);
        bool ok=can_backend_valid(&bus)&&neutral_initialize();
        can_twai_print_status();neutral_report(ok);
        return;
    }
    can_twai_init(&bus);
    bool ok=can_backend_valid(&bus)&&benchmark();
    can_twai_print_status();
    stats("REQUEST_TO_RX_US",latency,valid);stats("REQUEST_TO_TX_DONE_US",tx_latency,valid);
    stats("RELEASE_DELAY_US",release_late,valid);
    int64_t delta=(int64_t)cache-(int64_t)actual;
    printf("D08_T_BASELINE,cache=%08" PRIX32 ",actual=%08" PRIX32 ",raw_difference=%" PRId64 "\n",cache,actual,delta);
    printf("D08_T_DETAIL,last_index=%04X,bad_value=%08" PRIX32 ",bad_id=%03X,bad_dlc=%u,data=",(unsigned)failed_index,bad_value,(unsigned)bad_id,(unsigned)bad_dlc);
    for(unsigned i=0;i<bad_dlc&&i<8U;i++)printf("%02X",(unsigned)bad_data[i]);
    putchar('\n');
    if(mode1_benchmark)printf("D08_L_CONFIG,snapshot=%u,mode=1,rpdo4_type=%" PRIu32 ",sync_control=%" PRIu32 ",entry_cache=%08" PRIX32 "\n",(unsigned)mode1_snapshot,mode1_rpdo_type,mode1_sync_control,mode1_cache);
    printf("%s,%s,attempted=%u,valid=%u,deadline_or_read_fail=%u,hb=%u,tpdo1=%u,tpdo3=%u,reason=%s\n",
           mode1_benchmark?"D08_L_END":"D08_T_END",
           ok?"COMPLETE_READ_ONLY":"STOPPED",attempted,valid,late,hb,pdo1,pdo3,reason);
    printf("SDO timing only; no PDO/SYNC streaming, physical motion, or six-node qualification inferred. No automatic advance.\n");
}
