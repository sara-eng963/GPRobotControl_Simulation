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
#include "esp_timer.h"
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
    if(!hardware_hb)return can_backend_receive(&bus,f);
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
        if(init_only){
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
    return (last_hb&&now()-last_hb<=(init_only&&!init_fast_hb?1350000LL:350000LL))||fail("HEARTBEAT_NOT_FRESH");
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
    if(hardware_hb){
        if(!d2d_send(&f,deadline,done))return fail("B_TIMED_TX");
    }else{
        if(can_backend_send(&bus,&f)!=CAN_BACKEND_OK)return fail("TX_BACKEND");
        *done=now();
    }
    if(*done>=deadline)return fail("TX_DEADLINE");
    while(now()<deadline){
        CanBackendResult q=receive_frame(&f);
        if(q==CAN_BACKEND_WOULD_BLOCK){
            if(hardware_hb)(void)d2d_wait(deadline);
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
static bool benchmark(void){
    if(!wait_idle(1200)||hb<3U||!fresh()||!baseline())return fail("ENTRY");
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
        if(!wait_idle(30)||!fresh()||!baseline())return false;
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
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D08: TIMING CHARACTERIZATION =====\n");
    printf("J%u node%u. t = read-only 2ms SDO benchmark; s = virtual six-joint scheduler and fault tests (no CAN); h = virtual heartbeat integration (no CAN); q = virtual moving trajectory (no CAN); j = real-clock stationary scheduler dry run (no CAN); e = isolated synthetic CAN peer; l = isolated nominal CAN scheduler; f = isolated missing-feedback fault; b = inhibited hardware heartbeat and timed read-only SDO; p = read-only motion-limit preflight; i = inhibited cold-start configuration; c = guarded cold PRE-OP neutral cache; n = inhibited one-shot cache initialization; v = read-only post-write verification; m = existing locked streaming path.\n",(unsigned)TEST_JOINT,(unsigned)NODE);
    printf("Verify independent torque inhibition, secured fixture, rated supply, stop/brake and isolated controller. No heartbeat, NMT, RPDO, SYNC or SDO writes in t.\n");
    printf("10 bursts of 100 alternating position/status uploads at 2ms; guard/idle interval between bursts. Abort on first missing/late response or unexpected state.\n");
    int c=0;unsigned n=0;
    for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(n)break;continue;}if(!n)c=ch;if(n<2U)++n;}
    if(n!=1U)return;
    if(c=='s'){d2d_simulate();return;}
    if(c=='h'){d2d_simulate_heartbeat();return;}
    if(c=='q'){d2d_simulate_trajectory();return;}
    if(c=='j'){d2d_realtime_dryrun();return;}
    if(c=='e'){d2d_hil_peer();return;}
    if(c=='l'){d2d_hil_controller(false);return;}
    if(c=='f'){d2d_hil_controller(true);return;}
    if(c=='m'){d2d_run(8);return;}
    if(c!='t'&&c!='n'&&c!='v'&&c!='b'&&c!='p'&&c!='i'&&c!='c')return;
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
    printf("D08_T_END,%s,attempted=%u,valid=%u,deadline_or_read_fail=%u,hb=%u,tpdo1=%u,tpdo3=%u,reason=%s\n",
           ok?"COMPLETE_READ_ONLY":"STOPPED",attempted,valid,late,hb,pdo1,pdo3,reason);
    printf("SDO timing only; no PDO/SYNC streaming, physical motion, or six-node qualification inferred. No automatic advance.\n");
}
