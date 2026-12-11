/* D05: bounded single-actuator AVATAR M8025B stationary bench test.
 * Not a safety-rated controller. No trajectory, position trigger, automatic
 * re-enable, NMT Start, SYNC, fault-reset, origin or persistent save.
 * Actual mode 6061 remains unverified; this is not production authorization.
 * Local independent physical inhibition is required for staging and a
 * verified external stop is required for the deliberate energized stage.
 */
#include "test_console.h"
#include "motor_test_inhibited_session.h"
#include <string.h>

#define POS_GUARD 64LL
#define NEUTRAL_GUARD 4LL
#define SPEED_GUARD 10
#define CURRENT_GUARD 14000U
#define BENCH_SPEED_RPM 10U
#define BENCH_ACCEL_RPM_S 100U
static uint32_t neutral=0;
static bool enable_attempted=false,disable_attempted=false;
static bool enable_ok=false,hold_ok=false,stop_ok=false,disable_ok=false,fault_ok=false,staged=false;
static bool sdo_known=true;
static unsigned hb_initial=0;
static int64_t hold_deadline=0;

static int64_t distance(uint32_t a,uint32_t b){
    int32_t x=0,y=0;
    memcpy(&x,&a,sizeof x);memcpy(&y,&b,sizeof y);
    int64_t d=(int64_t)x-y;return d<0?-d:d;
}
static int32_t speed_signed(uint32_t v){
    return v<=0x7FFFU?(int32_t)v:(int32_t)v-65536;
}
static bool rd(uint16_t idx,uint8_t width,uint32_t *v){
    if(hold_deadline&&esp_timer_get_time()>=hold_deadline)return prep_fail("HOLD_DEADLINE");
    if(!prep_read_object(idx,0,width,v)){sdo_known=false;return false;}
    return true;
}
static bool eq(uint16_t idx,uint8_t width,uint32_t expected){
    uint32_t v=0;
    if(!rd(idx,width,&v))return false;
    if(v!=expected){
        printf("MISMATCH,%04X,actual=%08" PRIX32 ",expected=%08" PRIX32 "\n",(unsigned)idx,v,expected);
        return prep_fail("READBACK_MISMATCH");
    }
    return true;
}
static bool wr32(uint16_t idx,uint32_t v){
    CanFrame f={0};
    /* Only staged neutral targets and volatile position profile. */
    if(idx!=0x607A && idx!=0x60FF && idx!=0x6081 && idx!=0x6083)return false;
    if(!canopen_sdo_build_write_u32(NODE,idx,0,v,&f)||
       !prep_exchange(&f,idx,0,0,true,NULL)){sdo_known=false;return false;}
    return eq(idx,4,v);
}
static bool control(uint16_t word){
    CanFrame f={0};
    if(word!=0x000F && word!=0x0002 && word!=0x0000)return false;
    if(!canopen_sdo_build_write_u16(NODE,0x6040,0,word,&f)||
       !prep_exchange(&f,0x6040,0,0,true,NULL)){sdo_known=false;return false;}
    return true;
}
static bool common(uint32_t alarm){
    if(!eq(0x2615,2,NODE)||!eq(0x260E,2,alarm)||!eq(0x6060,1,1U)||
       !eq(0x1017,2,100U)||!prep_read_eq(0x1016,1,4,0x007F07D0U)){
        return false;
    }
    return true;
}
static bool neutral_config(uint32_t alarm){
    uint32_t pos=0,speed=0;
    return common(alarm)&&eq(0x6040,2,0U)&&eq(0x6041,2,0x0434U)&&
        eq(0x607A,4,neutral)&&eq(0x60FF,4,0U)&&
        eq(0x6081,4,BENCH_SPEED_RPM)&&eq(0x6083,4,BENCH_ACCEL_RPM_S)&&
        rd(0x6064,4,&pos)&&rd(0x606C,2,&speed)&&
        distance(pos,neutral)<=NEUTRAL_GUARD&&
        speed_signed(speed)>=-1&&speed_signed(speed)<=1;
}
static bool begin_heartbeat(void){
    bool preop=false,relatched=false;
    unsigned received=0;
    CanFrame hb={0};
    if(!canopen_heartbeat_build(127U,CANOPEN_HEARTBEAT_OPERATIONAL,&hb)||!prep_drain())return false;
    int64_t next=esp_timer_get_time(),last=0;
    for(unsigned i=0;i<30U;i++){
        if(!prep_monitor(next,&preop,&relatched,last,&received)||relatched)return prep_fail("RECOVERY_RX_STATE");
        int64_t now=esp_timer_get_time();
        if(now-next>20000||(i&&now-last<75000))return prep_fail("RECOVERY_HB_DEADLINE");
        prep_trace("CONTROLLER_HB_TX_REQUEST",&hb);
        if(can_backend_send(&prep_bus,&hb)!=CAN_BACKEND_OK)return prep_fail("RECOVERY_HB_TX");
        last=esp_timer_get_time();
        prep_trace("CONTROLLER_HB_TX_DONE",&hb);
        ++hb_initial;next+=100000;
    }
    if(received<20U||!preop)return prep_fail("RECOVERY_NOT_OBSERVED");
    prep_require_preop=true;prep_hb=hb;prep_next_hb=next;
    prep_session_end=esp_timer_get_time()+8000000;
    prep_keepalive=true;
    return true;
}
/* Each observation is raw diagnostic evidence, not a physical safety limit.
 * A local independent cutoff is mandatory; CAN SDO can stall or fail. */
static bool observe(uint16_t expected_cw,uint16_t expected_sw,unsigned samples){
    for(unsigned i=0;i<samples;i++){
        uint32_t sw=0,pos=0,vel=0,cur=0,alarm=0;
        if(!eq(0x6040,2,expected_cw)||!rd(0x6041,2,&sw)||
           !rd(0x6064,4,&pos)||!rd(0x606C,2,&vel)||
           !rd(0x6078,2,&cur)||!rd(0x260E,2,&alarm))return false;
        if(sw!=expected_sw||alarm||distance(pos,neutral)>POS_GUARD||
           speed_signed(vel)<-SPEED_GUARD||speed_signed(vel)>SPEED_GUARD||
           cur>CURRENT_GUARD)return prep_fail("FUNCTIONAL_SAMPLE_LIMIT");
    }
    return true;
}
static void report(const char *name,bool ok){
    printf("RESULT,D05.%s,%s\n",name,ok?"PASS_REGISTER_AND_RAW_FEEDBACK":"FAIL_OR_BLOCKED");
}
static bool wait_alarm(void){
    prep_keepalive=false;prep_require_preop=false;
    int64_t end=esp_timer_get_time()+3500000;
    unsigned alarm_hb=0;
    while(esp_timer_get_time()<end){
        CanFrame rx={0};CanBackendResult rc=can_backend_receive(&prep_bus,&rx);
        if(rc==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(rc!=CAN_BACKEND_OK||prep_is_sdo(&rx)||prep_forbidden_frame(&rx))return false;
        if(rx.id==canopen_heartbeat_id(NODE)){
            prep_trace("FAULT_OBSERVATION",&rx);
            if(rx.data[0]==4U)++alarm_hb;
            else if(alarm_hb)return false;
        }
    }
    return alarm_hb>=3U&&eq(0x260E,2,0x20U)&&eq(0x6040,2,0U)&&eq(0x6041,2,0x0434U);
}
/* The second local confirmation is a physical safety boundary, not
 * a serial pause while enabled. Drain the bounded RX queue while waiting,
 * reject any unexpected state or other controller, and send nothing. */
static bool arm_confirm(void){
    int64_t end=esp_timer_get_time()+60000000LL,last=esp_timer_get_time();
    unsigned count=0;int first=0;
    fflush(stdout);
    while(esp_timer_get_time()<end){
        for(unsigned i=0;i<32U;i++){
            CanFrame f={0};CanBackendResult rc=can_backend_receive(&prep_bus,&f);
            if(rc==CAN_BACKEND_WOULD_BLOCK)break;
            if(rc!=CAN_BACKEND_OK)return prep_fail("ARM_WAIT_RX");
            if(f.id!=canopen_heartbeat_id(NODE)||f.dlc!=1||f.data[0]!=4U){
                prep_trace("ARM_WAIT_UNEXPECTED",&f);
                return prep_fail("ARM_WAIT_STATE");
            }
            last=esp_timer_get_time();
        }
        if(esp_timer_get_time()-last>300000)return prep_fail("ARM_WAIT_HEARTBEAT");
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){
            if(!count)continue;
            return count==1U&&first=='r';
        }
        if(!count)first=c;
        if(count<2U)++count;
    }
    return prep_fail("ARM_WAIT_TIMEOUT");
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D05: AVATAR M8025B STATIC FUNCTIONAL SEQUENCE =====\n");
    printf("Single unloaded secured M8025B node2 only. Confirm measured nameplate supply, brake arrangement, bounded travel, verified independent power/torque cutoff and exclusion zone.\n");
    printf("Stage 1: maintain independent physical torque inhibition. No enable, heartbeat recovery or motion. Volatile 10 RPM profile / 100 RPM/s, zero velocity and fresh absolute cache.\n");
    printf("Type r then Enter for inhibited staging, otherwise cancel.\n");
    if(NODE!=2U||!test_confirm_run())return;
    can_twai_init(&prep_bus);
    uint32_t v=0,position=0,voltage=0;
    if(!can_backend_valid(&prep_bus)||!prep_observe_state(4U)||
       !common(0x20U)||!eq(0x6040,2,0U)||!eq(0x6041,2,0x0434U)||
       !rd(0x6079,2,&voltage)||!rd(0x6064,4,&position)||
       !rd(0x606C,2,&v)||speed_signed(v)<-1||speed_signed(v)>1)goto finish;
    printf("SUPPLY_RAW,%04" PRIX32 " (terminal voltage must be independently verified)\n",voltage);
    if(!wr32(0x60FF,0U)||!wr32(0x6081,BENCH_SPEED_RPM)||
       !wr32(0x6083,BENCH_ACCEL_RPM_S)||!rd(0x6064,4,&neutral)||
       !wr32(0x607A,neutral)||!neutral_config(0x20U))goto finish;
    staged=true;
    printf("STAGING_PASS,neutral=%08" PRIX32 "\n",neutral);
    printf("Stage 2: deliberate energized bench test, no travel commanded. Only release inhibition under approved bench procedure with independent stop ready and no one in motion zone.\n");
    printf("Type r then Enter to arm once. All subsequent commands automatic, no pauses. Otherwise cancel and keep inhibited.\n");
    if(!arm_confirm())goto finish;
    if(!prep_drain()||!prep_observe_state(4U)||!neutral_config(0x20U)||
       !begin_heartbeat()||!neutral_config(0U))goto finish;
    /* 0007 is not a non-enable state on this actuator. Use the documented
     * 000F directly, without a target trigger or immediate-position bit.
     * Pre-arm neutral must still match; no rewrite after release. */
    enable_attempted=true;
    int64_t enable_start=esp_timer_get_time();
    hold_deadline=enable_start+1500000;
    if(!control(0x000F)||!observe(0x000F,0x0437,1U))goto finish;
    enable_ok=true;
    if(!observe(0x000F,0x0437,6U)||
       esp_timer_get_time()-enable_start>1500000)goto finish;
    hold_ok=true;
    hold_deadline=0;
    if(!control(0x0002)||!observe(0x0002,0x0434,2U))goto finish;
    stop_ok=true;
    disable_attempted=true;
    if(!control(0x0000)||!observe(0x0000,0x0434,2U))goto finish;
    disable_ok=true;
    fault_ok=wait_alarm(); /* deliberate watchdog loss only after disabled readback */
finish:
    hold_deadline=0;
    if(enable_attempted&&!disable_ok){
        /* If the last SDO completed unambiguously, issue one best-effort
         * disable, never retry ambiguous writes. Independent stop remains
         * primary and must be used on any failure. */
        printf("D05 ABORT: use independent stop now; physical state unverified.\n");
        if(sdo_known&&!disable_attempted&&prep_keepalive&&
           (!prep_failure||!strcmp(prep_failure,"FUNCTIONAL_SAMPLE_LIMIT")||
             !strcmp(prep_failure,"READBACK_MISMATCH")||
             !strcmp(prep_failure,"HOLD_DEADLINE"))){
            disable_attempted=true;
            if(control(0x0000))disable_ok=eq(0x6040,2,0U)&&eq(0x6041,2,0x0434U);
        }
    }
    prep_keepalive=false;
    printf("D05_END,reason=%s,neutral=%08" PRIX32 ",heartbeat_count=%u,enable_attempted=%u\n",
           prep_failure?prep_failure:(fault_ok?"COMPLETE_RAW_ONLY":"CHECK_NOT_COMPLETED"),
           neutral,hb_initial+prep_keepalive_sent,(unsigned)enable_attempted);
    prep_flush();
    report("NEUTRAL_STAGING",staged);
    report("ENABLE",enable_ok);
    report("STATIC_HOLD",hold_ok);
    report("QUICK_STOP_AT_STANDSTILL",stop_ok);
    report("DISABLE",disable_ok);
    report("WATCHDOG_AFTER_DISABLE",fault_ok);
    printf("RESULT,D05.ACTUAL_MODE_6061,BLOCKED_UNVERIFIED\n");
    printf("RESULT,D05.PHYSICAL_TORQUE_BRAKE_DECELERATION,REQUIRES_INDEPENDENT_BENCH_OBSERVATION\n");
    if(can_backend_valid(&prep_bus))can_twai_print_status();
    printf("No restart. Use independent stop, verify physical safe state, retain logs. Profile changes volatile; no save.\n");
}
