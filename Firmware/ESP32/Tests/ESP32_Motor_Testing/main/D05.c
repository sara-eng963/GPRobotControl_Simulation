/* D05 profile retention diagnosis. Independent physical torque inhibition
 * throughout. No controlword, target, mode, NMT START, SYNC or save.
 * 10/100 are raw test settings, not safety-rated limits. */
#include "test_console.h"
#include "motor_test_inhibited_session.h"
#include "canopen_nmt.h"

typedef struct {
    const char *phase;
    int64_t t;
    uint32_t speed,accel,velocity_target,cw,sw,alarm,position;
} ProfileSample;
static ProfileSample samples[24];
static uint32_t expected_cw=0,expected_sw=0;
static uint8_t entry_state=0;
static bool startup_ok=false;
static bool readiness_mode=false, readiness_ok=false;
static uint32_t readiness_target=0,readiness_actual=0,readiness_velocity=0;
static unsigned sample_count=0;
static bool alarm_written=false,recovered=false,healthy_written=false,alarm_return=false;

static bool baseline(uint32_t alarm){
    return prep_read_eq(0x2615,0,2,NODE)&&
        prep_read_eq(0x6040,0,2,expected_cw)&&prep_read_eq(0x6041,0,2,expected_sw)&&
        prep_read_eq(0x260E,0,2,alarm)&&prep_read_eq(0x6060,0,1,1U)&&
        prep_read_eq(0x1017,0,2,100U)&&prep_read_eq(0x1016,1,4,0x007F07D0U);
}
/* Cold entry is a separate bounded receive policy. Only the known node's
 * heartbeat and its unsolicited TPDO1/3 are allowed. No arbitrary sends. */
static bool cold_frame(const CanFrame *f,uint8_t *state){
    if(f->id==canopen_heartbeat_id(NODE)){
        if(f->dlc!=1||(f->data[0]!=5U&&f->data[0]!=0x7FU&&f->data[0]!=4U))
            return prep_fail("ENTRY_HEARTBEAT_INVALID");
        if(state)*state=f->data[0];
        prep_trace("ENTRY_HEARTBEAT",f);
        return true;
    }
    if((f->id==0x180U+NODE&&f->dlc==6U)||(f->id==0x380U+NODE&&f->dlc==8U))
        return true;
    return prep_fail("ENTRY_UNEXPECTED_FRAME");
}
static bool cold_read(uint16_t idx,uint8_t sub,uint8_t width,uint32_t *v){
    CanFrame f={0};int64_t end=esp_timer_get_time()+10000;
    for(;;){
        CanBackendResult r=can_backend_receive(&prep_bus,&f);
        if(r==CAN_BACKEND_WOULD_BLOCK)break;
        if(r!=CAN_BACKEND_OK||esp_timer_get_time()>=end||!cold_frame(&f,NULL))return false;
    }
    if(!canopen_sdo_build_read(NODE,idx,sub,&f))return false;
    prep_trace("ENTRY_READ_REQUEST",&f);
    if(can_backend_send(&prep_bus,&f)!=CAN_BACKEND_OK)return prep_fail("ENTRY_READ_TX");
    end=esp_timer_get_time()+250000;
    while(esp_timer_get_time()<end){
        CanopenSdoResponse p={0};
        CanBackendResult r=can_backend_receive(&prep_bus,&f);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK)return prep_fail("ENTRY_READ_RX");
        if(!prep_is_sdo(&f)){if(!cold_frame(&f,NULL))return false;continue;}
        prep_trace("ENTRY_READ_RESPONSE",&f);
        if(f.id!=canopen_sdo_tx_id(NODE)||!canopen_sdo_parse_response(NODE,&f,&p)||
           p.index!=idx||p.subindex!=sub||p.type!=CANOPEN_SDO_RESPONSE_READ||p.data_size!=width)
            return prep_fail("ENTRY_SDO_RESPONSE");
        *v=p.value;return true;
    }
    return prep_fail("ENTRY_READ_TIMEOUT");
}
static bool cold_eq(uint16_t idx,uint8_t sub,uint8_t width,uint32_t expected){
    uint32_t v=0;
    return cold_read(idx,sub,width,&v)&&(v==expected||prep_fail("ENTRY_READBACK"));
}
static bool entry_observe(void){
    int64_t end=esp_timer_get_time()+3500000;
    unsigned count=0;
    while(esp_timer_get_time()<end){
        CanFrame f={0};uint8_t state=0;
        CanBackendResult r=can_backend_receive(&prep_bus,&f);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK||!cold_frame(&f,&state))return false;
        if(state){
            if(entry_state&&entry_state!=state)return prep_fail("ENTRY_STATE_CHANGED");
            entry_state=state;++count;
        }
    }
    return count>=3U||prep_fail("ENTRY_HEARTBEAT_MISSING");
}
static bool cold_preop(void){
    CanFrame f={0};
    if(!canopen_nmt_build(CANOPEN_NMT_PRE_OPERATIONAL,NODE,&f))return false;
    prep_trace("NMT_PREOP_REQUEST",&f);
    if(can_backend_send(&prep_bus,&f)!=CAN_BACKEND_OK)return prep_fail("NMT_PREOP_TX");
    int64_t end=esp_timer_get_time()+4500000,last_pdo=esp_timer_get_time();
    unsigned count=0;
    while(esp_timer_get_time()<end){
        uint8_t state=0;
        CanBackendResult r=can_backend_receive(&prep_bus,&f);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK||!cold_frame(&f,&state))return false;
        if(state==0x7FU)++count;
        else if(state){if(state!=5U||count)return prep_fail("PREOP_STATE_CHANGED");}
        else {last_pdo=esp_timer_get_time();if(count)return prep_fail("PREOP_PDO_CONTINUED");}
        if(count>=3U&&esp_timer_get_time()-last_pdo>=1000000)return true;
    }
    return prep_fail("PREOP_NOT_OBSERVED");
}
static bool setup_entry(void){
    uint32_t producer=0;
    if(!entry_observe()||
       !cold_eq(0x2615,0,2,NODE)||!cold_read(0x6040,0,2,&expected_cw)||
       !cold_read(0x6041,0,2,&expected_sw)||
       !cold_eq(0x260E,0,2,entry_state==4U?0x20U:0U)||
       !cold_eq(0x6060,0,1,1U)||!cold_eq(0x1016,1,4,0x007F07D0U)||
       !cold_read(0x1017,0,2,&producer))return false;
    if(!((expected_cw==2U&&expected_sw==0x0414U)||
         (expected_cw==0U&&expected_sw==0x0434U)))
        return prep_fail("ENTRY_CONTROL_STATUS");
    if(producer!=1000U&&producer!=100U)return prep_fail("ENTRY_PRODUCER");
    if(entry_state==5U&&!cold_preop())return false;
    if(entry_state!=4U&&entry_state!=5U&&entry_state!=0x7FU)return false;
    if(!prep_read_eq(0x6040,0,2,expected_cw)||
       !prep_read_eq(0x6041,0,2,expected_sw)||
       !prep_read_eq(0x260E,0,2,entry_state==4U?0x20U:0U))return false;
    if(producer==1000U){
        CanFrame tx={0};
        if(!canopen_sdo_build_write_u16(NODE,0x1017,0,100U,&tx)||
           !prep_exchange(&tx,0x1017,0,0,true,NULL))return false;
    }
    if(!prep_read_eq(0x1017,0,2,100U)||
       !prep_observe_state(entry_state==4U?4U:0x7FU))return false;
    return baseline(entry_state==4U?0x20U:0U);
}

static bool profile_write(uint16_t idx,uint32_t value){
    CanFrame f={0};
    if(idx!=0x6081U&&idx!=0x6083U)return prep_fail("PROFILE_WRITE_ALLOWLIST");
    uint32_t actual=0;
    if(!canopen_sdo_build_write_u32(NODE,idx,0,value,&f)||
       !prep_exchange(&f,idx,0,0,true,NULL)||!prep_read_object(idx,0,4,&actual))return false;
    /* A mismatched profile readback is evidence, not an enable permission. */
    printf("PROFILE_WRITE,0x%04X,requested=%" PRIu32 ",actual=%" PRIu32 "\n",(unsigned)idx,value,actual);
    return true;
}
static bool sample(const char *phase,uint32_t expected_alarm){
    if(sample_count>=24U)return prep_fail("SAMPLE_CAPACITY");
    ProfileSample *s=&samples[sample_count];
    s->phase=phase;s->t=esp_timer_get_time();
    if(!prep_read_object(0x6040,0,2,&s->cw)||
       !prep_read_object(0x6041,0,2,&s->sw)||
       !prep_read_object(0x260E,0,2,&s->alarm)||
       !prep_read_object(0x6081,0,4,&s->speed)||
       !prep_read_object(0x6083,0,4,&s->accel)||
       !prep_read_object(0x60FF,0,4,&s->velocity_target)||
       !prep_read_object(0x6064,0,4,&s->position))return false;
    ++sample_count;
    if(s->cw!=expected_cw||s->sw!=expected_sw||s->alarm!=expected_alarm||s->velocity_target!=0)
        return prep_fail("DISABLED_BASELINE_CHANGED");
    return true;
}
static bool wait_until(int64_t end){
    while(esp_timer_get_time()<end){
        if(!prep_drain()||!prep_service())return false;
        vTaskDelay(1);
    }
    return true;
}
static bool series(const char *phase,uint32_t alarm){
    const int64_t offsets[]={0,500000,1000000,2000000,3500000};
    int64_t start=esp_timer_get_time();
    for(unsigned i=0;i<sizeof offsets/sizeof offsets[0];++i)
        if(!wait_until(start+offsets[i])||!sample(phase,alarm))return false;
    return true;
}
static bool recover_inhibited(void){
    CanFrame hb={0};bool preop=false,relatched=false;unsigned count=0;
    if(!canopen_heartbeat_build(127U,CANOPEN_HEARTBEAT_OPERATIONAL,&hb)||!prep_drain())return false;
    int64_t next=esp_timer_get_time(),last=0;
    /* Buffer trace during the bounded train, then hand over to keepalive service. */
    prep_keepalive=true;
    for(unsigned i=0;i<30U;i++){
        if(!prep_monitor(next,&preop,&relatched,last,&count)||relatched)
            return prep_fail("RECOVERY_RX_STATE");
        int64_t now=esp_timer_get_time();
        if(now-next>20000||(i&&now-last<75000)||prep_log_overflow)
            return prep_fail("RECOVERY_TIMING");
        prep_trace("CONTROLLER_HB_TX_REQUEST",&hb);
        if(can_backend_send(&prep_bus,&hb)!=CAN_BACKEND_OK)return prep_fail("RECOVERY_HB_TX");
        last=esp_timer_get_time();
        prep_trace("CONTROLLER_HB_TX_DONE",&hb);
        next+=100000;
    }
    if(!preop||count<20U)return prep_fail("RECOVERY_NOT_OBSERVED");
    prep_require_preop=true;prep_hb=hb;prep_next_hb=next;
    prep_session_end=esp_timer_get_time()+8000000;
    return baseline(0U);
}
static bool observe_alarm_return(void){
    prep_keepalive=false;prep_require_preop=false;
    int64_t end=esp_timer_get_time()+3500000;
    unsigned count=0;
    while(esp_timer_get_time()<end){
        CanFrame f={0};
        CanBackendResult rc=can_backend_receive(&prep_bus,&f);
        if(rc==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(rc!=CAN_BACKEND_OK||prep_is_sdo(&f)||prep_forbidden_frame(&f))return prep_fail("RETURN_RX_STATE");
        if(f.id==canopen_heartbeat_id(NODE)){
            prep_trace("RETURN_HEARTBEAT",&f);
            if(f.data[0]==4U)++count;
            else if(count)return prep_fail("RETURN_STATE_CHANGED");
        }
    }
    return count>=3U&&baseline(0x20U)&&sample("ALARM_RETURN",0x20U);
}
/* Readiness is entirely inhibited. No target writes or operation enable.
 * Preserve the full retention diagnostic as option p. */
static int choose_test(void){
    unsigned count=0;int first=0;
    fflush(stdout);
    for(;;){
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){
            if(!count)continue;
            return count==1U&&(first=='r'||first=='p')?first:0;
        }
        if(!count)first=c;
        if(count<2U)++count;
    }
}
static bool readiness(void){
    uint32_t speed=0,accel=0,vel_target=0,alarm=0;
    if(!recover_inhibited())return false;
    /* Restore profile only after heartbeat recovery. These settings are
     * bench diagnostic values, not safety-rated limits. */
    if(!profile_write(0x6081,10U)||!profile_write(0x6083,100U)||
       !prep_read_eq(0x6081,0,4,10U)||!prep_read_eq(0x6083,0,4,100U)||
       !prep_read_object(0x607A,0,4,&readiness_target)||
       !prep_read_object(0x6064,0,4,&readiness_actual)||
       !prep_read_object(0x606C,0,2,&readiness_velocity)||
       !prep_read_object(0x60FF,0,4,&vel_target)||
       !prep_read_object(0x260E,0,2,&alarm)||
       !prep_read_object(0x6081,0,4,&speed)||
       !prep_read_object(0x6083,0,4,&accel)||
       !baseline(0U))return false;
    if(speed!=10U||accel!=100U||alarm||vel_target||
       (readiness_velocity!=0U&&readiness_velocity!=1U&&readiness_velocity!=65535U))
        return prep_fail("READINESS_PROFILE_OR_FEEDBACK");
    if(!wait_until(esp_timer_get_time()+1000000)||
       !prep_read_eq(0x6081,0,4,10U)||!prep_read_eq(0x6083,0,4,100U)||
       !baseline(0U))return false;
    return true;
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D05: INHIBITED RECOVERY READINESS =====\n");
    printf("M8025B node2 only. Maintain independently verified physical torque inhibition throughout, secured unloaded fixture, approved supply, stop/brake and no other CAN controller.\n");
    printf("Accept known cold 05/7F or alarm 04 entry. Cold startup uses NMT PRE-OP and 1017=100ms, then inhibited profile diagnostics across watchdog states. No controlword, target, mode, NMT START, SYNC, enable or save.\n");
    printf("r = post-recovery readiness; p = original profile retention diagnostic. Independent physical torque inhibition throughout both. No enable or target writes.\n");
    if(NODE!=2U)return;
    int choice=choose_test();
    if(!choice)return;
    readiness_mode=choice=='r';
    can_twai_init(&prep_bus);
    if(!can_backend_valid(&prep_bus)||!setup_entry())goto done;
    startup_ok=true;
    if(readiness_mode){readiness_ok=readiness();if(readiness_ok)alarm_return=observe_alarm_return();goto done;}
    printf("STARTUP_PASS,entry=%02X,cw=%04" PRIX32 ",sw=%04" PRIX32 "\n",(unsigned)entry_state,expected_cw,expected_sw);
    /* Cold entry: establish a heartbeat train in pre-op, then deliberately
     * withdraw it before comparing alarm and recovered profiles.
     * No re-enable or target writes at any stage. */
    if(entry_state!=4U){
        if(!recover_inhibited()||!sample("COLD_HEALTHY_BASELINE",0U))goto done;
        if(!profile_write(0x6081,10U)||!profile_write(0x6083,100U))goto done;
        if(!series("COLD_HEALTHY_PROFILE",0U)||!baseline(0U))goto done;
        if(!observe_alarm_return())goto done;
        /* Allow a distinct recovery only within this explicitly inhibited
         * diagnostic. No automatic operational restart is implemented. */
    }
    if(!sample("ALARM_BASELINE",0x20U))goto done;
    if(!profile_write(0x6081,10U)||!profile_write(0x6083,100U))goto done;
    alarm_written=true;
    if(!series("ALARM_PROFILE",0x20U)||!baseline(0x20U))goto done;
    if(!recover_inhibited())goto done;
    recovered=true;
    if(!sample("RECOVERED_BEFORE_WRITE",0U))goto done;
    if(!profile_write(0x6081,10U)||!profile_write(0x6083,100U))goto done;
    healthy_written=true;
    if(!series("HEALTHY_PROFILE",0U)||!baseline(0U))goto done;
    alarm_return=observe_alarm_return();
done:
    prep_keepalive=false;
    /* The backend rejects further receive calls after any drop. Snapshot
     * before printing a potentially multi-second buffered trace. */
    if(can_backend_valid(&prep_bus)){
        printf("CAN_STATUS_BEFORE_TRACE_DUMP\n");
        can_twai_print_status();
    }
    prep_flush();
    if(readiness_mode){
        printf("D05_RECOVERY_READINESS,%s,alarm_return=%u,target_raw=%08" PRIX32 ",actual_raw=%08" PRIX32 ",velocity_raw=%04" PRIX32 ",reason=%s\n",
            readiness_ok?"PASS_REGISTER_ONLY":"FAIL_OR_BLOCKED",(unsigned)alarm_return,
            readiness_target,readiness_actual,readiness_velocity,prep_failure?prep_failure:"NONE");
        printf("No target neutrality or actual mode qualification inferred. No enable attempted.\n");
    }
    printf("PROFILE_COLUMNS,phase,t_us,speed_raw,accel_raw,velocity_target_raw,cw,sw,alarm,position_raw\n");
    for(unsigned i=0;i<sample_count;i++){
        ProfileSample *s=&samples[i];
        printf("PROFILE,%s,%" PRId64 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%04" PRIX32 ",%04" PRIX32 ",%04" PRIX32 ",%08" PRIX32 "\n",
            s->phase,s->t,s->speed,s->accel,s->velocity_target,s->cw,s->sw,s->alarm,s->position);
    }
    printf("D05_STARTUP,%s\n",startup_ok?"PASS":"FAIL_OR_BLOCKED");
    printf("D05_PROFILE_END,alarm_write=%u,recovery=%u,healthy_write=%u,alarm_return=%u,samples=%u,reason=%s\n",
        (unsigned)alarm_written,(unsigned)recovered,(unsigned)healthy_written,(unsigned)alarm_return,sample_count,
        prep_failure?prep_failure:(alarm_return?"COMPLETE":"CHECK_NOT_COMPLETED"));
    if(can_backend_valid(&prep_bus)){printf("CAN_STATUS_AFTER_TRACE_DUMP\n");can_twai_print_status();}
    printf("No enable attempted. Maintain inhibition. No automatic restart.\n");
}
