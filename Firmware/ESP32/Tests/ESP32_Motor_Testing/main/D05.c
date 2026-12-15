/* D05 inhibited diagnostics. Independent physical torque inhibition
 * throughout. Option t characterizes controlwords and a fresh raw cache.
 * No setpoint trigger, mode change, NMT START, SYNC or save.
 * 10/100 are raw test settings, not safety-rated limits. */
#include "test_console.h"
#include "motor_test_inhibited_session.h"
#include "canopen_nmt.h"
#include "avatar_m_pdo.h"
#include <string.h>

typedef struct {
    const char *phase;
    int64_t t;
    uint32_t speed,accel,velocity_target,cw,sw,alarm,position;
} ProfileSample;
static ProfileSample samples[24];
static uint32_t expected_cw=0,expected_sw=0;
/* Only the dedicated J1 disable-only selector changes this expectation. */
static uint32_t expected_mode=1U;
static uint8_t entry_state=0;
static bool velocity_operational_strict=false;
static bool startup_ok=false;
static bool readiness_mode=false, readiness_ok=false;
static uint32_t readiness_target=0,readiness_actual=0,readiness_velocity=0;
static unsigned sample_count=0;
static bool alarm_written=false,recovered=false,healthy_written=false,alarm_return=false;

static bool baseline(uint32_t alarm){
    return prep_read_eq(0x2615,0,2,NODE)&&
        prep_read_eq(0x6040,0,2,expected_cw)&&prep_read_eq(0x6041,0,2,expected_sw)&&
        prep_read_eq(0x260E,0,2,alarm)&&prep_read_eq(0x6060,0,1,expected_mode)&&
        prep_read_eq(0x1017,0,2,100U)&&prep_read_eq(0x1016,1,4,0x007F07D0U);
}
/* Cold entry is a separate bounded receive policy. Only the known node's
 * heartbeat and its unsolicited TPDO1/3 are allowed. No arbitrary sends. */
static bool cold_frame(const CanFrame *f,uint8_t *state){
    if(f->id==canopen_heartbeat_id(NODE)){
        if(f->dlc!=1||(f->data[0]!=5U&&f->data[0]!=0x7FU&&f->data[0]!=4U))
            return prep_fail("ENTRY_HEARTBEAT_INVALID");
        if(velocity_operational_strict&&f->data[0]!=5U)return prep_fail("VEL_SDO_HEARTBEAT_STATE");
        if(state)*state=f->data[0];
        /* Preserve the actual observation time across receive-policy handoff.
         * Do not seed freshness with a fabricated timestamp at phase entry. */
        if(f->data[0]==0x7FU)prep_last_drive=esp_timer_get_time();
        else prep_last_drive=0;
        prep_trace("ENTRY_HEARTBEAT",f);
        return true;
    }
    if((f->id==0x180U+NODE&&f->dlc==6U)||(f->id==0x380U+NODE&&f->dlc==8U)){
        if(velocity_operational_strict&&f->id==0x180U+NODE&&
           ((uint16_t)f->data[4]|((uint16_t)f->data[5]<<8))!=0x0414U)
            return prep_fail("VEL_SDO_TPDO1_STATUS");
        if(velocity_operational_strict)prep_trace("VEL_SDO_INTERLEAVED",f);
        return true;
    }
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
/* Cross-actuator discovery: uploads only, no heartbeat restoration or
 * configuration changes. Capture raw values even when unlike J2. */
static bool discovery(void){
    static const struct {uint16_t idx;uint8_t sub,width;} od[]={
        {0x2615,0,2},{0x6040,0,2},{0x6041,0,2},{0x260E,0,2},
        {0x6060,0,1},{0x1017,0,2},{0x1016,0,1},{0x1016,1,4},
        {0x6064,0,4},{0x607A,0,4},{0x606C,0,2},{0x6078,0,2},
        {0x6079,0,2},{0x6081,0,4},{0x6083,0,4},{0x60FF,0,4},
        {0x260A,0,2},{0x260B,0,2},{0x261C,0,2},
        {0x1403,1,4},{0x1403,2,1},{0x1803,1,4},{0x1803,2,1}
    };
    unsigned valid=0;uint32_t v=0;
    if(!entry_observe())goto finish;
    for(unsigned i=0;i<sizeof od/sizeof od[0];i++){
        if(!cold_read(od[i].idx,od[i].sub,od[i].width,&v))goto finish;
        printf("DISCOVERY,%u,0x%04X,%u,%u,0x%08" PRIX32 "\n",(unsigned)NODE,(unsigned)od[i].idx,(unsigned)od[i].sub,(unsigned)od[i].width,v);
        ++valid;
        if(i==0&&v!=NODE){prep_fail("DISCOVERY_NODE_MISMATCH");goto finish;}
    }
finish:
    printf("D05_DISCOVERY,%s,node=%u,state=%02X,valid=%u,total=%u,reason=%s\n",
        valid==sizeof od/sizeof od[0]&&!prep_failure?"COMPLETE_READ_ONLY":"STOPPED",
        (unsigned)NODE,(unsigned)entry_state,valid,(unsigned)(sizeof od/sizeof od[0]),prep_failure?prep_failure:"NONE");
    return valid==sizeof od/sizeof od[0]&&!prep_failure;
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
/* Register-level characterization only. Physical torque inhibition must
 * be independently established and maintained, not inferred from CAN.
 * Never use this sequence for live motion or production authorization. */
typedef struct {
    uint32_t command,cw,sw,alarm,position,target,velocity,current;
    bool complete;
} ControlObservation;
static ControlObservation control_obs[6];
static unsigned control_n=0;
static bool control_mode=false,control_ok=false,cache_ok=false;
static uint32_t staged_cache=0;
static bool control_write(uint16_t word){
    CanFrame tx={0};
    if(word!=0U&&word!=2U&&word!=6U&&word!=7U&&word!=15U)
        return prep_fail("CONTROL_ALLOWLIST");
    return canopen_sdo_build_write_u16(NODE,0x6040,0,word,&tx)&&
        prep_exchange(&tx,0x6040,0,0,true,NULL);
}
static bool control_step(uint16_t word,bool check_cache){
    if(control_n>=6U)return prep_fail("CONTROL_CAPACITY");
    ControlObservation *o=&control_obs[control_n++];
    o->command=word;
    if(!control_write(word)||!wait_until(esp_timer_get_time()+100000)||
       !prep_read_object(0x6040,0,2,&o->cw)||
       !prep_read_object(0x6041,0,2,&o->sw)||
       !prep_read_object(0x260E,0,2,&o->alarm)||
       !prep_read_object(0x6064,0,4,&o->position)||
       !prep_read_object(0x607A,0,4,&o->target)||
       !prep_read_object(0x606C,0,2,&o->velocity)||
       !prep_read_object(0x6078,0,2,&o->current))return false;
    o->complete=true;
    if(o->cw!=word||o->alarm||(o->sw&8U))
        return prep_fail("CONTROL_READBACK_OR_ALARM");
    /* Observed vendor raw states, NOT generic CiA402 acceptance.
     * An uncharacterized response stops the sequence; no retries. */
    if(word==7U||word==15U){
        if(o->sw!=0x0437U)return prep_fail("CONTROL_UNEXPECTED_ENABLE_STATUS");
    }else if(o->sw!=0x0414U&&o->sw!=0x0434U)
        return prep_fail("CONTROL_UNEXPECTED_INHIBITED_STATUS");
    if(check_cache){
        int64_t delta=(int64_t)(int32_t)o->position-(int64_t)(int32_t)staged_cache;
        if(o->target!=staged_cache||delta>64||delta< -64)
            return prep_fail("CACHE_OR_POSITION_CHANGED");
    }
    expected_cw=o->cw;expected_sw=o->sw;
    return true;
}
static bool control_characterization(void){
    CanFrame tx={0};uint32_t vel_target=0;
    if(!recover_inhibited()||!baseline(0U))return false;
    /* Keep profile speed zero for this register-only experiment. This is
     * not a safety-rated inhibit. Do not release the physical inhibit. */
    if(!profile_write(0x6081,0U)||!prep_read_eq(0x6081,0,4,0U)||
       !prep_read_object(0x60FF,0,4,&vel_target)||vel_target!=0U)
        return prep_fail("CONTROL_PROFILE_BASELINE");
    if(!control_step(0U,false)||!baseline(0U))return false;
    /* Bit 4 (new setpoint), bit 5 (immediate), bit 6 (relative)
     * all clear. Stage only the fresh measured position; no trigger. */
    if(!prep_read_object(0x6064,0,4,&staged_cache)||
       !canopen_sdo_build_write_u32(NODE,0x607A,0,staged_cache,&tx)||
       !prep_exchange(&tx,0x607A,0,0,true,NULL)||
       !prep_read_eq(0x607A,0,4,staged_cache)||
       !prep_read_eq(0x6040,0,2,0U)||!prep_read_eq(0x6081,0,4,0U)||
       !baseline(0U))return false;
    cache_ok=true;
    const uint16_t steps[]={6U,7U,15U,2U,0U};
    for(unsigned i=0;i<sizeof steps/sizeof steps[0];++i){
        if(!prep_read_eq(0x6081,0,4,0U)||!baseline(0U)||
           !control_step(steps[i],true))return false;
    }
    return baseline(0U)&&prep_read_eq(0x6081,0,4,0U);
}

/* J1-only, observed D04N exit. No NMT, mode, profile or target writes.
 * A stale target cannot be considered neutral. Only one disable request is
 * permitted, under independently maintained physical torque inhibition. */
/* C07 stationary diagnostic envelope, not a torque inhibit or a
 * calibrated movement limit. Earlier J1 D06-c span was one raw count,
 * and D05-b observed signed velocity -1 after heartbeat recovery.
 * Use the existing neutral-reference diagnostic convention (2 counts)
 * without accepting larger velocity or encoder excursions. */
static bool j1_reference_valid=false;
static int64_t j1_position_min=0,j1_position_max=0;
static unsigned j1_stationary_samples=0;
static bool j1_stationary_value(uint32_t velocity,uint32_t position){
    if(velocity!=0U&&velocity!=1U&&velocity!=65535U)
        return prep_fail("J1_STATIONARY_VELOCITY");
    /* Portable signed 32-bit decode into int64_t. */
    int64_t pos=(position&0x80000000U)?(int64_t)position-4294967296LL:(int64_t)position;
    if(!j1_reference_valid){
        j1_position_min=pos;j1_position_max=pos;j1_reference_valid=true;
    }
    if(pos<j1_position_min)j1_position_min=pos;
    if(pos>j1_position_max)j1_position_max=pos;
    ++j1_stationary_samples;
    if(j1_position_max-j1_position_min>2LL)
        return prep_fail("J1_STATIONARY_POSITION_SPAN");
    return true;
}
static bool j1_stationary_window(uint32_t alarm){
    for(unsigned i=0;i<5U;++i){
        uint32_t speed=0,position=0;
        if(i&&!wait_until(esp_timer_get_time()+50000))return false;
        if(!prep_read_object(0x606C,0,2,&speed)||
           !prep_read_object(0x6064,0,4,&position)||
           !j1_stationary_value(speed,position))return false;
    }
    return baseline(alarm)&&prep_read_eq(0x6081,0,4,0U)&&
        prep_read_eq(0x60FF,0,4,0U);
}
/* Read-only C07 supporting evidence. Collect raw feedback in the
 * existing watchdog alarm without trying to qualify a stationary bound.
 * No heartbeat restoration, SDO download, NMT, PDO or SYNC. */
static void j1_stationary_observe(void){
    uint32_t speed=0,pos=0;
    int64_t first=0,last=0,lo=0,hi=0;
    unsigned count=0,near_zero=0;
    bool ok=false;
    printf("D05-n: J1/node1 existing 04/0020 read-only feedback characterization. Maintain independent physical inhibition, rated supply, secured fixture and sole controller. No recovery or writes.\n");
    if(TEST_JOINT!=1U||NODE!=1U){printf("D05_J1_OBSERVE_BLOCKED\n");return;}
    can_twai_init(&prep_bus);
    if(!can_backend_valid(&prep_bus)||!prep_observe_state(0x04U)||
       !prep_read_eq(0x260E,0,2,0x20U)||!prep_unchanged()||
       !prep_read_eq(0x6081,0,4,0U)||!prep_read_eq(0x60FF,0,4,0U)||
       prep_last_drive)goto done;
    for(unsigned i=0;i<60U;++i){
        if(i&&!wait_until(esp_timer_get_time()+50000))goto done;
        if(prep_last_drive||
           !prep_read_object(0x606C,0,2,&speed)||prep_last_drive||
           !prep_read_object(0x6064,0,4,&pos)||prep_last_drive)goto done;
        int64_t p=(pos&0x80000000U)?(int64_t)pos-4294967296LL:(int64_t)pos;
        int32_t v=(speed&0x8000U)?(int32_t)speed-65536:(int32_t)speed;
        if(!count)first=lo=hi=p;
        last=p;
        if(p<lo)lo=p;
        if(p>hi)hi=p;
        if(v>=-1&&v<=1)++near_zero;
        ++count;
        printf("J1_OBSERVE_SAMPLE,%u,t_us=%" PRId64 ",position=%" PRId64 ",velocity_raw=%" PRId32 "\n",count,esp_timer_get_time(),p,v);
    }
    ok=prep_read_eq(0x260E,0,2,0x20U)&&prep_unchanged()&&
        prep_read_eq(0x6081,0,4,0U)&&prep_read_eq(0x60FF,0,4,0U)&&
        !prep_last_drive&&prep_observe_state(0x04U)&&!prep_last_drive;
done:
    can_twai_print_status();
    printf("D05_J1_OBSERVE_END,%s,samples=%u,near_zero=%u,min=%" PRId64 ",max=%" PRId64 ",span=%" PRId64 ",first=%" PRId64 ",last=%" PRId64 ",delta=%" PRId64 ",reason=%s\n",ok?"COMPLETE_READ_ONLY":"STOPPED",count,near_zero,lo,hi,hi-lo,first,last,last-first,prep_failure?prep_failure:"NONE");
    printf("No heartbeat restoration or writes. Feedback variation is observational only; no motion authorization.\n");
}

/* Distinct C08 transition: test one disable write while the known
 * alarm remains active. No heartbeat restoration or cache staging.
 * This does not substitute for C07 or weaken its stationary guard. */
static void j1_alarm_disable(void){
    uint32_t voltage=0,target=0,position=0,speed=0,after_pos=0,after_speed=0;
    uint32_t cw=0,sw=0,alarm=0;
    unsigned attempted=0,acked=0;
    bool ok=false;
    if(TEST_JOINT!=1U||NODE!=1U){printf("D05_J1_ALARM_DISABLE_BLOCKED\n");return;}
    can_twai_init(&prep_bus);
    prep_require_alarm=true;
    if(!can_backend_valid(&prep_bus)||!prep_observe_state(4U)||
       !prep_read_eq(0x260E,0,2,0x20U)||!prep_unchanged()||
       !prep_read_eq(0x6081,0,4,0U)||!prep_read_eq(0x60FF,0,4,0U)||
       !prep_read_object(0x6079,0,2,&voltage)||
       voltage*10U<324U*327U||voltage*10U>396U*327U||
       !prep_read_object(0x607A,0,4,&target)||
       !prep_read_object(0x6064,0,4,&position)||
       !prep_read_object(0x606C,0,2,&speed)||
       !prep_read_eq(0x260E,0,2,0x20U)||!prep_unchanged())goto done;
    ++attempted;
    if(!control_write(0U))goto done;
    ++acked;
    if(!prep_read_object(0x6040,0,2,&cw)||
       !prep_read_object(0x6041,0,2,&sw)||
       !prep_read_object(0x260E,0,2,&alarm))goto done;
    printf("J1_ALARM_DISABLE_READBACK,cw=%04" PRIX32 ",sw=%04" PRIX32 ",alarm=%04" PRIX32 "\n",cw,sw,alarm);
    if(cw!=0U||(sw!=0x0414U&&sw!=0x0434U)||alarm!=0x20U){
        prep_fail("ALARM_DISABLE_UNEXPECTED_RESPONSE");goto done;
    }
    if(!prep_read_eq(0x6060,0,1,7U)||
       !prep_read_eq(0x607A,0,4,target)||
       !prep_read_eq(0x6081,0,4,0U)||!prep_read_eq(0x60FF,0,4,0U)||
       !prep_read_eq(0x1017,0,2,100U)||!prep_read_eq(0x1016,1,4,0x007F07D0U)||
       !prep_read_eq(0x1403,2,1,1U)||
       !prep_read_object(0x6064,0,4,&after_pos)||
       !prep_read_object(0x606C,0,2,&after_speed)||
       !prep_observe_state(4U)||!prep_read_eq(0x260E,0,2,0x20U)||
       !prep_read_eq(0x6040,0,2,cw)||!prep_read_eq(0x6041,0,2,sw))goto done;
    printf("J1_ALARM_DISABLE_FEEDBACK,before_pos=%08" PRIX32 ",after_pos=%08" PRIX32 ",before_vel=%04" PRIX32 ",after_vel=%04" PRIX32 "\n",position,after_pos,speed,after_speed);
    ok=true;
done:
    can_twai_print_status();
    printf("D05_J1_ALARM_DISABLE_END,%s,attempted=%u,acked=%u,reason=%s\n",ok?"COMPLETE_REGISTER_ONLY":"STOPPED",attempted,acked,prep_failure?prep_failure:"NONE");
    printf("No recovery or further commands. Maintain independent inhibition and verify safe state independently. No physical stop or motion qualification.\n");
}

/* N10: independently inhibited, register-only recovery after C08.
 * No target changes, NMT, SYNC, or SDO downloads. No recovery of an
 * enable-like controlword or unknown state. C07 remains separately locked. */
static bool j1_c09_snapshot(uint32_t expected_alarm,uint32_t *sw,
                            uint32_t *target,uint32_t *position,uint32_t *speed){
    uint32_t voltage=0;
    if(!prep_read_eq(0x2615,0,2,NODE)||
       !prep_read_eq(0x6040,0,2,0U)||
       !prep_read_object(0x6041,0,2,sw)||
       (*sw!=0x0414U&&*sw!=0x0434U)||
       !prep_read_eq(0x260E,0,2,expected_alarm)||
       !prep_read_eq(0x6060,0,1,7U)||
       !prep_read_eq(0x1017,0,2,100U)||
       !prep_read_eq(0x1016,1,4,0x007F07D0U)||
       !prep_read_eq(0x1403,2,1,1U)||
       !prep_read_eq(0x6081,0,4,0U)||
       !prep_read_eq(0x60FF,0,4,0U)||
       !prep_read_object(0x6079,0,2,&voltage)||
       voltage*10U<324U*327U||voltage*10U>396U*327U||
       !prep_read_object(0x607A,0,4,target)||
       !prep_read_object(0x6064,0,4,position)||
       !prep_read_object(0x606C,0,2,speed))
        return prep_fail("N10_SNAPSHOT");
    if(*speed!=0U&&*speed!=1U&&*speed!=65535U)
        return prep_fail("N10_VELOCITY");
    return true;
}
static void j1_c09_recovery(void){
    CanFrame hb={0};
    uint32_t sw0=0,sw1=0,sw2=0,target0=0,target1=0,target2=0;
    uint32_t pos0=0,pos1=0,pos2=0,v0=0,v1=0,v2=0;
    unsigned sent=0,rx=0,after=0;
    bool preop=false,relatched=false,ok=false;
    int64_t next=0,last=0;
    if(TEST_JOINT!=1U||NODE!=1U){printf("D05_J1_RECOVERY_BLOCKED\n");return;}
    can_twai_init(&prep_bus);
    prep_require_alarm=true;
    if(!can_backend_valid(&prep_bus)||!prep_observe_state(4U)||
       !j1_c09_snapshot(0x20U,&sw0,&target0,&pos0,&v0)||
       !canopen_heartbeat_build(127U,CANOPEN_HEARTBEAT_OPERATIONAL,&hb)||
       !prep_before_sdo())goto done;
    printf("N10_ENTRY,sw=%04" PRIX32 ",actual=%08" PRIX32 ",target=%08" PRIX32 ",velocity=%04" PRIX32 "\n",sw0,pos0,target0,v0);
    /* Retained non-neutral target is NOT qualified for motion. Even
     * CW0000 cannot establish physical torque removal. This diagnostic
     * requires continuous independent hardware inhibition with logic alive. */
    if(!prep_before_sdo())goto done;
    prep_require_alarm=false;
    next=esp_timer_get_time();
    /* A shorter bounded heartbeat observation; no subsequent rearm. */
    for(unsigned i=0;i<10U;++i){
        if(!prep_monitor(next,&preop,&relatched,last,&rx)||relatched)goto done;
        int64_t now=esp_timer_get_time();
        if(now-next>20000LL||(i&&now-last<75000LL)){
            prep_fail("N10_TIMING");goto done;
        }
        prep_trace("CONTROLLER_HB_TX_REQUEST",&hb);
        if(can_backend_send(&prep_bus,&hb)!=CAN_BACKEND_OK){
            prep_fail("N10_HB_TX");goto done;
        }
        last=esp_timer_get_time();++sent;
        prep_trace("CONTROLLER_HB_TX_DONE",&hb);
        next+=100000LL;
    }
    if(!prep_monitor(next,&preop,&relatched,last,&rx)||relatched||!preop||rx<5U){
        prep_fail("N10_RECOVERY_NOT_OBSERVED");goto done;
    }
    prep_require_preop=true;
    if(!j1_c09_snapshot(0U,&sw1,&target1,&pos1,&v1)||
       target1!=target0||esp_timer_get_time()-last>1500000LL){
        prep_fail("N10_RECOVERY_READBACK");goto done;
    }
    printf("N10_RECOVERED,cw=0000,sw=%04" PRIX32 ",alarm=0000,actual=%08" PRIX32 ",target=%08" PRIX32 ",velocity=%04" PRIX32 "\n",sw1,pos1,target1,v1);
    prep_require_preop=false;
    if(!prep_monitor(last+3500000LL,&preop,&relatched,last,&after)||!relatched){
        prep_fail("N10_ALARM_NOT_OBSERVED");goto done;
    }
    prep_require_alarm=true;
    if(!prep_observe_state(4U)||!j1_c09_snapshot(0x20U,&sw2,&target2,&pos2,&v2)||
       target2!=target0||!prep_observe_state(4U)){
        prep_fail("N10_FINAL_READBACK");goto done;
    }
    printf("N10_FINAL,cw=0000,sw=%04" PRIX32 ",alarm=0020,actual=%08" PRIX32 ",target=%08" PRIX32 ",velocity=%04" PRIX32 "\n",sw2,pos2,target2,v2);
    ok=true;
done:
    can_twai_print_status();
    printf("D05_J1_RECOVERY_END,%s,hb_sent=%u,preop_seen=%u,relatched=%u,reason=%s\n",ok?"COMPLETE_REGISTER_ONLY":"STOPPED",sent,(unsigned)preop,(unsigned)relatched,prep_failure?prep_failure:"NONE");
    printf("No further heartbeat or commands. Maintain independent inhibition. No physical stop, target neutrality, motion or restart qualification.\n");
}

/* P06: isolated alarm-state cache write/readback, not a motion test.
 * Reuse existing C07 diagnostic feedback envelope without relaxation.
 * No heartbeat restoration, NMT, enable, RPDO or SYNC. */
static void j1_alarm_cache(void){
    uint32_t sw=0,old_target=0,pos=0,speed=0,after_sw=0,after_target=0,after_pos=0,after_speed=0;
    uint32_t sync=0;
    unsigned attempted=0,acked=0;
    bool ok=false;
    CanFrame tx={0};
    if(TEST_JOINT!=1U||NODE!=1U){printf("D05_J1_CACHE_BLOCKED\n");return;}
    can_twai_init(&prep_bus);
    prep_require_alarm=true;
    if(!can_backend_valid(&prep_bus)||!prep_observe_state(4U)||
       !j1_c09_snapshot(0x20U,&sw,&old_target,&pos,&speed)||
       sw!=0x0414U||old_target!=0U||
       !prep_read_eq(0x1005,0,4,0x80U)||
       !prep_read_eq(0x1403,1,4,0x501U)||
       !prep_read_eq(0x1603,0,1,1U)||
       !prep_read_eq(0x1603,1,4,0x607A0020U)||
       !prep_read_eq(0x261C,0,2,0U))goto done;
    for(unsigned i=0;i<5U;++i){
        if(i&&!wait_until(esp_timer_get_time()+50000LL))goto done;
        if(!prep_read_object(0x606C,0,2,&speed)||
           !prep_read_object(0x6064,0,4,&pos)||
           !j1_stationary_value(speed,pos))goto done;
    }
    if(!prep_read_eq(0x6040,0,2,0U)||!prep_read_eq(0x6041,0,2,sw)||
       !prep_read_eq(0x260E,0,2,0x20U)||!prep_read_eq(0x6060,0,1,7U)||
       !prep_read_eq(0x607A,0,4,old_target)||!prep_read_eq(0x6081,0,4,0U)||
       !prep_read_eq(0x60FF,0,4,0U)||
       !prep_read_object(0x606C,0,2,&speed)||
       !prep_read_object(0x6064,0,4,&pos)||
       !j1_stationary_value(speed,pos))goto done;
    int64_t sampled=esp_timer_get_time();
    if(!canopen_sdo_build_write_u32(NODE,0x607A,0,pos,&tx)||
       tx.id!=0x601U||tx.dlc!=8U||tx.data[0]!=0x23U||
       tx.data[1]!=0x7AU||tx.data[2]!=0x60U||tx.data[3]!=0U||
       tx.data[4]!=(uint8_t)pos||tx.data[5]!=(uint8_t)(pos>>8)||
       tx.data[6]!=(uint8_t)(pos>>16)||tx.data[7]!=(uint8_t)(pos>>24)||
       !prep_before_sdo()||esp_timer_get_time()-sampled>20000LL){
        prep_fail("P06_FRESH_CACHE_GUARD");goto done;
    }
    ++attempted;
    if(!prep_exchange(&tx,0x607A,0,0,true,NULL))goto done;
    ++acked;
    if(!j1_c09_snapshot(0x20U,&after_sw,&after_target,&after_pos,&after_speed)||
       after_sw!=sw||after_target!=pos||
       !j1_stationary_value(after_speed,after_pos)||
       !prep_read_object(0x261C,0,2,&sync)||sync!=0U||
       !prep_observe_state(4U)||
       !prep_read_eq(0x6040,0,2,0U)||!prep_read_eq(0x6041,0,2,sw)||
       !prep_read_eq(0x260E,0,2,0x20U)||!prep_read_eq(0x607A,0,4,pos)||
       !prep_read_eq(0x261C,0,2,0U)){
        prep_fail("P06_POST_WRITE_GUARD");goto done;
    }
    ok=true;
done:
    can_twai_print_status();
    printf("D05_J1_CACHE_END,%s,attempted=%u,acked=%u,old=%08" PRIX32 ",sample=%08" PRIX32 ",readback=%08" PRIX32 ",actual=%08" PRIX32 ",sync=%04" PRIX32 ",span=%" PRId64 ",reason=%s\n",
        ok?"COMPLETE_REGISTER_ONLY":"STOPPED",attempted,acked,old_target,pos,after_target,after_pos,sync,j1_position_max-j1_position_min,prep_failure?prep_failure:"NONE");
    printf("No recovery, SYNC or further commands. Maintain independent hardware inhibition. A target readback is not physical neutrality or motion qualification.\n");
}

static bool setup_j1_disable_entry(void){
    uint32_t voltage=0;
    if(TEST_JOINT!=1U||NODE!=1U)return prep_fail("J1_DISABLE_WRONG_JOINT");
    if(!prep_observe_state(0x04U)||!prep_read_eq(0x260E,0,2,0x20U)||
       !prep_unchanged()||!prep_read_eq(0x1016,0,1,1U)||
       !prep_read_eq(0x60FF,0,4,0U)||!prep_read_eq(0x6081,0,4,0U)||
       !prep_read_eq(0x1403,2,1,1U)||
       !prep_read_object(0x6079,0,2,&voltage)||
       voltage*10U<324U*327U||voltage*10U>396U*327U)
        return prep_fail("J1_DISABLE_ENTRY");
    expected_mode=7U;expected_cw=2U;expected_sw=0x0414U;entry_state=4U;
    return j1_stationary_window(0x20U);
}
static bool j1_disable_characterization(void){
    if(!recover_inhibited()||!j1_stationary_window(0U)||
       !prep_read_eq(0x1403,2,1,1U))return false;
    /* One CW0000 only. No 0006/0007/000F, cache staging or setpoint. */
    if(!control_step(0U,false)||
       !j1_stationary_value(control_obs[0].velocity,control_obs[0].position)||
       !j1_stationary_window(0U))return false;
    return true;
}

/* Readiness is entirely inhibited. No target writes or operation enable.
 * Preserve the full retention diagnostic as option p. */
/* C06.01/C06.05/C06.02: single addressed NMT reset or Start, independently inhibited.
 * A reset may restore stale/non-neutral demands or change logical state.
 * No heartbeat TX, SYNC or retry. Start path allows one
 * fresh neutral-cache download, one Start and one guarded PRE-OP cleanup.
 * Gate path allows one neutral-cache download and one RPDO4 marker.
 * Stopped gate additionally allows targeted Stop and PRE-OP recovery. */
/* Separate PRE-OP staging phase before isolated NMT Start.
 * Independent physical inhibition mandatory. Never write a changed
 * motion demand: only a freshly measured raw position. */
static int64_t start_position_delta(uint32_t a,uint32_t b){
    int64_t d=(int64_t)(int32_t)a-(int64_t)(int32_t)b;
    return d<0?-d:d;
}
static bool start_neutral_refresh(uint32_t *position,uint32_t *target,
                                  unsigned *attempted,unsigned *acked){
    uint32_t samples[3]={0},speed=0,check=0;
    CanFrame tx={0};
    if(!prep_read_eq(0x6040,0,2,2U)||!prep_read_eq(0x6041,0,2,0x0414U)||
       !prep_read_eq(0x260E,0,2,0U)||!prep_read_eq(0x6060,0,1,7U)||
       !prep_read_eq(0x60FF,0,4,0U)||!prep_read_eq(0x607A,0,4,*target))return false;
    for(unsigned i=0;i<3U;++i){
        if(!prep_read_object(0x606C,0,2,&speed)||
           (speed!=0U&&speed!=1U&&speed!=65535U)||
           !prep_read_object(0x6064,0,4,&samples[i]))return prep_fail("START_NEUTRAL_SAMPLE");
        for(unsigned j=0;j<i;++j)
            if(start_position_delta(samples[i],samples[j])>2)
                return prep_fail("START_NEUTRAL_UNSTABLE");
    }
    int64_t sampled=esp_timer_get_time();
    if(!prep_drain())return false;
    if(!prep_last_drive||esp_timer_get_time()-prep_last_drive>1350000LL)
        return prep_fail("START_NEUTRAL_HEARTBEAT_STALE");
    if(!canopen_sdo_build_write_u32(NODE,0x607A,0,samples[2],&tx)||
       tx.id!=0x600U+NODE||tx.dlc!=8U||tx.data[0]!=0x23U||
       tx.data[1]!=0x7AU||tx.data[2]!=0x60U||tx.data[3]!=0U||
       tx.data[4]!=(uint8_t)samples[2]||tx.data[5]!=(uint8_t)(samples[2]>>8)||
       tx.data[6]!=(uint8_t)(samples[2]>>16)||tx.data[7]!=(uint8_t)(samples[2]>>24))
        return prep_fail("START_NEUTRAL_FRAME_MISMATCH");
    if(esp_timer_get_time()-sampled>20000LL)return prep_fail("START_NEUTRAL_SAMPLE_STALE");
    ++*attempted;
    if(!prep_exchange(&tx,0x607A,0,0,true,NULL))return false;
    ++*acked;
    if(!prep_read_eq(0x607A,0,4,samples[2])||
       !prep_read_eq(0x6040,0,2,2U)||!prep_read_eq(0x6041,0,2,0x0414U)||
       !prep_read_eq(0x260E,0,2,0U)||!prep_read_eq(0x6060,0,1,7U)||
       !prep_read_eq(0x60FF,0,4,0U)||!prep_read_object(0x606C,0,2,&speed)||
       (speed!=0U&&speed!=1U&&speed!=65535U)||
       !prep_read_object(0x6064,0,4,&check)||
       start_position_delta(check,samples[2])>8)return prep_fail("START_NEUTRAL_READBACK");
    printf("D05_START_NEUTRAL,old=%08" PRIX32 ",new=%08" PRIX32 ",actual=%08" PRIX32 "\n",
        *target,samples[2],check);
    *target=samples[2];*position=check;
    return true;
}
/* Inhibited PRE-OP mode request/readback, not active-mode verification. */
static bool mode_request_probe(uint32_t neutral){
    const uint8_t modes[]={1U,3U,7U};
    unsigned attempted=0,acked=0,verified=0;
    uint32_t current=7U;
    bool ok=true;
    for(unsigned i=0;i<sizeof modes/sizeof modes[0];++i){
        uint32_t pos=0,speed=0,voltage=0;
        CanFrame tx={0};
        if(!prep_read_eq(0x6040,0,2,2U)||!prep_read_eq(0x6041,0,2,0x0414U)||
           !prep_read_eq(0x260E,0,2,0U)||!prep_read_eq(0x6060,0,1,current)||
           !prep_read_eq(0x607A,0,4,neutral)||!prep_read_eq(0x60FF,0,4,0U)||
           !prep_read_object(0x6079,0,2,&voltage)||
           voltage*10U<324U*327U||voltage*10U>396U*327U||
           !prep_read_object(0x606C,0,2,&speed)||
           (speed!=0U&&speed!=1U&&speed!=65535U)||
           !prep_read_object(0x6064,0,4,&pos)||start_position_delta(pos,neutral)>8||
           !prep_drain()||!prep_last_drive||esp_timer_get_time()-prep_last_drive>1350000LL||
           !canopen_sdo_build_write_u8(NODE,0x6060,0,modes[i],&tx)||
           tx.id!=0x600U+NODE||tx.dlc!=8U||tx.data[0]!=0x2FU||
           tx.data[1]!=0x60U||tx.data[2]!=0x60U||tx.data[3]!=0U||tx.data[4]!=modes[i]){
            prep_fail("MODE_ENTRY_GUARD");ok=false;break;
        }
        ++attempted;
        if(!prep_exchange(&tx,0x6060,0,0,true,NULL)){ok=false;break;}
        ++acked;
        current=modes[i];
        if(!prep_read_eq(0x6060,0,1,current)||
           !prep_read_eq(0x6040,0,2,2U)||!prep_read_eq(0x6041,0,2,0x0414U)||
           !prep_read_eq(0x260E,0,2,0U)||!prep_read_eq(0x607A,0,4,neutral)||
           !prep_read_eq(0x60FF,0,4,0U)||!prep_read_eq(0x1017,0,2,1000U)||
           !prep_read_eq(0x1403,2,1,1U)||
           !prep_read_object(0x606C,0,2,&speed)||
           (speed!=0U&&speed!=1U&&speed!=65535U)||
           !prep_read_object(0x6064,0,4,&pos)||start_position_delta(pos,neutral)>8){
            prep_fail("MODE_POST_WRITE_GUARD");ok=false;break;
        }
        ++verified;
        printf("D05_MODE_REQUEST,mode=%u,position=%08" PRIX32 ",cache=%08" PRIX32 ",speed_raw=%04" PRIX32 "\n",(unsigned)current,pos,neutral,speed);
    }
    printf("D05_MODE_END,%s,attempted=%u,acked=%u,verified=%u,last_requested=%" PRIu32 ",reason=%s\n",
        ok?"REQUEST_READBACK_ONLY":"STOPPED",attempted,acked,verified,current,prep_failure?prep_failure:"NONE");
    return ok;
}
static bool reset_probe(CanopenNmtCommand command,bool gate_only,bool stop_gate,bool mode_only){
    const bool start_only=command==CANOPEN_NMT_START;
    const bool stage_neutral=start_only||gate_only||mode_only;
    const int64_t freshness_limit=stage_neutral?1350000LL:300000LL;
    static const struct {uint16_t idx;uint8_t sub,width;} od[]={
        {0x2615,0,2},{0x6040,0,2},{0x6041,0,2},{0x260E,0,2},
        {0x6060,0,1},{0x1017,0,2},{0x1016,0,1},{0x1016,1,4},
        {0x6064,0,4},{0x607A,0,4},{0x606C,0,2},{0x6078,0,2},
        {0x6079,0,2},{0x6081,0,4},{0x6083,0,4},{0x60FF,0,4},
        {0x2619,0,2},{0x261C,0,2},{0x261D,0,2},{0x1005,0,4},
        {0x1403,1,4},{0x1403,2,1},{0x1603,0,1},{0x1603,1,4},
        {0x1803,1,4},{0x1803,2,1},{0x1A03,0,1},{0x1A03,1,4},{0x1A03,2,4}
    };
    enum { COUNT=sizeof od/sizeof od[0] };
    uint32_t before[COUNT]={0},after[COUNT]={0};
    unsigned pre=0,post=0,boot=0,h7f=0,h05=0,h04=0,pdo=0;
    unsigned attempted=0,completed=0,neutral_attempted=0,neutral_acked=0;
    uint32_t marker=0;unsigned gate_tpdo4=0,stop_sent=0;bool stop_recovered=false;
    unsigned pdo1_count=0,pdo1_changed=0;uint16_t first_sw=0,last_sw=0;bool cleanup=false;
    int64_t first_operational=-1;
    int64_t sent=0,first_boot=-1,first_state=-1;
    bool ok=false;
    CanFrame f={0};
    if((command!=CANOPEN_NMT_RESET_COMMUNICATION&&command!=CANOPEN_NMT_RESET_APPLICATION&&!start_only&&!gate_only&&!mode_only)||
       !can_backend_valid(&prep_bus)||!entry_observe()||entry_state!=0x7FU){
        prep_fail("RESET_ENTRY_NOT_PREOP");goto finish;
    }
    prep_require_preop=true;
    for(unsigned i=0;i<COUNT;i++){
        if(!prep_read_object(od[i].idx,od[i].sub,od[i].width,&before[i]))goto finish;
        ++pre;
    }
    int64_t delta=(int64_t)(int32_t)before[8]-(int64_t)(int32_t)before[9];
    if(before[0]!=NODE||before[1]!=2U||before[2]!=0x0414U||before[3]!=0U||
       before[4]!=7U||before[5]!=(stage_neutral?1000U:100U)||before[6]!=1U||before[7]!=0x007F07D0U||
       (!stage_neutral&&(delta< -8||delta>8))||(before[10]!=0U&&before[10]!=1U&&before[10]!=65535U)||
       before[12]*10U<324U*327U||before[12]*10U>396U*327U||
       before[13]!=1500U||before[14]!=100U||before[15]!=0U||
       before[16]!=0U||before[17]!=0U||before[18]!=7003U||before[19]!=0x80U||
       before[20]!=0x500U+NODE||before[21]!=1U||before[22]!=1U||
       before[23]!=0x607A0020U||before[24]!=0x480U+NODE||before[25]!=255U||
       before[26]!=2U||before[27]!=0x60640020U||before[28]!=0x60410010U){
        prep_fail("RESET_ENTRY_PROFILE_MISMATCH");goto finish;
    }
    if(stage_neutral){
        printf("D05_START_ENTRY_CACHE,actual=%08" PRIX32 ",target=%08" PRIX32 ",delta=%" PRId64 "\n",before[8],before[9],delta);
        if(!start_neutral_refresh(&before[8],&before[9],&neutral_attempted,&neutral_acked))goto finish;
    }
    if(mode_only)return mode_request_probe(before[9]);
    if(!prep_drain()||!prep_last_drive||esp_timer_get_time()-prep_last_drive>freshness_limit||
       (!gate_only&&(!canopen_nmt_build(command,NODE,&f)||
       f.id!=0U||f.dlc!=2U||f.data[0]!=(uint8_t)command||f.data[1]!=NODE))){
        prep_fail("RESET_TX_PRECHECK");goto finish;
    }
    if(!gate_only)printf("D05_RESET_COMMAND,%02X,node=%u\n",(unsigned)command,(unsigned)NODE);
    /* Printing can delay the stimulus; recheck freshness and RX before TX. */
    if(!prep_drain()||esp_timer_get_time()-prep_last_drive>freshness_limit){
        prep_fail("RESET_TX_FRESHNESS");goto finish;
    }
    if(stage_neutral){
        uint32_t speed=0,position=0;
        if(!prep_read_eq(0x6040,0,2,2U)||!prep_read_eq(0x6041,0,2,0x0414U)||
           !prep_read_eq(0x260E,0,2,0U)||!prep_read_eq(0x607A,0,4,before[9])||
           !prep_read_object(0x606C,0,2,&speed)||
           (speed!=0U&&speed!=1U&&speed!=65535U)||
           !prep_read_object(0x6064,0,4,&position)||
           start_position_delta(position,before[9])>8||
           !prep_drain()||esp_timer_get_time()-prep_last_drive>freshness_limit){
            prep_fail("START_FINAL_NEUTRAL_GUARD");goto finish;
        }
        before[8]=position;
        if(gate_only){
            /* Distinct marker only under independent continuous inhibition.
             * Keep the raw displacement diagnostic within the existing
             * 8-count window; this is NOT a physical travel limit. */
            int64_t m=(int64_t)(int32_t)before[9]+4;
            if(m>INT32_MAX||m<INT32_MIN){prep_fail("GATE_MARKER_RANGE");goto finish;}
            marker=(uint32_t)(int32_t)m;
            if(start_position_delta(position,marker)>8||
               !avatar_m_build_rpdo4(NODE,(int32_t)marker,&f)||
               f.id!=0x500U+NODE||f.dlc!=4U||
               f.data[0]!=(uint8_t)marker||f.data[1]!=(uint8_t)(marker>>8)||
               f.data[2]!=(uint8_t)(marker>>16)||f.data[3]!=(uint8_t)(marker>>24)){
                prep_fail("GATE_MARKER_GUARD");goto finish;
            }
        }
    }
    if(stop_gate){
        /* Marker built from fresh neutral before Stop. No new target
         * calculation from stale feedback and no Start in this path. */
        CanFrame stop={0};
        if(!gate_only||!canopen_nmt_build(CANOPEN_NMT_STOP,NODE,&stop)||
           stop.id!=0U||stop.dlc!=2U||stop.data[0]!=2U||stop.data[1]!=NODE){
            prep_fail("STOP_GATE_FRAME");goto finish;
        }
        if(can_backend_send(&prep_bus,&stop)!=CAN_BACKEND_OK){
            prep_fail("STOP_GATE_TX");goto finish;
        }
        stop_sent=1U;
        int64_t quiet_until=esp_timer_get_time()+1500000LL;
        while(esp_timer_get_time()<quiet_until){
            CanFrame rx={0};CanBackendResult rc=can_backend_receive(&prep_bus,&rx);
            if(rc==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
            if(rc==CAN_BACKEND_OK)prep_trace("STOP_GATE_UNEXPECTED_RX",&rx);
            prep_fail("STOP_GATE_NOT_SILENT");goto finish;
        }
    }
    ++attempted;
    sent=esp_timer_get_time();
    if(can_backend_send(&prep_bus,&f)!=CAN_BACKEND_OK){
        prep_fail("RESET_TX");goto finish;
    }
    ++completed;
    /* No console I/O or application transmissions in the observation window. */
    int64_t end=esp_timer_get_time()+5000000LL;
    uint8_t last=0xFFU;
    while(esp_timer_get_time()<end){
        CanBackendResult rc=can_backend_receive(&prep_bus,&f);
        if(rc==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(rc!=CAN_BACKEND_OK){prep_fail("RESET_RX");goto finish;}
        if(stop_gate){prep_trace("STOP_GATE_POST_MARKER_RX",&f);prep_fail("STOP_GATE_RESPONSE");goto finish;}
        if(f.id==canopen_heartbeat_id(NODE)&&f.dlc==1U){
            last=f.data[0];
            if(last==0U){++boot;if(first_boot<0)first_boot=esp_timer_get_time()-sent;}
            else if(last==0x7FU)++h7f;
            else if(last==5U){++h05;if(first_operational<0)first_operational=esp_timer_get_time()-sent;}
            else if(last==4U)++h04;
            else {prep_fail("RESET_UNKNOWN_STATE");goto finish;}
            if(last!=0U&&first_state<0)first_state=esp_timer_get_time()-sent;
        }else if(gate_only&&f.id==0x480U+NODE&&f.dlc==6U){++pdo;++gate_tpdo4;
        }else if((f.id==0x180U+NODE&&f.dlc==6U)||(f.id==0x380U+NODE&&f.dlc==8U)){
            ++pdo;
            if(f.id==0x180U+NODE){
                last_sw=(uint16_t)f.data[4]|((uint16_t)f.data[5]<<8);
                if(!pdo1_count)first_sw=last_sw;
                if(last_sw!=before[2])++pdo1_changed;
                ++pdo1_count;
            }
        }else {prep_fail("RESET_UNEXPECTED_FRAME");goto finish;}
    }
    if(stop_gate){
        /* Only recover communication to PRE-OP after observed silence.
         * Do not enable, Start, send SYNC or overwrite the marker. */
        if(!cold_preop()){prep_fail("STOP_GATE_PREOP_RECOVERY");goto finish;}
        stop_recovered=true;
    }else if(last!=0x7FU&&last!=5U&&last!=4U){
        prep_fail("RESET_NO_STABLE_HEARTBEAT");goto finish;
    }
    /* Read-only after reset. Do not restore any setting or clear any alarm. */
    prep_require_preop=false;
    for(unsigned i=0;i<COUNT;i++){
        if(!cold_read(od[i].idx,od[i].sub,od[i].width,&after[i]))goto finish;
        ++post;
    }
    ok=true;
    if(gate_only){
        if((stop_gate?!stop_recovered:(boot||h04||h05||!h7f||last!=0x7FU||pdo))||after[1]!=before[1]||
           after[2]!=before[2]||after[3]||after[4]!=before[4]||after[9]!=before[9]||
           after[15]!=0U||start_position_delta(after[8],before[9])>8){
            prep_fail("GATE_RPDO_EFFECT_OR_STATE_CHANGE");ok=false;
        }
    }
    if(start_only){
        /* No additional command on a state/transport discrepancy. Cleanup
         * is a distinct PRE-OP transition, never a physical stop. */
        if(boot||h04||!h05||last!=5U||after[1]!=before[1]||
           after[2]!=before[2]||after[3]||after[4]!=before[4]||
           after[9]!=before[9]||after[15]!=0U||
           pdo1_changed){
            prep_fail("START_STATE_OR_CACHE_CHANGED");ok=false;
        }else{
            cleanup=cold_preop();
            if(!cleanup){prep_fail("START_PREOP_CLEANUP");ok=false;}
        }
    }
finish:
    if(stop_gate)printf("D05_STOP_GATE,stop_tx=%u,preop_recovery=%u\n",stop_sent,(unsigned)stop_recovered);
    if(gate_only)printf("D05_GATE_END,%s,marker=%08" PRIX32 ",neutral=%08" PRIX32 ",target_after=%08" PRIX32 ",tpdo4=%u,staging_ack=%u,attempted=%u,tx_complete=%u\n",ok?"NO_OBSERVED_RPDO_EFFECT":"STOPPED",marker,before[9],after[9],gate_tpdo4,neutral_acked,attempted,completed);
    if(start_only)printf("D05_START_STAGING,attempted=%u,acked=%u\n",neutral_attempted,neutral_acked);
    if(start_only)printf("D05_START_OBSERVATION,pdo1=%u,changed_sw=%u,first_sw=%04X,last_sw=%04X,first_operational_us=%" PRId64 ",preop_cleanup=%u\n",pdo1_count,pdo1_changed,(unsigned)first_sw,(unsigned)last_sw,first_operational,(unsigned)cleanup);
    for(unsigned i=0;i<pre;i++){
        printf("D05_RESET_OD,%04X,%u,%u,before=%08" PRIX32,
            (unsigned)od[i].idx,(unsigned)od[i].sub,(unsigned)od[i].width,before[i]);
        if(i<post)printf(",after=%08" PRIX32 ",changed=%u",after[i],(unsigned)(after[i]!=before[i]));
        else printf(",after=NOT_READ");
        putchar('\n');
    }
    printf("D05_RESET_END,%s,attempted=%u,tx_complete=%u,pre=%u,post=%u,boot=%u,h7f=%u,h05=%u,h04=%u,pdo=%u,first_boot_us=%" PRId64 ",first_state_us=%" PRId64 ",reason=%s\n",
        ok?"CHARACTERIZATION_COMPLETE":"STOPPED",attempted,completed,pre,post,boot,h7f,h05,h04,pdo,
        first_boot,first_state,prep_failure?prep_failure:"NONE");
    return ok;
}
/* Pure codec qualification on ESP32. Never initialize or send on CAN. */
static void codec_check(const char *label,bool pass,unsigned *good,unsigned *bad){
    if(pass)++*good;else ++*bad;
    printf("D05_CODEC,%s,%s\n",label,pass?"PASS":"FAIL");
}
static void codec_probe(void){
    unsigned good=0,bad=0;
    const int32_t positions[]={0,1,-1,INT32_MIN,INT32_MAX,142220847};
    const uint8_t bytes[][4]={{0,0,0,0},{1,0,0,0},{255,255,255,255},{0,0,0,128},{255,255,255,127},{0x2F,0x1E,0x7A,0x08}};
    for(unsigned i=0;i<sizeof positions/sizeof positions[0];++i){
        CanFrame f={0};int32_t decoded=0;AvatarMFeedback fb={0};
        bool made=avatar_m_build_rpdo4(NODE,positions[i],&f);
        printf("D05_CODEC_VECTOR,position=%" PRId32 "\n",positions[i]);
        codec_check("RPDO4_EXACT",made&&f.id==0x500U+NODE&&f.dlc==4U&&memcmp(f.data,bytes[i],4)==0,&good,&bad);
        codec_check("RPDO4_ROUNDTRIP",made&&avatar_m_parse_rpdo4(NODE,&f,&decoded)&&decoded==positions[i],&good,&bad);
        made=avatar_m_build_tpdo4(NODE,positions[i],0x0437U,&f);
        codec_check("TPDO4_EXACT",made&&f.id==0x480U+NODE&&f.dlc==6U&&memcmp(f.data,bytes[i],4)==0&&f.data[4]==0x37U&&f.data[5]==0x04U,&good,&bad);
        codec_check("TPDO4_ROUNDTRIP",made&&avatar_m_parse_tpdo4(NODE,&f,&fb)&&fb.actual_position==positions[i]&&fb.statusword==0x0437U,&good,&bad);
    }
    CanFrame f={0};AvatarMFeedback fb={0};int32_t decoded=0;
    if(!avatar_m_build_rpdo4(NODE,0,&f)){codec_check("RPDO4_SETUP",false,&good,&bad);goto finish;}
    for(unsigned len=0;len<=8;++len){
        if(len==4)continue;
        f.dlc=len;
        printf("D05_CODEC_LENGTH,RPDO4,dlc=%u\n",len);
        codec_check("RPDO4_REJECT_WRONG_DLC",!avatar_m_parse_rpdo4(NODE,&f,&decoded),&good,&bad);
    }
    f.dlc=4;f.id^=1U;
    codec_check("RPDO4_REJECT_WRONG_ID",!avatar_m_parse_rpdo4(NODE,&f,&decoded),&good,&bad);
    if(!avatar_m_build_tpdo4(NODE,0,0x0414U,&f)){codec_check("TPDO4_SETUP",false,&good,&bad);goto finish;}
    for(unsigned len=0;len<=8;++len){
        if(len==6)continue;
        f.dlc=len;
        printf("D05_CODEC_LENGTH,TPDO4,dlc=%u\n",len);
        codec_check("TPDO4_REJECT_WRONG_DLC",!avatar_m_parse_tpdo4(NODE,&f,&fb),&good,&bad);
    }
    f.dlc=6;f.id^=1U;
    codec_check("TPDO4_REJECT_WRONG_ID",!avatar_m_parse_tpdo4(NODE,&f,&fb),&good,&bad);
    avatar_m_build_sync(&f);
    codec_check("SYNC_EXACT",f.id==0x80U&&f.dlc==0U,&good,&bad);
finish:
    printf("D05_CODEC_END,pass=%u,fail=%u,physical_can_tx=0\n",good,bad);
}
/* Offline manual-mapping reference packer for diagnostics only.
 * Production implements RPDO4/TPDO4, not RPDO1/2/3. No CAN initialization. */
static bool mapping_pack(CanFrame *f,uint16_t id,const uint32_t *maps,
                         const uint32_t *values,unsigned count){
    memset(f,0,sizeof *f);f->id=id;
    for(unsigned i=0;i<count;++i){
        unsigned bits=maps[i]&255U;
        if(bits!=8U&&bits!=16U&&bits!=32U)return false;
        unsigned n=bits/8U;
        if((unsigned)f->dlc+n>8U)return false;
        if(n<4U&&(values[i]>>(8U*n)))return false;
        for(unsigned j=0;j<n;++j)f->data[f->dlc++]=(uint8_t)(values[i]>>(8U*j));
    }
    return true;
}
static void all_node_codec_probe(void){
    unsigned good=0,bad=0;
    static const uint16_t bases[]={CANOPEN_TPDO1_BASE,CANOPEN_RPDO1_BASE,
        CANOPEN_TPDO2_BASE,CANOPEN_RPDO2_BASE,CANOPEN_TPDO3_BASE,CANOPEN_RPDO3_BASE,
        CANOPEN_TPDO4_BASE,CANOPEN_RPDO4_BASE,CANOPEN_SDO_TX_BASE,
        CANOPEN_SDO_RX_BASE,CANOPEN_HEARTBEAT_BASE};
    static const uint16_t expected[]={0x180,0x200,0x280,0x300,0x380,0x400,
        0x480,0x500,0x580,0x600,0x700};
    bool used[0x800]={0};
    used[0]=used[0x80]=true;
    for(uint8_t n=1;n<=6;++n){
        CanFrame f={0};CanopenHeartbeat hb={0};
        printf("D05_NODE,node=%u\n",(unsigned)n);
        bool ids=true;
        for(unsigned j=0;j<sizeof bases/sizeof bases[0];++j){
            unsigned id=bases[j]+n;
            if(id!=expected[j]+n||id>0x7FFU){ids=false;continue;}
            if(used[id])ids=false;
            used[id]=true;
        }
        codec_check("ALL_MAPPED_IDS_UNIQUE",ids,&good,&bad);
        codec_check("PRODUCTION_IDS",canopen_rpdo4_id(n)==0x500U+n&&
            canopen_tpdo4_id(n)==0x480U+n&&canopen_sdo_rx_id(n)==0x600U+n&&
            canopen_sdo_tx_id(n)==0x580U+n&&canopen_heartbeat_id(n)==0x700U+n,&good,&bad);
        codec_check("SDO_READ_ID",canopen_sdo_build_read(n,0x6064,0,&f)&&
            f.id==0x600U+n&&f.dlc==8U&&f.data[0]==0x40U&&f.data[1]==0x64U&&f.data[2]==0x60U&&f.data[3]==0U,&good,&bad);
        codec_check("NMT_ADDRESS",canopen_nmt_build(CANOPEN_NMT_PRE_OPERATIONAL,n,&f)&&
            f.id==0U&&f.dlc==2U&&f.data[0]==0x80U&&f.data[1]==n,&good,&bad);
        codec_check("HEARTBEAT_ADDRESS",canopen_heartbeat_build(n,CANOPEN_HEARTBEAT_PRE_OPERATIONAL,&f)&&
            f.id==0x700U+n&&f.dlc==1U&&f.data[0]==0x7FU&&
            canopen_heartbeat_parse(&f,&hb)&&hb.node_id==n&&hb.state==0x7FU,&good,&bad);
        codec_check("RPDO4_ADDRESS",avatar_m_build_rpdo4(n,-1,&f)&&
            f.id==0x500U+n&&f.dlc==4U&&f.data[0]==255U&&f.data[1]==255U&&f.data[2]==255U&&f.data[3]==255U,&good,&bad);
        codec_check("TPDO4_ADDRESS",avatar_m_build_tpdo4(n,0,0x0414U,&f)&&
            f.id==0x480U+n&&f.dlc==6U&&f.data[4]==0x14U&&f.data[5]==0x04U,&good,&bad);
    }
    /* Synthetic test vectors, never commands to the motor. */
    const uint32_t map1[]={0x60400010U,0x60600008U,0x607A0020U};
    const uint32_t val1[]={2U,7U,0x087A1E2FU};
    const uint8_t bytes1[]={2,0,7,0x2F,0x1E,0x7A,8};
    const uint32_t map2[]={0x607A0020U,0x60810020U};
    const uint32_t val2[]={0x087A1E2FU,100U};
    const uint8_t bytes2[]={0x2F,0x1E,0x7A,8,100,0,0,0};
    const uint32_t map3[]={0x60400010U,0x60600008U,0x60FF0020U};
    const uint32_t val3[]={2U,3U,0xFFFFFF9CU};
    const uint8_t bytes3[]={2,0,3,0x9C,0xFF,0xFF,0xFF};
    CanFrame f={0};
    codec_check("REFERENCE_RPDO1",mapping_pack(&f,0x202U,map1,val1,3)&&f.dlc==7U&&memcmp(f.data,bytes1,7)==0,&good,&bad);
    codec_check("REFERENCE_RPDO2",mapping_pack(&f,0x302U,map2,val2,2)&&f.dlc==8U&&memcmp(f.data,bytes2,8)==0,&good,&bad);
    codec_check("REFERENCE_RPDO3",mapping_pack(&f,0x402U,map3,val3,3)&&f.dlc==7U&&memcmp(f.data,bytes3,7)==0,&good,&bad);
    printf("D05_NODE_CODEC_END,pass=%u,fail=%u,physical_can_tx=0\n",good,bad);
}

/* Offline production SDO codec qualification. Synthetic frames only. */
static void sdo_codec_probe(void){
    unsigned good=0,bad=0;
    CanFrame f={0};
    CanopenSdoResponse r={0};
    static const uint8_t req[][8]={
        {0x40,0x64,0x60,0,0,0,0,0},
        {0x2F,0x60,0x60,0,7,0,0,0},
        {0x2B,0x17,0x10,0,0x64,0,0,0},
        {0x23,0x16,0x10,1,0xD0,7,0x7F,0}
    };
    bool ok=canopen_sdo_build_read(NODE,0x6064,0,&f);
    codec_check("SDO_READ_REQUEST",ok&&f.id==0x600U+NODE&&f.dlc==8U&&!memcmp(f.data,req[0],8),&good,&bad);
    ok=canopen_sdo_build_write_u8(NODE,0x6060,0,7,&f);
    codec_check("SDO_WRITE_U8",ok&&f.id==0x600U+NODE&&f.dlc==8U&&!memcmp(f.data,req[1],8),&good,&bad);
    ok=canopen_sdo_build_write_u16(NODE,0x1017,0,100,&f);
    codec_check("SDO_WRITE_U16",ok&&f.id==0x600U+NODE&&f.dlc==8U&&!memcmp(f.data,req[2],8),&good,&bad);
    ok=canopen_sdo_build_write_u32(NODE,0x1016,1,0x007F07D0U,&f);
    codec_check("SDO_WRITE_U32",ok&&f.id==0x600U+NODE&&f.dlc==8U&&!memcmp(f.data,req[3],8),&good,&bad);
    static const uint8_t replies[][8]={
        {0x4F,0x60,0x60,0,7,0xFF,0xFF,0xFF},
        {0x4B,0x6C,0x60,0,0xFF,0xFF,0xFF,0xFF},
        {0x43,0x64,0x60,0,0x2F,0x1E,0x7A,8},
        {0x60,0x16,0x10,1,0,0,0,0},
        {0x80,0x18,0x10,5,0x11,0,9,6}
    };
    static const uint16_t indices[]={0x6060,0x606C,0x6064,0x1016,0x1018};
    static const uint8_t subs[]={0,0,0,1,5};
    static const uint8_t sizes[]={1,2,4,0,0};
    static const uint32_t values[]={7,0xFFFF,0x087A1E2F,0,0};
    const char *labels[]={"SDO_READ_U8_PADDING","SDO_READ_U16_PADDING","SDO_READ_U32","SDO_WRITE_ACK","SDO_ABORT"};
    f.id=0x580U+NODE;f.dlc=8;
    for(unsigned i=0;i<5;++i){
        memcpy(f.data,replies[i],8);
        ok=canopen_sdo_parse_response(NODE,&f,&r);
        bool exact=ok&&r.index==indices[i]&&r.subindex==subs[i];
        if(i<3)exact=exact&&r.type==CANOPEN_SDO_RESPONSE_READ&&r.data_size==sizes[i]&&r.value==values[i];
        else if(i==3)exact=exact&&r.type==CANOPEN_SDO_RESPONSE_WRITE_OK;
        else exact=exact&&r.type==CANOPEN_SDO_RESPONSE_ABORT&&r.abort_code==0x06090011U;
        codec_check(labels[i],exact,&good,&bad);
    }
    memcpy(f.data,replies[2],8);
    for(unsigned len=0;len<8;++len){
        f.dlc=(uint8_t)len;
        printf("D05_SDO_LENGTH,dlc=%u\n",len);
        codec_check("SDO_REJECT_SHORT_DLC",!canopen_sdo_parse_response(NODE,&f,&r),&good,&bad);
    }
    f.dlc=8;f.id=0x580U+(NODE==1U?2U:1U);
    codec_check("SDO_REJECT_WRONG_NODE",!canopen_sdo_parse_response(NODE,&f,&r),&good,&bad);
    f.id=0x580U+NODE;
    static const uint8_t unsupported[]={0x00,0x40,0x20,0xFF};
    for(unsigned i=0;i<sizeof unsupported;++i){
        f.data[0]=unsupported[i];
        codec_check("SDO_REJECT_UNSUPPORTED_CS",!canopen_sdo_parse_response(NODE,&f,&r),&good,&bad);
    }
    printf("D05_SDO_CODEC_END,pass=%u,fail=%u,physical_can_tx=0\n",good,bad);
}


/* D05-v: zero-demand RPDO3 characterization, not a motion test.
 * Independent physical torque inhibition must remain effective across NMT
 * Start and RPDO reception. A zero setpoint or CW=2 is not a safety function.
 * No nonzero velocity, enable word, SYNC, save, retry or automatic restart. */
static bool velocity_snapshot(uint32_t mode,uint32_t neutral){
    uint32_t p=0,v=0;
    return cold_eq(0x6040,0,2,2U)&&cold_eq(0x6041,0,2,0x0414U)&&
        cold_eq(0x260E,0,2,0U)&&cold_eq(0x6060,0,1,mode)&&
        cold_eq(0x607A,0,4,neutral)&&cold_eq(0x60FF,0,4,0U)&&
        cold_read(0x606C,0,2,&v)&&(v==0U||v==1U||v==65535U)&&
        cold_read(0x6064,0,4,&p)&&start_position_delta(p,neutral)<=8;
}
static bool velocity_observe(int64_t end,uint8_t expected,unsigned *hb,unsigned *tpdo3){
    while(esp_timer_get_time()<end){
        CanFrame rx={0};
        CanBackendResult rc=can_backend_receive(&prep_bus,&rx);
        if(rc==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(rc!=CAN_BACKEND_OK)return prep_fail("VEL_RX");
        prep_trace("VEL_OBSERVE",&rx);
        if(prep_log_overflow)return prep_fail("VEL_TRACE_OVERFLOW");
        if(rx.id==canopen_heartbeat_id(NODE)&&rx.dlc==1U){
            if(rx.data[0]!=expected)return prep_fail("VEL_HEARTBEAT_STATE");
            ++*hb;
        }else if(rx.id==0x180U+NODE&&rx.dlc==6U){
            uint16_t sw=(uint16_t)rx.data[4]|((uint16_t)rx.data[5]<<8);
            if(expected!=5U||sw!=0x0414U)return prep_fail("VEL_TPDO1_STATUS");
        }else if(rx.id==0x380U+NODE&&rx.dlc==8U&&expected==5U){
            ++*tpdo3;
        }else return prep_fail("VEL_UNEXPECTED_FRAME");
    }
    return true;
}
static void velocity_zero_probe(void){
    uint32_t neutral=0,voltage=0,speed=0,pos[3]={0};
    unsigned start_tx=0,rpdo_tx=0,preop_tx=0,pre_hb=0,pre_tpdo3=0,post_hb=0,post_tpdo3=0;
    unsigned clean_hb=0,clean_pdo=0;bool ok=false;
    int64_t deadline=0;CanFrame tx={0};
    static const struct {uint16_t idx;uint8_t sub,width;uint32_t value;} maps[]={
        {0x1402,1,4,0x400U+NODE},{0x1402,2,1,255U},
        {0x1602,0,1,3U},{0x1602,1,4,0x60400010U},
        {0x1602,2,4,0x60600008U},{0x1602,3,4,0x60FF0020U},
        {0x1802,1,4,0x380U+NODE},{0x1802,2,1,255U},
        {0x1A02,0,1,2U},{0x1A02,1,4,0x60640020U},
        {0x1A02,2,4,0x606C0020U}
    };
    if(!can_backend_valid(&prep_bus)||!entry_observe()||entry_state!=4U||
       !cold_eq(0x2615,0,2,NODE)||!cold_eq(0x6040,0,2,2U)||
       !cold_eq(0x6041,0,2,0x0414U)||!cold_eq(0x260E,0,2,0x20U)||
       !cold_eq(0x6060,0,1,1U)||!cold_eq(0x1017,0,2,100U)||
       !cold_eq(0x1016,1,4,0x007F07D0U)||!cold_eq(0x60FF,0,4,0U)||
       !cold_eq(0x6081,0,4,0U)||!cold_eq(0x6083,0,4,100U)||
       !cold_eq(0x261D,0,2,7003U)||!cold_read(0x6079,0,2,&voltage)||
       voltage*10U<324U*327U||voltage*10U>396U*327U){
        prep_fail("VEL_ENTRY");goto done;
    }
    expected_cw=2U;expected_sw=0x0414U;
    if(!recover_inhibited())goto done;
    for(unsigned i=0;i<sizeof maps/sizeof maps[0];++i)
        if(!prep_read_eq(maps[i].idx,maps[i].sub,maps[i].width,maps[i].value))goto done;
    if(!prep_read_eq(0x6081,0,4,0U)||!prep_read_eq(0x6083,0,4,100U)||
       !prep_read_eq(0x60FF,0,4,0U))goto done;
    for(unsigned i=0;i<3U;++i){
        if(!prep_read_object(0x606C,0,2,&speed)||
           (speed!=0U&&speed!=1U&&speed!=65535U)||
           !prep_read_object(0x6064,0,4,&pos[i])){prep_fail("VEL_NEUTRAL_SAMPLE");goto done;}
        for(unsigned j=0;j<i;++j)if(start_position_delta(pos[i],pos[j])>2){
            prep_fail("VEL_NEUTRAL_UNSTABLE");goto done;
        }
    }
    neutral=pos[2];
    if(!canopen_sdo_build_write_u32(NODE,0x607A,0,neutral,&tx)||
       !prep_exchange(&tx,0x607A,0,0,true,NULL)||
       !prep_read_eq(0x607A,0,4,neutral)||!baseline(0U)||
       !prep_read_eq(0x60FF,0,4,0U)||!prep_read_eq(0x6081,0,4,0U)||
       !prep_read_object(0x6064,0,4,&pos[0])||start_position_delta(pos[0],neutral)>8||
       !prep_drain()||!prep_service()){prep_fail("VEL_STAGE");goto done;}
    /* End heartbeat service before operational transition. Retain buffered
     * traces, but use only cold_read/velocity_observe (no prep_service).
     * Operational stimuli are bounded to a short window inside the known
     * 2 s consumer timeout. No reliance on this timer for physical safety. */
    deadline=esp_timer_get_time()+900000LL;
    if(!prep_last_drive||esp_timer_get_time()-prep_last_drive>150000||
       !canopen_nmt_build(CANOPEN_NMT_START,NODE,&tx)){prep_fail("VEL_START_GUARD");goto done;}
    prep_trace("VEL_NMT_START",&tx);
    if(can_backend_send(&prep_bus,&tx)!=CAN_BACKEND_OK){prep_fail("VEL_START_TX");goto done;}
    start_tx=1;velocity_operational_strict=true;
    /* The first queued PRE-OP heartbeat would be a mismatch; stop rather
     * than infer an operational transition. */
    if(!velocity_observe(esp_timer_get_time()+200000,5U,&pre_hb,&pre_tpdo3)||
       !pre_hb||!velocity_snapshot(1U,neutral)||
       esp_timer_get_time()+300000>deadline){prep_fail("VEL_START_STATE");goto done;}
    memset(&tx,0,sizeof tx);tx.id=0x400U+NODE;tx.dlc=7U;
    tx.data[0]=2U;tx.data[2]=3U; /* 0002 / mode3 / zero speed */
    prep_trace("VEL_RPDO3_ZERO",&tx);
    if(can_backend_send(&prep_bus,&tx)!=CAN_BACKEND_OK){prep_fail("VEL_RPDO_TX");goto done;}
    rpdo_tx=1;
    if(!velocity_observe(esp_timer_get_time()+150000,5U,&post_hb,&post_tpdo3)||
       !post_tpdo3||!velocity_snapshot(3U,neutral)||
       esp_timer_get_time()>=deadline||prep_log_overflow){
        prep_fail("VEL_RPDO_RESPONSE_OR_STATE");goto done;
    }
    if(!canopen_nmt_build(CANOPEN_NMT_PRE_OPERATIONAL,NODE,&tx)){prep_fail("VEL_PREOP_BUILD");goto done;}
    prep_trace("VEL_NMT_PREOP",&tx);
    if(can_backend_send(&prep_bus,&tx)!=CAN_BACKEND_OK){prep_fail("VEL_PREOP_TX");goto done;}
    preop_tx=1;velocity_operational_strict=false;
    if(!velocity_observe(esp_timer_get_time()+200000,0x7FU,&clean_hb,&clean_pdo)||!clean_hb){
        prep_fail("VEL_PREOP_OBSERVE");goto done;
    }
    ok=true;
done:
    prep_keepalive=false;prep_require_preop=false;velocity_operational_strict=false;
    can_twai_print_status();prep_flush();
    printf("D05_VELOCITY_ZERO_END,%s,start=%u,rpdo=%u,preop=%u,pre_tpdo3=%u,post_tpdo3=%u,neutral=%08" PRIX32 ",reason=%s\n",
        ok?"ZERO_DEMAND_REGISTER_ONLY":"STOPPED",start_tx,rpdo_tx,preop_tx,pre_tpdo3,post_tpdo3,neutral,prep_failure?prep_failure:"NONE");
    printf("No further CAN TX. Keep independent physical inhibition; verify safe state separately. No movement or physical stop qualification.\n");
}

static int choose_test(void){
    unsigned count=0;int first=0;
    fflush(stdout);
    for(;;){
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){
            if(!count)continue;
            return count==1U&&(first=='d'||first=='r'||first=='p'||first=='t'||first=='k'||first=='a'||first=='o'||first=='g'||first=='s'||first=='m'||first=='x'||first=='y'||first=='w'||first=='v'||first=='b'||first=='n'||first=='q'||first=='h'||first=='f')?first:0;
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
/* The completed p/r diagnostics deliberately leave 04/0020 with the
 * drive's periodic heartbeat still active. Service RX while printing the
 * retained trace; never send a heartbeat, SDO or any other CAN frame here.
 * Keep active-test and reporting-time diagnostics distinct, but require
 * both to be clean. No successful diagnostic is inferred from silence. */
static bool terminal_rx_drain(unsigned *seen){
    const int64_t deadline=esp_timer_get_time()+10000;
    for(;;){
        CanFrame f={0};
        CanBackendResult rc=can_backend_receive(&prep_bus,&f);
        if(rc==CAN_BACKEND_WOULD_BLOCK)return true;
        if(rc!=CAN_BACKEND_OK)return prep_fail("TERMINAL_RX_BACKEND_ERROR");
        if(f.id!=canopen_heartbeat_id(NODE)||f.dlc!=1U||f.data[0]!=0x04U){
            prep_print_frame(esp_timer_get_time(),"TERMINAL_UNEXPECTED_RX",&f);
            return prep_fail("TERMINAL_RX_STATE");
        }
        ++*seen;
        prep_print_frame(esp_timer_get_time(),"TERMINAL_HEARTBEAT",&f);
        if(esp_timer_get_time()>=deadline)return prep_fail("TERMINAL_RX_DRAIN_DEADLINE");
    }
}
static bool terminal_rx_checkpoint(unsigned *seen){
    /* Drain after each bounded console line, including buffered stdout. */
    fflush(stdout);
    return terminal_rx_drain(seen);
}
static void run_selected(int choice);
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D05: INHIBITED CONTROLWORD CHARACTERIZATION =====\n");
    printf("Physical joint J%u; AVATAR M selected node %u. Confirm physical motor model and node; maintain independently verified physical torque inhibition throughout, secured unloaded fixture, approved supply, stop/brake and no other CAN controller.\n",(unsigned)TEST_JOINT,(unsigned)NODE);
    printf("Accept known cold 05/7F or alarm 04 entry. Cold startup uses NMT PRE-OP and 1017=100ms, then inhibited diagnostics. No SYNC, mode change, setpoint trigger or save. NMT Start only in isolated o test.\n");
    printf("d = read-only discovery (all nodes); r = readiness; p = retention; t = inhibited controlword/cache characterization (reviewed J2 only); k = inhibited NMT Reset Communication; a = inhibited NMT Reset Application; o = inhibited neutral-cache refresh then isolated NMT Start; g = inhibited PRE-OP RPDO4 gate probe; s = inhibited stopped RPDO4 gate probe; m = inhibited mode request/readback; x = offline production PDO/SYNC codec qualification (no CAN); y = offline six-node addressing and reference PDO payloads; w = offline production SDO codec; v = independently inhibited zero-demand RPDO3 probe (J2 only).\n");
    printf("b = J1/node1 mode7 inhibited disable-only characterization from 04/0020. No enable or target writes.\n");
    printf("n = J1/node1 04/0020 read-only feedback characterization (60 pairs; no recovery or writes).\n");
    printf("q = J1/node1 04/0020 alarm-state disable-only observation; one CW0000, no recovery.\n");
    printf("h = J1/node1 watchdog recovery with CW0000 retained (N10); heartbeat only and SDO uploads.\n");
    printf("f = J1/node1 alarm-state fresh actual-position cache write/readback (P06); no recovery or SYNC.\n");
    printf("r/p require matching known mode1 control/status and watchdog baseline; mismatches stop rather than adapt automatically.\n");
    printf("For t: independent physical torque inhibition must remain effective even if 0007/000F energize the drive logically. Do not run t if inhibition cannot be independently established. No movement authorized; keep inhibition through shutdown.\n");
    run_selected(choose_test());
}
static void run_selected(int choice){
    if(!choice)return;
    if(choice=='n'){j1_stationary_observe();return;}
    if(choice=='f'){
        if(TEST_JOINT!=1U||NODE!=1U){printf("D05_J1_CACHE_BLOCKED\n");return;}
        printf("D05-f: one fresh actual-position cache write in existing 04/0020 with CW0000. Target write may have undocumented effects. ONLY with independently verified continuous hardware torque inhibition with CAN logic alive, rated supply, secured unloaded fixture, independent cutoff and sole controller. No heartbeat restoration, NMT, enable, RPDO or SYNC. Enter F then Enter to confirm; otherwise cancel.\n");
        fflush(stdout);
        int first=0;unsigned count=0;
        for(;;){int c=getchar();if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(c=='\r'||c=='\n'){if(count)break;continue;}if(!count)first=c;if(count<2U)++count;}
        if(count!=1U||first!='F'){printf("D05_J1_CACHE_CANCELLED\n");return;}
        j1_alarm_cache();return;
    }
    if(choice=='h'){
        if(TEST_JOINT!=1U||NODE!=1U){printf("D05_J1_RECOVERY_BLOCKED\n");return;}
        printf("D05-h: recovery with CW0000 in 04/0020. Retained target may be non-neutral; heartbeat restoration may reactivate demand. ONLY with independently verified continuous hardware torque inhibition with logic powered, rated supply, secured unloaded fixture, independent cutoff and sole controller. Software disable or emergency cutoff alone is insufficient. Enter H then Enter to confirm; otherwise cancel.\n");
        fflush(stdout);
        int first=0;unsigned count=0;
        for(;;){int c=getchar();if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(c=='\r'||c=='\n'){if(count)break;continue;}if(!count)first=c;if(count<2U)++count;}
        if(count!=1U||first!='H'){printf("D05_J1_RECOVERY_CANCELLED\n");return;}
        j1_c09_recovery();return;
    }
    if(choice=='q'){
        if(TEST_JOINT!=1U||NODE!=1U){printf("D05_J1_ALARM_DISABLE_BLOCKED\n");return;}
        printf("D05-q: one CW0000 in existing 04/0020; unknown vendor response possible. No controller HB or target writes. ONLY with continuous independently verified physical torque inhibition, rated supply, secured unloaded fixture, independent cutoff and sole controller. Enter Q then Enter to confirm; otherwise cancel.\n");
        fflush(stdout);
        int first=0;unsigned count=0;
        for(;;){int c=getchar();if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(c=='\r'||c=='\n'){if(count)break;continue;}if(!count)first=c;if(count<2U)++count;}
        if(count!=1U||first!='Q'){printf("D05_J1_ALARM_DISABLE_CANCELLED\n");return;}
        j1_alarm_disable();return;
    }
    if(choice=='x'){codec_probe();return;}
    if(choice=='y'){all_node_codec_probe();return;}
    if(choice=='w'){sdo_codec_probe();return;}
    if(choice=='v'){
        if(TEST_JOINT!=2U||NODE!=2U){printf("VEL_JOINT_NOT_REVIEWED\n");return;}
        printf("D05-V: heartbeat recovery, neutral cache, NMT Start and one zero-demand RPDO3 may energize the drive logically. ONLY with independently verified continuous physical torque inhibition across every transition, secured unloaded fixture, model-rated supply, independent stop/brake and sole controller. Emergency cutoff alone is not continuous inhibition. No movement authorized. Enter V then Enter to confirm; otherwise cancel.\n");
        fflush(stdout);
        int first=0;unsigned count=0;
        for(;;){int c=getchar();if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(c=='\r'||c=='\n'){if(count)break;continue;}if(!count)first=c;if(count<2U)++count;}
        if(count!=1U||first!='V'){printf("VEL_CANCELLED\n");return;}
        can_twai_init(&prep_bus);velocity_zero_probe();return;
    }
    if(choice=='k'||choice=='a'||choice=='o'||choice=='g'||choice=='s'||choice=='m'){
        if(TEST_JOINT!=2U||NODE!=2U){printf("D05_RESET_BLOCKED: J2/node2 only.\n");return;}
        printf("D05-%c: NMT may change state or activate retained demands. Option o refreshes neutral cache before Start; g transmits one distinguishable RPDO4 marker in PRE-OP after neutral staging; s stages neutral, sends Stop, checks silence, transmits one marker, then recovers PRE-OP only after silence. m refreshes neutral cache and requests modes1/3/7 in PRE-OP only. No SYNC. ONLY with independently verified continuous physical torque inhibition that remains effective across the commanded transition, rated supply, secured unloaded fixture, independent stop/brake and isolated controller. Emergency cutoff alone is not continuous inhibition. If unavailable CANCEL. Enter %c then Enter to confirm; anything else cancels.\n",choice,choice=='k'?'K':(choice=='a'?'A':(choice=='o'?'O':(choice=='g'?'G':(choice=='s'?'S':'M')))));
        fflush(stdout);
        int key=0;unsigned n=0;
        for(;;){int c=getchar();if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(c=='\r'||c=='\n'){if(n)break;continue;}if(!n)key=c;if(n<2U)++n;}
        if(n!=1U||key!=(choice=='k'?'K':(choice=='a'?'A':(choice=='o'?'O':(choice=='g'?'G':(choice=='s'?'S':'M')))))){printf("D05_RESET_CANCELLED\n");return;}
        can_twai_init(&prep_bus);
        (void)reset_probe(choice=='k'?CANOPEN_NMT_RESET_COMMUNICATION:(choice=='a'?CANOPEN_NMT_RESET_APPLICATION:(choice=='o'?CANOPEN_NMT_START:CANOPEN_NMT_PRE_OPERATIONAL)),choice=='g'||choice=='s',choice=='s',choice=='m');
        if(can_backend_valid(&prep_bus))can_twai_print_status();
        printf("Keep physical inhibition. No automatic restart or configuration restoration. Start test returns to PRE-OP only after matching readbacks; on any failure establish safe state independently.\n");
        return;
    }
    /* Reviewed experimental controlword response profile: J2 only.
     * Do not infer another unit's identity or enable behavior from node ID.
     * Source-controlled qualification, never a command-line bypass. */
    if(choice=='t'&&(TEST_JOINT!=2U||NODE!=2U)){
        printf("D05_CONTROL_BLOCKED,node=%u,reason=JOINT_PROFILE_NOT_REVIEWED; use d and submit evidence to shared firmware owner. No CAN initialized.\n",(unsigned)NODE);
        return;
    }
    if(choice=='d'){
        can_twai_init(&prep_bus);
        if(can_backend_valid(&prep_bus)){(void)discovery();can_twai_print_status();}
        printf("Read-only discovery. No writes or heartbeat restoration.\n");
        return;
    }
    const bool j1_disable=choice=='b';
    if(j1_disable){
        if(TEST_JOINT!=1U||NODE!=1U){printf("D05_J1_DISABLE_BLOCKED: wrong joint/node.\n");return;}
        printf("D05-b: heartbeat recovery may change drive state. Only independently verified continuous physical torque inhibition, rated supply, secured unloaded fixture, independent cutoff and sole controller permit this test. Emergency cutoff alone is insufficient. One disable request only. Enter B to confirm; anything else cancels.\n");
        fflush(stdout);
        int first=0;unsigned count=0;
        for(;;){int c=getchar();if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(c=='\r'||c=='\n'){if(count)break;continue;}if(!count)first=c;if(count<2U)++count;}
        if(count!=1U||first!='B'){printf("D05_J1_DISABLE_CANCELLED\n");return;}
    }
    readiness_mode=choice=='r';
    control_mode=choice=='t'||j1_disable;
    can_twai_init(&prep_bus);
    if(!can_backend_valid(&prep_bus)||!(j1_disable?setup_j1_disable_entry():setup_entry()))goto done;
    startup_ok=true;
    if(control_mode){control_ok=j1_disable?j1_disable_characterization():control_characterization();if(control_ok)alarm_return=observe_alarm_return();goto done;}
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
    const bool terminal_check=(choice=='p'||choice=='r'||(control_mode&&control_ok))&&startup_ok&&alarm_return&&
        !prep_failure&&!prep_log_overflow&&can_backend_valid(&prep_bus);
    unsigned terminal_heartbeats=0;
    bool terminal_ok=terminal_check;
    if(terminal_check){
        terminal_ok=terminal_rx_checkpoint(&terminal_heartbeats);
        for(unsigned i=0;i<prep_log_n;i++){
            prep_print_frame(prep_log[i].t,prep_log[i].event,&prep_log[i].f);
            if(terminal_ok)terminal_ok=terminal_rx_checkpoint(&terminal_heartbeats);
        }
        printf("BUFFERED_TRACE,count=%u,overflow=%u\n",prep_log_n,(unsigned)prep_log_overflow);
        if(terminal_ok)terminal_ok=terminal_rx_checkpoint(&terminal_heartbeats);
    }else{
        prep_flush();
    }
    if(control_mode){
        printf("CONTROL_COLUMNS,command,cw,sw,alarm,position,target,velocity,current,complete\n");
        for(unsigned i=0;i<control_n;i++){
            ControlObservation *o=&control_obs[i];
            printf("CONTROL,%04" PRIX32 ",%04" PRIX32 ",%04" PRIX32 ",%04" PRIX32 ",%08" PRIX32 ",%08" PRIX32 ",%04" PRIX32 ",%04" PRIX32 ",%u\n",
                o->command,o->cw,o->sw,o->alarm,o->position,o->target,o->velocity,o->current,(unsigned)o->complete);
            if(terminal_ok)terminal_ok=terminal_rx_checkpoint(&terminal_heartbeats);
        }
        printf("D05_CONTROL_END,%s,steps=%u,cache_ack=%u,cache_raw=%08" PRIX32 ",alarm_return=%u,reason=%s\n",
            control_ok&&alarm_return?"COMPLETE_REGISTER_ONLY":"STOPPED",control_n,(unsigned)cache_ok,staged_cache,(unsigned)alarm_return,
            prep_failure?prep_failure:"NONE");
        printf("Maintain independent inhibition; no automatic restart. Physical torque, target neutrality, scaling and hold/stop not proven.\n");
    }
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
        if(terminal_ok)terminal_ok=terminal_rx_checkpoint(&terminal_heartbeats);
    }
    if(terminal_ok)terminal_ok=terminal_rx_checkpoint(&terminal_heartbeats);
    printf("D05_STARTUP,%s\n",startup_ok?"PASS":"FAIL_OR_BLOCKED");
    printf("D05_PROFILE_END,alarm_write=%u,recovery=%u,healthy_write=%u,alarm_return=%u,samples=%u,reason=%s\n",
        (unsigned)alarm_written,(unsigned)recovered,(unsigned)healthy_written,(unsigned)alarm_return,sample_count,
        prep_failure?prep_failure:(alarm_return?"COMPLETE":"CHECK_NOT_COMPLETED"));
    if(terminal_ok)terminal_ok=terminal_rx_checkpoint(&terminal_heartbeats);
    if(choice=='p'||choice=='r'||control_mode){
        printf("D05_TERMINAL_RX,result=%s,heartbeats=%u\n",
            terminal_ok?"PASS":terminal_check?"FAIL":"NOT_RUN",terminal_heartbeats);
    }
    if(can_backend_valid(&prep_bus)){printf("CAN_STATUS_AFTER_TRACE_DUMP\n");can_twai_print_status();}
    if(j1_disable)printf("D05_J1_STATIONARY,samples=%u,reference_valid=%u,min=%" PRId64 ",max=%" PRId64 ",span=%" PRId64 "\n",j1_stationary_samples,(unsigned)j1_reference_valid,j1_position_min,j1_position_max,j1_position_max-j1_position_min);
    if(j1_disable)printf("D05_J1_DISABLE_END,%s,terminal_rx=%u,reason=%s\n",control_ok&&alarm_return&&terminal_ok&&!prep_failure?"COMPLETE_REGISTER_ONLY":"STOPPED",(unsigned)terminal_ok,prep_failure?prep_failure:"NONE");
    if(control_mode)printf("Logical controlword characterization only; keep inhibition and independently establish safe state before touching or reconfiguring the fixture.\n");
    else printf("No enable attempted. Maintain inhibition. No automatic restart.\n");
}

#ifdef MOTOR_REGRESSION_IMAGE
/* Expose ONLY the original read-only d path; no selectable write commands. */
void reg_d05_discovery(void){
    can_twai_init(&prep_bus);
    if(can_backend_valid(&prep_bus)){(void)discovery();can_twai_print_status();}
    printf("Read-only discovery. No writes or heartbeat restoration.\n");
}
#endif

#ifdef MOTOR_REGRESSION_2C
/* Fixed original p/r paths, not the general write-capable menu. */
static void reg_d05_pr(int choice){
    printf("D05-%c: original inhibited profile/readiness diagnostic. Verify model-rated supply, secured unloaded fixture, sole controller, continuous independent torque inhibition and independent stop. No enable, target, SYNC or motion. Type r then Enter to confirm.\n",choice);
    if(TEST_JOINT!=2U||NODE!=2U||!test_confirm_run()){printf("D05_REG_CANCELLED\n");return;}
    run_selected(choice);
}
void reg_d05_profile(void){reg_d05_pr('p');}
void reg_d05_readiness(void){reg_d05_pr('r');}
/* Deliberate logical enable characterization. Physical inhibition is
 * external, must remain effective with power applied, and cannot be
 * established by a CAN status or by a software stop. Separate local consent. */
void reg_d05_control(void){
    printf("D05-t: original six-step controlword/cache test; 0007/000F can logically enable torque. No NMT START, setpoint trigger or SYNC. Emergency cutoff alone is NOT continuous torque inhibition. Run only with independently verified continuous physical torque inhibition across every transition, rated supply, secured unloaded fixture and independent stop. Type T then Enter only to authorize this test.\n");
    fflush(stdout);
    int first=0;unsigned count=0;
    for(;;){
        int ch=getchar();
        if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(ch=='\r'||ch=='\n'){if(count)break;continue;}
        if(!count)first=ch;
        if(count<2U)++count;
    }
    if(TEST_JOINT!=2U||NODE!=2U||count!=1U||first!='T'){
        printf("D05_REG_CANCELLED\n");return;
    }
    run_selected('t');
}
#endif

#ifdef DREG3O_IMAGE
/* Fixed offline-only entry: no backend initialization or physical CAN IO. */
void reg_d05_offline_suite(void){
    codec_probe();
    all_node_codec_probe();
    sdo_codec_probe();
}
#endif
