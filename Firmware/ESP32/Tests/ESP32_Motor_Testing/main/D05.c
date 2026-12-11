/* D05 profile retention diagnosis. Independent physical torque inhibition
 * throughout. No controlword, target, mode, NMT, SYNC or persistent save.
 * 10/100 are raw test settings, not safety-rated limits. */
#include "test_console.h"
#include "motor_test_inhibited_session.h"

typedef struct {
    const char *phase;
    int64_t t;
    uint32_t speed,accel,velocity_target,cw,sw,alarm,position;
} ProfileSample;
static ProfileSample samples[16];
static unsigned sample_count=0;
static bool alarm_written=false,recovered=false,healthy_written=false,alarm_return=false;

static bool baseline(uint32_t alarm){
    return prep_read_eq(0x2615,0,2,NODE)&&
        prep_read_eq(0x6040,0,2,0U)&&prep_read_eq(0x6041,0,2,0x0434U)&&
        prep_read_eq(0x260E,0,2,alarm)&&prep_read_eq(0x6060,0,1,1U)&&
        prep_read_eq(0x1017,0,2,100U)&&prep_read_eq(0x1016,1,4,0x007F07D0U);
}
static bool profile_write(uint16_t idx,uint32_t value){
    CanFrame f={0};
    if(idx!=0x6081U&&idx!=0x6083U)return prep_fail("PROFILE_WRITE_ALLOWLIST");
    return canopen_sdo_build_write_u32(NODE,idx,0,value,&f)&&
        prep_exchange(&f,idx,0,0,true,NULL)&&prep_read_eq(idx,0,4,value);
}
static bool sample(const char *phase,uint32_t expected_alarm){
    if(sample_count>=16U)return prep_fail("SAMPLE_CAPACITY");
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
    if(s->cw!=0||s->sw!=0x0434U||s->alarm!=expected_alarm||s->velocity_target!=0)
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
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D05: PROFILE RETENTION DIAGNOSTIC =====\n");
    printf("M8025B node2 only. Maintain independently verified physical torque inhibition throughout, secured unloaded fixture, approved supply, stop/brake and no other CAN controller.\n");
    printf("Compare profile retention with watchdog alarm, then with heartbeat recovery while inhibited, then after withdrawal. Recovery may clear alarm. No controlword, target, mode, NMT, SYNC, enable or save.\n");
    printf("Type r then Enter only with prerequisites established.\n");
    if(NODE!=2U||!test_confirm_run())return;
    can_twai_init(&prep_bus);
    if(!can_backend_valid(&prep_bus)||!prep_observe_state(4U)||!baseline(0x20U)||
       !sample("ALARM_BASELINE",0x20U))goto done;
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
    prep_flush();
    printf("PROFILE_COLUMNS,phase,t_us,speed_raw,accel_raw,velocity_target_raw,cw,sw,alarm,position_raw\n");
    for(unsigned i=0;i<sample_count;i++){
        ProfileSample *s=&samples[i];
        printf("PROFILE,%s,%" PRId64 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%04" PRIX32 ",%04" PRIX32 ",%04" PRIX32 ",%08" PRIX32 "\n",
            s->phase,s->t,s->speed,s->accel,s->velocity_target,s->cw,s->sw,s->alarm,s->position);
    }
    printf("D05_PROFILE_END,alarm_write=%u,recovery=%u,healthy_write=%u,alarm_return=%u,samples=%u,reason=%s\n",
        (unsigned)alarm_written,(unsigned)recovered,(unsigned)healthy_written,(unsigned)alarm_return,sample_count,
        prep_failure?prep_failure:(alarm_return?"COMPLETE":"CHECK_NOT_COMPLETED"));
    if(can_backend_valid(&prep_bus))can_twai_print_status();
    printf("No enable attempted. Maintain inhibition. No automatic restart.\n");
}
