#include "test_console.h"
/* Volume 2D shared experiment engine. Pre-SYNC TPDO4 only, 1 Mbit/s.
 * This is lab firmware, not a safety-rated controller. No automatic recovery.
 * Read-only checks precede enable; mode/NMT configuration remains in 2A.
 * For unsupported drive behavior leave profile locked. */
#include "d2d_stream.h"
#include "d2d_timed.h"
#include "d2d_profile.h"
#include "canopen_ids.h"
#include "canopen_sdo.h"
#include "canopen_heartbeat.h"
#include "avatar_m_pdo.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <inttypes.h>
#include <limits.h>
#ifdef DREG4S_IMAGE
#include "j2_motion_profile.h"
#endif
#define FAULT 0x0008U
#define PI 3.14159265358979323846
#define SDO_US 50000
#define HIST 256
#define TRACE_BUDGET 80000U
#define TRACE_AUX 1024U
#define KIND_TX 1
#define KIND_RX 2
static D2dProfile p;
static unsigned test_no,cycle,complete;
static bool failed,streaming,trace_overflow,control_written,cleanup;
static const char *reason="none";
static uint32_t trace_n,trace_cap,frames,other_frames,emcy;
static D2dBusInfo before,after;
typedef struct {int64_t us; uint32_t seq; uint16_t cyc,id; uint8_t kind,dlc,data[8];} Trace;
static Trace *trace;
typedef struct {int64_t min,max,sum;uint32_t n,bin[HIST];} Stat;
static Stat release_stat,period_stat,cycle_stat,age_stat[D2D_MAX_NODES],feedback_stat[D2D_MAX_NODES];
static int64_t last_release,hb[D2D_MAX_NODES],fb_us[D2D_MAX_NODES],rpdo_done[D2D_MAX_NODES];
static AvatarMFeedback fb[D2D_MAX_NODES];
static bool staged[D2D_MAX_NODES],seen[D2D_MAX_NODES];
static int32_t previous_expected[D2D_MAX_NODES];
static int64_t peak_error[D2D_MAX_NODES];
static uint32_t bin_width;
static bool stop_sent,disable_verified,sdo_ambiguous;

/* Deterministic scheduler test transport. No TWAI init or hardware send.
 * The actual run_cycles() logic below is exercised; virtual times are
 * inputs, not measured latency. All production lab profiles stay locked. */
typedef enum { SIM_OK, SIM_MISSING, SIM_DUPLICATE, SIM_BAD_STATUS,
    SIM_TX_FAIL, SIM_LATE, SIM_FOREIGN_SYNC, SIM_BUS_ERROR, SIM_STALE_HB,
    SIM_HB_OK, SIM_HB_TX_FAIL, SIM_HB_LATE, SIM_HB_NODE_LOSS, SIM_HB_SLOW,
    SIM_MOVE_OK, SIM_MOVE_STUCK, SIM_MOVE_PARTIAL } SimCase;
static bool sim_active;
static SimCase sim_case;
static int64_t sim_us;
/* D08-J real-clock synthetic transport. Never initializes TWAI. */
static bool sim_wall,sim_wall_fault,sim_wall_timer_error;
static esp_timer_handle_t sim_wall_timer;
static TaskHandle_t sim_wall_owner;
static void sim_wall_wake(void *arg){(void)arg;xTaskNotifyGive(sim_wall_owner);}
static int64_t sim_clock(void){if(sim_wall)sim_us=esp_timer_get_time();return sim_us;}
static bool sim_wall_until(int64_t target){
    while(sim_clock()<target){
        int64_t left=target-sim_us;
        (void)esp_timer_stop(sim_wall_timer);
        if(esp_timer_start_once(sim_wall_timer,(uint64_t)left)!=ESP_OK){sim_wall_timer_error=true;return false;}
        (void)ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS((uint32_t)(left/1000)+20U)+1U);
        (void)esp_timer_stop(sim_wall_timer);
    }
    return true;
}
static bool sim_tx_delay(int64_t duration,int64_t deadline){
    int64_t end=sim_clock()+duration;
    if(end>=deadline)return false;
    if(sim_wall){if(!sim_wall_until(end))return false;}
    else sim_us=end;
    return sim_clock()<deadline;
}
static unsigned sim_tx_mask,sim_rx_mask,sim_syncs,sim_bad_sync,sim_rpdo;
static D2dBusInfo sim_bus;
static D2dRx sim_queue[16];
static unsigned sim_n;
/* Controller heartbeat service: virtual or isolated synthetic-peer tests only.
 * Real actuator startup/recovery remains unqualified. */
#define CONTROLLER_HB_PERIOD_US 100000LL
#define CONTROLLER_HB_BUDGET_US 2000LL
static bool controller_hb_active;
static bool hil_active;
static int64_t controller_hb_due,controller_hb_last,controller_hb_max_gap;
static unsigned controller_hb_sent,sim_hb_attempts,sim_hb_completed;
static int64_t sim_motor_hb_due[D2D_MAX_NODES];
static int32_t sim_staged_pos[D2D_MAX_NODES],sim_applied_pos[D2D_MAX_NODES];
static unsigned sim_move_peak[D2D_MAX_NODES];
static bool sim_move_case(void){return sim_case>=SIM_MOVE_OK;}
static bool sim_hb_case(void){return sim_case>=SIM_HB_OK&&sim_case<=SIM_HB_SLOW;}
static unsigned sim_next_motor_hb(void){
    unsigned best=D2D_MAX_NODES;
    if(sim_hb_case())for(unsigned i=0;i<p.count;i++)
        if(sim_motor_hb_due[i]!=INT64_MAX&&(best==D2D_MAX_NODES||
           sim_motor_hb_due[i]<sim_motor_hb_due[best]))best=i;
    return best;
}
static bool sim_enqueue(const CanFrame *f,int64_t t){
    if(sim_n>=sizeof sim_queue/sizeof sim_queue[0])return false;
    unsigned j=sim_n++;
    while(j&&sim_queue[j-1].us>t){sim_queue[j]=sim_queue[j-1];--j;}
    sim_queue[j]=(D2dRx){.us=t,.frame=*f};
    return true;
}
static bool scheduler_pop(D2dRx *r){
    if(!sim_active)return d2d_pop(r);
    (void)sim_clock();
    unsigned h=sim_next_motor_hb();
    if(h<D2D_MAX_NODES&&sim_motor_hb_due[h]<=sim_us&&
       (!sim_n||sim_motor_hb_due[h]<=sim_queue[0].us)){
        *r=(D2dRx){.us=sim_motor_hb_due[h]};
        if(!canopen_heartbeat_build(p.motor[h].id,CANOPEN_HEARTBEAT_OPERATIONAL,&r->frame))
            return false;
        sim_motor_hb_due[h]+=CONTROLLER_HB_PERIOD_US;
        return true;
    }
    if(!sim_n||sim_queue[0].us>sim_us)return false;
    *r=sim_queue[0];--sim_n;
    memmove(sim_queue,sim_queue+1,sim_n*sizeof sim_queue[0]);
    if(r->frame.id>=0x481U&&r->frame.id<=0x486U)
        sim_rx_mask|=1U<<(r->frame.id-0x481U);
    return true;
}
static bool scheduler_wait(int64_t deadline){
    if(!sim_active)return d2d_wait(deadline);
    if(sim_clock()>=deadline)return false;
    int64_t next=sim_n&&sim_queue[0].us<deadline?sim_queue[0].us:deadline;
    unsigned h=sim_next_motor_hb();
    if(h<D2D_MAX_NODES&&sim_motor_hb_due[h]<next)next=sim_motor_hb_due[h];
    if(next<sim_us)next=sim_us;
    if(sim_wall){if(!sim_wall_until(next))return false;}
    else sim_us=next;
    return sim_clock()<deadline;
}
static bool scheduler_info(D2dBusInfo *out){
    if(!sim_active)return d2d_info(out);
    *out=sim_bus;return true;
}
static bool scheduler_ok(void){
    return sim_active?(sim_bus.drops==0U&&!sim_wall_timer_error):d2d_transport_ok();
}
static bool scheduler_send(const CanFrame *f,int64_t deadline,int64_t *done){
    if(!sim_active)return d2d_send(f,deadline,done);
    (void)sim_clock();
    if(f->id==0x77FU&&f->dlc==1U&&f->data[0]==5U){
        if(!controller_hb_active)return false;
        ++sim_hb_attempts;
        if(sim_case==SIM_HB_TX_FAIL&&sim_hb_attempts==2U)return false;
        if(sim_case==SIM_HB_SLOW&&sim_hb_attempts==2U){sim_us=deadline;return false;}
        if(!sim_tx_delay(60,deadline))return false;
        *done=sim_us;++sim_hb_completed;return true;
    }
    if(sim_us+120>=deadline)return false;
    if(f->id==0x80U&&f->dlc==0U){
        unsigned mask=(1U<<p.count)-1U;
        if(sim_tx_mask!=mask||sim_rx_mask!=mask){++sim_bad_sync;return false;}
        if(sim_move_case()){
            for(unsigned i=0;i<p.count;i++){
                if(sim_case!=SIM_MOVE_STUCK||i!=2U)sim_applied_pos[i]=sim_staged_pos[i];
                unsigned d=(unsigned)abs(sim_applied_pos[i]-1000);
                if(d>sim_move_peak[i])sim_move_peak[i]=d;
            }
        }
        if(!sim_tx_delay(60,deadline))return false;
        ++sim_syncs;sim_tx_mask=sim_rx_mask=0;
        *done=sim_us;return true;
    }
    if(f->id<0x501U||f->id>=0x501U+p.count||f->dlc!=4U)return false;
    unsigned id=f->id-0x500U;
    if((sim_case==SIM_TX_FAIL||(sim_case==SIM_MOVE_PARTIAL&&cycle==8U))&&id==3U)return false;
    int32_t target_pos=0;
    if(!avatar_m_parse_rpdo4((uint8_t)id,f,&target_pos))return false;
    if(sim_move_case()){
        if(target_pos<900||target_pos>1100)return false;
        sim_staged_pos[id-1U]=target_pos;
    }else if(target_pos!=1000)return false;
    if(!sim_tx_delay(120,deadline))return false;
    ++sim_rpdo;sim_tx_mask|=1U<<(id-1U);
    *done=sim_us;
    if((sim_case==SIM_MISSING&&id==3U)||(sim_wall&&sim_wall_fault&&cycle==125U))return true;
    CanFrame feedback={0};
    uint16_t status=(sim_case==SIM_BAD_STATUS&&id==3U)?0x043FU:0x0437U;
    if(!avatar_m_build_tpdo4((uint8_t)id,sim_move_case()?sim_applied_pos[id-1U]:1000,status,&feedback))return false;
    int64_t arrival=sim_case==SIM_LATE&&id==3U?deadline+10:sim_us+100;
    if(!sim_enqueue(&feedback,arrival))return false;
    if(sim_case==SIM_DUPLICATE&&id==3U&&!sim_enqueue(&feedback,arrival+1))return false;
    if(sim_case==SIM_FOREIGN_SYNC&&id==3U){
        CanFrame foreign={0};avatar_m_build_sync(&foreign);
        if(!sim_enqueue(&foreign,arrival+1))return false;
    }
    if(sim_case==SIM_BUS_ERROR&&id==3U)sim_bus.errors=1U;
    return true;
}

static bool error(const char *why){if(!failed)reason=why;failed=true;return false;}
static int64_t now(void){return sim_active?sim_clock():esp_timer_get_time();}
static int64_t absdiff(int32_t a,int32_t b){return llabs((long long)a-b);}
static void stat(Stat *s,int64_t v){if(v<0)v=0;if(!s->n||v<s->min)s->min=v;if(!s->n||v>s->max)s->max=v;s->n++;s->sum+=v;uint64_t b=(uint64_t)v/bin_width;if(b>=HIST)b=HIST-1;s->bin[b]++;}
static void stats(const char *label,unsigned id,const Stat *s){if(!s->n)return;uint32_t n=0,q50=(s->n+1)/2,q99=(s->n*99+99)/100;unsigned b50=0,b99=0;bool found=false;for(unsigned b=0;b<HIST;b++){n+=s->bin[b];if(!found&&n>=q50){b50=b;found=true;}if(n>=q99){b99=b;break;}}printf("STAT,%s,%u,%u,%" PRId64 ",%.2f,%u,%u,%" PRId64 "\n",label,id,(unsigned)s->n,s->min,(double)s->sum/s->n,(unsigned)((b50+1)*bin_width),(unsigned)((b99+1)*bin_width),s->max);}
static void record(uint8_t kind,const CanFrame *f,int64_t t){frames++;if(!trace)return;if(trace_n==trace_cap){trace_overflow=true;error("trace_capacity");return;}Trace *r=&trace[trace_n++];*r=(Trace){.us=t,.seq=frames,.cyc=(uint16_t)cycle,.id=f->id,.kind=kind,.dlc=f->dlc};memcpy(r->data,f->data,8);}
static bool in_range(int32_t v,int32_t low,int32_t high){return v>=low&&v<=high;}
static bool steps_ok(const D2dStep *s,unsigned n){if(!n||n>D2D_MAX_STEPS)return false;for(unsigned i=0;i<n;i++)if(!s[i].mask||!(s[i].mask&FAULT)||(s[i].expected&FAULT)||(s[i].expected&~s[i].mask)||(s[i].word&0x80)||s[i].settle_ms>500)return false;return true;}
static bool profile_ok(void){
    if(!p.approved||!p.pre_sync_feedback_verified||!p.static_hold_verified||!p.stop_without_sync_verified||!p.cache_recovery_verified)return false;
#ifdef DREG4S_IMAGE
    if(p.no_controller_heartbeat_required==p.controller_heartbeat_verified)return false;
#else
    if(!p.no_controller_heartbeat_required)return false;
#endif
    if((test_no==9&&p.count!=2)||(test_no==10&&p.count!=3&&p.count!=6)||(test_no!=9&&test_no!=10&&p.count!=1))return false;
    if(p.count==1&&p.motor[0].id!=TEST_NODE)return false;
    if(p.count>1&&!p.group_fixture_approved)return false;
    if(p.cycles<1||p.cycles>10000||p.period_us<1000||p.period_us>100000||!p.release_jitter_us||p.release_jitter_us>=p.period_us||p.feedback_timeout_us<p.period_us||p.feedback_timeout_us>500000||!p.stop_budget_us||p.stop_budget_us>3000000)return false;
    if((test_no==7||test_no==9||test_no==11||test_no==12)&&!p.full_trace)return false;
    if(test_no==12&&!p.motion)return false;
    if(p.motion&&(p.hold_cycles<2||p.move_cycles<4||p.hold_cycles+p.move_cycles+2>=p.cycles))return false;
    if(!p.motion&&p.cycles<10)return false;
    if(test_no==11&&p.motion)return false;
    for(unsigned i=0;i<p.count;i++){
        D2dMotor *m=&p.motor[i];if(!canopen_node_id_valid(m->id)||!m->heartbeat_ms||m->heartbeat_timeout_us<=(uint32_t)m->heartbeat_ms*1000||m->heartbeat_timeout_us>5000000||!m->sync_setting||m->rpdo_type!=1||m->tpdo_type!=255)return false;
        for(unsigned j=0;j<i;j++)if(m->id==p.motor[j].id)return false;
        if(!m->initial_mask||!(m->initial_mask&FAULT)||(m->initial_status&FAULT)||(m->initial_status&~m->initial_mask)||!m->run_mask||!(m->run_mask&FAULT)||(m->run_status&FAULT)||(m->run_status&~m->run_mask)||!m->neutral_tolerance_raw||!m->tracking_tolerance_raw)return false;
        if(m->lower_cmd>=m->upper_cmd||m->lower_feedback>=m->upper_feedback||!in_range(m->neutral_cmd,m->lower_cmd,m->upper_cmd)||!in_range(m->reference_feedback,m->lower_feedback,m->upper_feedback))return false;
        if(!steps_ok(m->enable,m->enable_n)||!steps_ok(m->stop,m->stop_n)||!steps_ok(m->disable,m->disable_n))return false;
        if(!isfinite(m->command_counts_per_rad)||!isfinite(m->feedback_counts_per_rad))return false;
        if((test_no==11||test_no==12)&&(m->command_counts_per_rad==0||m->feedback_counts_per_rad==0))return false;
        if(p.motion){double t=p.move_cycles*p.period_us/1e6,a=fabs(m->amplitude_rad);if(!isfinite(a)||a<=0||!isfinite(m->command_counts_per_rad)||m->command_counts_per_rad==0||!isfinite(m->feedback_counts_per_rad)||m->feedback_counts_per_rad==0||!isfinite(m->max_speed_rad_s)||!isfinite(m->max_accel_rad_s2)||a*PI/t>m->max_speed_rad_s||a*2*PI*PI/(t*t)>m->max_accel_rad_s2)return false;
            double c=m->neutral_cmd+m->command_counts_per_rad*m->amplitude_rad,f=m->reference_feedback+m->feedback_counts_per_rad*m->amplitude_rad;if(!isfinite(c)||!isfinite(f)||c<m->lower_cmd||c>m->upper_cmd||f<m->lower_feedback||f>m->upper_feedback)return false;
        }
    }return true;
}
static void park(void){for(;;)vTaskDelay(pdMS_TO_TICKS(1000));}
static bool arm(void){
    printf("Type r then Enter only after independent stop and approved fixture/limits are verified.\n");
#ifdef DREG4S_IMAGE
    return test_confirm_motion();
#else
    return test_confirm_run();
#endif
}
static bool transport(void){return scheduler_ok()||error("transport_failure");}
static bool send(const CanFrame *f,int64_t deadline,int64_t *t){if(!scheduler_send(f,deadline,t))return error("tx_failure_or_deadline");record(KIND_TX,f,*t);return !trace_overflow||cleanup;}
/* Service only at a cycle boundary, never between staging and SYNC.
 * Absolute phase, no catch-up burst or retry; fail before new RPDOs if
 * heartbeat delivery is overdue or its completion is uncertain. */
static bool controller_heartbeat_service(int64_t cycle_end){
    if(!controller_hb_active)return true;
    if(!sim_active&&!hil_active
#ifdef DREG4S_IMAGE
       &&!p.controller_heartbeat_verified
#endif
    )return error("heartbeat_hardware_not_reviewed");
    int64_t t=now();
    if(t<controller_hb_due)return true;
    int64_t deadline=controller_hb_due+CONTROLLER_HB_BUDGET_US;
    if(deadline>cycle_end)deadline=cycle_end;
    if(t>=deadline)return error("controller_heartbeat_overdue");
    CanFrame f={0};int64_t done=0;
    if(!canopen_heartbeat_build(127U,CANOPEN_HEARTBEAT_OPERATIONAL,&f))
        return error("controller_heartbeat_build");
    if(!send(&f,deadline,&done))return false;
    if(done>=deadline||now()>=deadline)return error("controller_heartbeat_deadline");
    if(controller_hb_last){
        int64_t gap=done-controller_hb_last;
        if(gap>controller_hb_max_gap)controller_hb_max_gap=gap;
        if(gap>CONTROLLER_HB_PERIOD_US+CONTROLLER_HB_BUDGET_US)
            return error("controller_heartbeat_gap");
    }
    controller_hb_last=done;++controller_hb_sent;
    controller_hb_due+=CONTROLLER_HB_PERIOD_US;
    return true;
}
static bool observe(const D2dRx *r){const CanFrame *f=&r->frame;record(KIND_RX,f,r->us);if(trace_overflow&&!cleanup)return false;for(unsigned i=0;i<p.count;i++){
    const D2dMotor *m=&p.motor[i];if(f->id==canopen_rpdo4_id(m->id)||f->id==canopen_sdo_rx_id(m->id))return error("foreign_controller_command");
    if(f->id==canopen_heartbeat_id(m->id)){if(f->dlc!=1||f->data[0]!=5)return error("heartbeat_state");hb[i]=r->us;return true;}
    if(f->id==0x80U+m->id){emcy++;return error("emergency_frame");}
    if(f->id==canopen_tpdo4_id(m->id)){AvatarMFeedback v;if(f->dlc!=6||!avatar_m_parse_tpdo4(m->id,f,&v))return error("malformed_tpdo");if((v.statusword&FAULT)||!in_range(v.actual_position,m->lower_feedback,m->upper_feedback))return error("feedback_fault_or_limit");if(streaming){if((v.statusword&m->run_mask)!=m->run_status||!staged[i]||seen[i]||r->us<rpdo_done[i])return error("unmatched_tpdo");int64_t e=absdiff(v.actual_position,previous_expected[i]);if(e>peak_error[i])peak_error[i]=e;if(e>m->tracking_tolerance_raw||((!p.motion||cycle<=p.hold_cycles||cycle>p.hold_cycles+p.move_cycles+2)&&absdiff(v.actual_position,m->reference_feedback)>m->neutral_tolerance_raw))return error("tracking_limit");seen[i]=true;stat(&feedback_stat[i],r->us-rpdo_done[i]);}fb[i]=v;fb_us[i]=r->us;return true;}
    }if(f->id==0x80)return error("foreign_sync");other_frames++;if(hil_active)return error("hil_foreign_frame");return true;}
static bool fresh(int64_t t,bool check_fb){for(unsigned i=0;i<p.count;i++){if(!hb[i]||t-hb[i]>p.motor[i].heartbeat_timeout_us)return error("heartbeat_timeout");if(check_fb&&(!fb_us[i]||t-fb_us[i]>p.feedback_timeout_us))return error("feedback_timeout");}return true;}
static bool drain(void){D2dRx r;unsigned n=0;while(scheduler_pop(&r)){if(++n>128)return error("rx_backlog");if(!observe(&r)&&!cleanup)return false;for(unsigned i=0;i<p.count;i++)if(r.frame.id==canopen_sdo_tx_id(p.motor[i].id))return error("orphan_sdo");}return transport();}
static bool sdo_inner(unsigned i,uint16_t idx,uint8_t sub,uint8_t width,uint32_t *value,bool write,int64_t limit){CanFrame f;D2dRx r;CanopenSdoResponse q={0};uint8_t id=p.motor[i].id;int64_t t=0,deadline=now()+SDO_US;if(deadline>limit)deadline=limit;if(!drain()||now()>=deadline)return false;if(write){if(idx!=0x6040||width!=2||!canopen_sdo_build_write_u16(id,idx,sub,(uint16_t)*value,&f))return error("write_not_allowed");}else if(!canopen_sdo_build_read(id,idx,sub,&f))return false;if(!send(&f,deadline,&t))return false;do{while(scheduler_pop(&r)){bool observed=observe(&r);if(!observed&&!cleanup)return false;if(r.frame.id!=canopen_sdo_tx_id(id)){for(unsigned j=0;j<p.count;j++)if(r.frame.id==canopen_sdo_tx_id(p.motor[j].id))return error("unexpected_sdo");continue;}if(r.us<t||now()>=deadline||!canopen_sdo_parse_response(id,&r.frame,&q)||q.index!=idx||q.subindex!=sub)return error("sdo_mismatch");if(write)return q.type==CANOPEN_SDO_RESPONSE_WRITE_OK||error("sdo_write_abort");if(q.type!=CANOPEN_SDO_RESPONSE_READ||q.data_size!=width)return error("sdo_read_abort_or_width");*value=q.value;return true;}}while(scheduler_wait(deadline));return error("sdo_timeout");}
static bool sdo(unsigned i,uint16_t idx,uint8_t sub,uint8_t width,uint32_t *value,bool write,int64_t limit){bool ok=sdo_inner(i,idx,sub,width,value,write,limit);if(!ok)sdo_ambiguous=true;return ok;}
static bool expect(unsigned i,uint16_t idx,uint8_t sub,uint8_t width,uint32_t expected,uint32_t mask,int64_t end){uint32_t v=0;if(!sdo(i,idx,sub,width,&v,false,end))return false;return ((v&mask)==expected)||error("precheck_or_status_mismatch");}
#define EX(idx,sub,w,val) expect(i,idx,sub,w,(uint32_t)(val),UINT32_MAX,end)
static bool precheck(unsigned i){D2dMotor *m=&p.motor[i];int64_t end=now()+2000000;uint32_t v=0;int32_t pos;
    if(!EX(0x6060,0,1,7)||!EX(0x6040,0,2,m->initial_cw)||!expect(i,0x6041,0,2,m->initial_status,m->initial_mask,end)||!EX(0x607A,0,4,m->neutral_cmd)||!EX(0x1017,0,2,m->heartbeat_ms)||!EX(0x261C,0,2,m->sync_setting)||!EX(0x1403,1,4,canopen_rpdo4_id(m->id))||!EX(0x1403,2,1,m->rpdo_type)||!EX(0x1603,0,1,1)||!EX(0x1603,1,4,0x607A0020)||!EX(0x1803,1,4,canopen_tpdo4_id(m->id))||!EX(0x1803,2,1,m->tpdo_type)||!EX(0x1A03,0,1,2)||!EX(0x1A03,1,4,0x60640020)||!EX(0x1A03,2,4,0x60410010))return false;
    if(m->serial&&!EX(0x1018,4,4,m->serial))return false;
#ifdef DREG4S_IMAGE
    if(!EX(0x260E,0,2,0)||!sdo(i,0x1016,0,1,&v,false,end)||v>1U||
       (p.controller_heartbeat_verified?(v!=1U||!EX(0x1016,1,4,0x007F07D0)): (v&&!EX(0x1016,1,4,0U))))
        return error("heartbeat_consumer_profile");
#endif
    if(!sdo(i,0x6064,0,4,&v,false,end))return false;
    memcpy(&pos,&v,4);
    if(!in_range(pos,m->lower_feedback,m->upper_feedback)||absdiff(pos,m->reference_feedback)>m->neutral_tolerance_raw)return error("neutral_mismatch");
    previous_expected[i]=m->reference_feedback;
    return true;
}
#undef EX
static bool await_hb(void){int64_t end=now()+5000000;do{if(!drain())return false;bool all=true;for(unsigned i=0;i<p.count;i++)if(!hb[i]||now()-hb[i]>p.motor[i].heartbeat_timeout_us)all=false;if(all)return true;}while(scheduler_wait(end));return error("initial_heartbeat_timeout");}
static bool sample_neutral(unsigned i,int64_t end){uint32_t v=0;int32_t pos;if(!sdo(i,0x6064,0,4,&v,false,end))return false;memcpy(&pos,&v,4);return (absdiff(pos,p.motor[i].reference_feedback)<=p.motor[i].neutral_tolerance_raw&&in_range(pos,p.motor[i].lower_feedback,p.motor[i].upper_feedback))||error("enable_displacement");}
static bool execute_steps(unsigned i,const D2dStep *s,unsigned n,int64_t end,bool enabling){
    for(unsigned k=0;k<n;k++){
        uint32_t word=s[k].word;
        if(now()>=end||(!cleanup&&!fresh(now(),false))||!controller_heartbeat_service(end))return false;
        control_written=true;
        if(!sdo(i,0x6040,0,2,&word,true,end))return false;
        int64_t settle=now()+(int64_t)s[k].settle_ms*1000;
        if(settle>end)return false;
        while(now()<settle){
            if(!controller_heartbeat_service(end)||(!drain()&&!cleanup))return false;
            if(enabling&&!sample_neutral(i,end))return false;
            int64_t next=settle;
            if(controller_hb_active&&controller_hb_due<next)next=controller_hb_due;
            if(now()<next)(void)scheduler_wait(next);
            if(!transport())return false;
        }
        if(!expect(i,0x6041,0,2,s[k].expected,s[k].mask,end))return false;
        if(enabling&&!sample_neutral(i,end))return false;
    }
    return true;
}
static bool target(unsigned i,unsigned k,int32_t *cmd,int32_t *expected){D2dMotor *m=&p.motor[i];double a=0;if(p.motion&&k>=p.hold_cycles&&k<=p.hold_cycles+p.move_cycles){double x=(double)(k-p.hold_cycles)/p.move_cycles;a=m->amplitude_rad*0.5*(1-cos(2*PI*x));}double c=m->neutral_cmd+m->command_counts_per_rad*a,e=m->reference_feedback+m->feedback_counts_per_rad*a;if(!isfinite(c)||!isfinite(e)||c<INT32_MIN||c>INT32_MAX||e<INT32_MIN||e>INT32_MAX)return false;*cmd=(int32_t)llround(c);*expected=(int32_t)llround(e);return in_range(*cmd,m->lower_cmd,m->upper_cmd)&&in_range(*expected,m->lower_feedback,m->upper_feedback);}
static bool bus_clean(void){D2dBusInfo b;if(!scheduler_info(&b)||b.drops||b.tec||b.rec||b.errors!=before.errors||b.state!=before.state)return error("can_error_counters");return true;}
static bool run_cycles(void){int64_t release=now()+p.period_us;streaming=true;for(cycle=1;cycle<=p.cycles;cycle++,release+=p.period_us){while(now()<release){if(!drain()||!fresh(now(),cycle>1))return false;if(now()<release)(void)scheduler_wait(release);if(!transport())return false;}int64_t actual=now(),end=release+p.period_us;CanFrame marker={0};record(3,&marker,release);record(4,&marker,actual);if(trace_overflow)return false;stat(&release_stat,actual-release);if(last_release)stat(&period_stat,actual-last_release);last_release=actual;if(actual-release>p.release_jitter_us||actual>=end||!fresh(actual,cycle>1)||!bus_clean())return error("release_or_bus_deadline");
        if(!controller_heartbeat_service(end)||!drain()||!fresh(now(),cycle>1)||!bus_clean())return false;
        memset(staged,0,sizeof staged);memset(seen,0,sizeof seen);int32_t next[D2D_MAX_NODES];
        for(unsigned i=0;i<p.count;i++){CanFrame f;int32_t cmd;if(!target(i,cycle-1,&cmd,&next[i])||!avatar_m_build_rpdo4(p.motor[i].id,cmd,&f))return error("target_limit");if(!send(&f,end,&rpdo_done[i]))return false;staged[i]=true;if(!drain())return false;}
        for(;;){if(!drain()||!fresh(now(),false))return false;bool all=true;for(unsigned i=0;i<p.count;i++)if(!seen[i])all=false;if(all)break;if(!scheduler_wait(end))return error("missing_tpdo_before_sync");}
        if(now()>=end||!bus_clean())return error("pre_sync_deadline");
        for(unsigned i=0;i<p.count;i++){
            int64_t a=now()-fb_us[i];
            stat(&age_stat[i],a);
            if(a>p.feedback_timeout_us)return error("stale_pre_sync");
        }
        CanFrame f;int64_t synced=0;avatar_m_build_sync(&f);if(!send(&f,end,&synced))return false;stat(&cycle_stat,synced-release);complete++;for(unsigned i=0;i<p.count;i++)previous_expected[i]=next[i];
    }streaming=false;return true;}
static void dump(void){
    printf("META,D%02u,count=%u,period_us=%u,cycles=%u,completed=%u,motion=%u,trace=%u\n",test_no,p.count,(unsigned)p.period_us,p.cycles,complete,p.motion,p.full_trace);
    for(unsigned i=0;i<p.count;i++){D2dMotor *m=&p.motor[i];printf("MOTOR,%u,%" PRId32 ",%" PRId32 ",%.12g,%.12g,%" PRId64 "\n",m->id,m->neutral_cmd,m->reference_feedback,m->command_counts_per_rad,m->feedback_counts_per_rad,peak_error[i]);}
    printf("FRAME,seq,cycle,t_us,event,id,dlc,data_hex\n");
    for(uint32_t j=0;j<trace_n;j++){Trace *r=&trace[j];const char *k=r->kind==1?"TX_DONE":r->kind==2?"RX":r->kind==3?"SCHEDULED":"RELEASE";printf("FRAME,%" PRIu32 ",%u,%" PRId64 ",%s,%03X,%u,",r->seq,r->cyc,r->us,k,r->id,r->dlc);for(unsigned b=0;b<r->dlc;b++)printf("%02X",r->data[b]);putchar('\n');}
    printf("STAT,metric,node,count,min_us,mean_us,median_upper_us,p99_upper_us,max_us\n");stats("release_lateness",0,&release_stat);stats("release_interval",0,&period_stat);stats("cycle_to_sync",0,&cycle_stat);
    for(unsigned i=0;i<p.count;i++){stats("feedback_latency",p.motor[i].id,&feedback_stat[i]);stats("feedback_age_at_sync",p.motor[i].id,&age_stat[i]);}
    printf("BUS,tec=%u,rec=%u,errors=%u,drops=%u,rx_high_water=%u,state=%d\n",(unsigned)after.tec,(unsigned)after.rec,(unsigned)after.errors,(unsigned)after.drops,(unsigned)after.high_water,after.state);
    printf("COUNTS,records=%u,stored=%u,capacity=%u,overflow=%u,other=%u,emcy=%u\n",(unsigned)frames,(unsigned)trace_n,(unsigned)trace_cap,trace_overflow,(unsigned)other_frames,(unsigned)emcy);
    printf("STOP,%s\nDISABLE,%s\n",stop_sent?"VERIFIED_STATUS":"UNVERIFIED",disable_verified?"VERIFIED_STATUS":"UNVERIFIED");
    printf("RESULT,D%02u,%s,%s\n",test_no,failed?"FAIL": "SOFTWARE_PASS",reason);
    if(!p.full_trace)printf("TRACE,SUMMARY_ONLY - full run trace not captured; do not claim full trace qualification\n");
    printf("LAB_ACCEPTANCE,PENDING physical observations, independent stop, cache recovery and plan-specific evidence\n");
#ifdef DREG4S_IMAGE
    printf("DREG4S_END,%s,cycles=%u\n",failed?"FAIL":"COMPLETE",complete);
    fflush(stdout);
#endif
}
void d2d_run(unsigned test){
    hil_active=false;controller_hb_active=false;test_no=test;setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D%02u: POSITION INTERPOLATION =====\n",test);
#ifdef DREG4S_IMAGE
    const D2dProfile configured=J2_STREAM_PROFILE;
    if(test!=12||TEST_JOINT!=2U||TEST_NODE!=2U)return;
    p=configured;
#else
    if(test==9U||test==10U){
        p=lab_group_profiles[test-9U];
        printf("Reviewed multi-actuator profile required.\n");
    }else{
        unsigned joint=TEST_JOINT,slot;
        if(test==7U)slot=0U;else if(test==8U)slot=1U;
        else if(test==11U)slot=2U;else if(test==12U)slot=3U;
        else return;
        printf("Physical joint J%u, selected node %u\n",joint,(unsigned)TEST_NODE);
        if(joint<1U||joint>6U){printf("BLOCKED: explicit reviewed joint required. No CAN initialized.\n");return;}
        p=lab_single_profiles[joint-1U][slot];
    }
#endif
    if(!profile_ok()){printf("BLOCKED: complete reviewed lab profile and match selected TEST_NODE for single-axis tests. No CAN initialized or motion commands sent.\n");return;}
    bin_width=(p.period_us+HIST-2)/(HIST-1);if(!bin_width)bin_width=1;
    if(p.full_trace){trace_cap=TRACE_BUDGET/sizeof(Trace);uint64_t need=(uint64_t)p.cycles*(2*p.count+3)+512U;if(need>trace_cap){printf("BLOCKED: full trace exceeds RAM budget (estimate=%llu records, capacity=%u). Use shorter capture or summary-only D08/D10.\n",(unsigned long long)need,(unsigned)trace_cap);return;}trace=calloc(trace_cap,sizeof *trace);if(!trace){printf("BLOCKED: trace allocation failed.\n");return;}}
    printf("Only verified mode 7, RPDO4/TPDO4 pre-SYNC feedback, default IDs and the reviewed heartbeat profile.\n");
    printf("Confirm D01-D06 per motor, D07/D08 before group runs, D09 before D10; prior timing/logging before D12.\n");
    printf("Verify 2A neutralization, NMT operational, 1 Mbit/s, no other controller/SYNC, safe stop without SYNC and cached target recovery.\n");
    printf("Count=%u period=%u us cycles=%u motion=%u. No serial output during active cycles.\n",p.count,(unsigned)p.period_us,p.cycles,p.motion);
    if(!arm()){free(trace);printf("CANCELLED\n");return;}
    if(!d2d_bus_init()){free(trace);printf("BLOCKED: TWAI initialization\n");park();return;}
    if(!scheduler_info(&before)||before.tec||before.rec||before.drops){printf("BLOCKED: bus baseline\n");(void)d2d_bus_quiet();free(trace);park();return;}
    bool ok=true;
    for(unsigned i=0;i<p.count&&ok;i++)ok=precheck(i);
    if(ok)ok=await_hb()&&bus_clean();
    if(!ok){error("precheck_failed");(void)scheduler_info(&after);(void)d2d_bus_quiet();dump();free(trace);park();return;}
#ifdef DREG4S_IMAGE
    controller_hb_active=p.controller_heartbeat_verified;
    controller_hb_due=now();
#endif
    /* Enable individually at an externally verified neutral cache. No new
     * motion demands until every motor has passed the enable/status gate. */
    for(unsigned i=0;i<p.count&&ok;i++){D2dMotor *m=&p.motor[i];ok=execute_steps(i,m->enable,m->enable_n,now()+2000000,true);}
    for(unsigned i=0;i<p.count&&ok;i++){D2dMotor *m=&p.motor[i];ok=expect(i,0x6041,0,2,m->run_status,m->run_mask,now()+SDO_US)&&sample_neutral(i,now()+SDO_US);}
    if(ok)ok=run_cycles();
    if(!ok)error("sequence_failed");
    streaming=false;cleanup=true;
    /* A partial group staging is never followed by SYNC. A TX timeout may
     * have left a frame in flight; independent stop is mandatory on fault.
     * Do not attempt SDO recovery when an earlier SDO is ambiguous. */
    if(control_written&&scheduler_ok()&&!sdo_ambiguous){
        int64_t limit=now()+p.stop_budget_us;bool st=true,dis=true;
        for(unsigned i=0;i<p.count;i++){D2dMotor *m=&p.motor[i];if(!execute_steps(i,m->stop,m->stop_n,limit,false)){st=false;if(sdo_ambiguous||!scheduler_ok()||now()>=limit)break;}}
        if(!sdo_ambiguous&&scheduler_ok()){for(unsigned i=0;i<p.count;i++){D2dMotor *m=&p.motor[i];if(!execute_steps(i,m->disable,m->disable_n,limit,false)){dis=false;if(sdo_ambiguous||!scheduler_ok()||now()>=limit)break;}}}else dis=false;
        stop_sent=st;disable_verified=dis;
    }
    if(!stop_sent||!disable_verified)error("stop_unverified");
#ifdef DREG4S_IMAGE
    if(disable_verified){
        uint32_t speed=0;
        if(!sdo(0,0x606C,0,2,&speed,false,now()+SDO_US)||
           (speed!=0&&speed!=1&&speed!=65535U))error("disabled_speed_unverified");
    }
#endif
    if(!scheduler_info(&after)||after.errors!=before.errors||after.tec||after.rec||after.drops||after.state!=before.state||trace_overflow)error("final_bus_or_trace_error");
    if(!d2d_bus_quiet())error("twai_disable_failed");
    if(failed)printf("FAULT: USE INDEPENDENT STOP. Confirm safe state and clear staged targets using approved recovery. No restart.\n");
    dump();free(trace);park();
}


/* D08 s/h exercise the shared scheduler without a physical CAN interface.
 * No hardware profile is approved or changed by these tests. */
typedef struct {
    const char *name;SimCase kind;const char *expected;
    unsigned cycles,completed,hb_ok,hb_attempts;
} SimSpec;
static void simulate_cases(const SimSpec *cases,unsigned count,bool heartbeat){
    unsigned passed=0;
    for(unsigned j=0;j<count;j++){
        const SimSpec *c=&cases[j];
        sim_active=true;sim_case=c->kind;sim_us=1000000;
        sim_n=sim_syncs=sim_bad_sync=sim_rpdo=sim_tx_mask=sim_rx_mask=0;
        sim_hb_attempts=sim_hb_completed=controller_hb_sent=0;
        controller_hb_active=heartbeat;
        controller_hb_due=sim_us+2000;
        controller_hb_last=controller_hb_max_gap=0;
        if(sim_case==SIM_HB_LATE)controller_hb_due-=3000;
        memset(&sim_bus,0,sizeof sim_bus);memset(&before,0,sizeof before);
        memset(&p,0,sizeof p);p.count=6;p.cycles=c->cycles;p.period_us=2000;
        if(sim_move_case()){p.motion=true;p.hold_cycles=3;p.move_cycles=20;}
        p.release_jitter_us=100;p.feedback_timeout_us=4000;
        for(unsigned i=0;i<p.count;i++){
            D2dMotor *m=&p.motor[i];m->id=(uint8_t)(i+1);
            m->heartbeat_timeout_us=350000;m->run_mask=0xFFFFU;m->run_status=0x0437U;
            m->neutral_cmd=m->reference_feedback=1000;
            m->lower_cmd=m->lower_feedback=900;m->upper_cmd=m->upper_feedback=1100;
            m->neutral_tolerance_raw=m->tracking_tolerance_raw=8;
            sim_staged_pos[i]=sim_applied_pos[i]=1000;sim_move_peak[i]=0;
            if(sim_move_case()){
                /* Synthetic trajectory values only; not physical motor limits. */
                m->command_counts_per_rad=m->feedback_counts_per_rad=1000;
                m->amplitude_rad=(i%2U)?-0.1:0.1;
            }
            hb[i]=sim_us;fb_us[i]=0;previous_expected[i]=1000;peak_error[i]=0;
            sim_motor_hb_due[i]=sim_us+CONTROLLER_HB_PERIOD_US;
        }
        if(sim_case==SIM_STALE_HB)hb[2]=sim_us-350001;
        if(sim_case==SIM_HB_NODE_LOSS)sim_motor_hb_due[2]=INT64_MAX;
        failed=streaming=trace_overflow=cleanup=false;
        reason="none";cycle=complete=frames=other_frames=emcy=0;
        last_release=0;trace=NULL;trace_n=trace_cap=0;bin_width=10;
        memset(&release_stat,0,sizeof release_stat);memset(&period_stat,0,sizeof period_stat);
        memset(&cycle_stat,0,sizeof cycle_stat);memset(age_stat,0,sizeof age_stat);
        memset(feedback_stat,0,sizeof feedback_stat);
        bool ok=run_cycles();
        bool nominal=!strcmp(c->expected,"none");
        bool pass=(nominal?(ok&&!failed):(!ok&&failed))&&
            complete==c->completed&&sim_syncs==c->completed&&!sim_bad_sync&&
            !strcmp(reason,c->expected)&&controller_hb_sent==c->hb_ok&&
            sim_hb_completed==c->hb_ok&&sim_hb_attempts==c->hb_attempts;
        if(nominal&&sim_rpdo!=c->completed*6U)pass=false;
        if(heartbeat&&(sim_case==SIM_HB_TX_FAIL||sim_case==SIM_HB_SLOW||
           sim_case==SIM_HB_LATE)&&sim_rpdo!=c->completed*6U)pass=false;
        if(heartbeat&&controller_hb_sent>1U&&controller_hb_max_gap!=CONTROLLER_HB_PERIOD_US)pass=false;
        if(sim_move_case()){
            if(nominal)for(unsigned i=0;i<p.count;i++)
                if(sim_applied_pos[i]!=1000||sim_move_peak[i]!=100U||peak_error[i]!=0)pass=false;
            if(sim_case==SIM_MOVE_STUCK&&(sim_applied_pos[2]!=1000||peak_error[2]<=8))pass=false;
            if(sim_case==SIM_MOVE_PARTIAL&&(sim_rpdo!=c->completed*6U+2U||
                sim_applied_pos[0]==sim_staged_pos[0]))pass=false;
            printf("D08_Q_CASE,%s,%s,completed=%u,sync=%u,rpdo=%u,invalid_sync=%u,peak_error_node3=%" PRId64 ",reason=%s\n",
                c->name,pass?"PASS":"FAIL",complete,sim_syncs,sim_rpdo,sim_bad_sync,peak_error[2],reason);
            for(unsigned i=0;i<p.count;i++)
                printf("D08_Q_NODE,%u,applied=%" PRId32 ",staged=%" PRId32 ",peak=%u\n",
                    i+1U,sim_applied_pos[i],sim_staged_pos[i],sim_move_peak[i]);
        }else if(heartbeat)
            printf("D08_H_CASE,%s,%s,cycles=%u,sync=%u,rpdo=%u,hb_attempts=%u,hb_completed=%u,max_gap_us=%" PRId64 ",invalid_sync=%u,reason=%s\n",
                c->name,pass?"PASS":"FAIL",complete,sim_syncs,sim_rpdo,sim_hb_attempts,controller_hb_sent,controller_hb_max_gap,sim_bad_sync,reason);
        else
            printf("D08_S_CASE,%s,%s,cycles=%u,sync=%u,rpdo=%u,invalid_sync=%u,reason=%s\n",
                c->name,pass?"PASS":"FAIL",complete,sim_syncs,sim_rpdo,sim_bad_sync,reason);
        if(pass)++passed;
        controller_hb_active=false;sim_active=false;
    }
    printf("D08_%c_END,%s,passed=%u,total=%u,physical_can_tx=0\n",cases[0].kind>=SIM_MOVE_OK?'Q':(heartbeat?'H':'S'),
        passed==count?"PASS":"FAIL",passed,count);
    printf("Deterministic virtual-time scheduler evidence only; not physical timing or actuator qualification.\n");
}
void d2d_simulate(void){
    static const SimSpec cases[]={
        {"six_joint_nominal",SIM_OK,"none",20,20,0,0},
        {"missing_tpdo",SIM_MISSING,"missing_tpdo_before_sync",20,0,0,0},
        {"duplicate_tpdo",SIM_DUPLICATE,"unmatched_tpdo",20,0,0,0},
        {"feedback_fault",SIM_BAD_STATUS,"feedback_fault_or_limit",20,0,0,0},
        {"partial_tx_failure",SIM_TX_FAIL,"tx_failure_or_deadline",20,0,0,0},
        {"late_tpdo",SIM_LATE,"missing_tpdo_before_sync",20,0,0,0},
        {"foreign_sync",SIM_FOREIGN_SYNC,"foreign_sync",20,0,0,0},
        {"bus_error",SIM_BUS_ERROR,"can_error_counters",20,0,0,0},
        {"stale_heartbeat",SIM_STALE_HB,"heartbeat_timeout",20,0,0,0}
    };
    simulate_cases(cases,(unsigned)(sizeof cases/sizeof cases[0]),false);
}
void d2d_simulate_heartbeat(void){
    static const SimSpec cases[]={
        {"nominal_heartbeat",SIM_HB_OK,"none",200,200,4,4},
        {"heartbeat_tx_failure",SIM_HB_TX_FAIL,"tx_failure_or_deadline",200,50,1,2},
        {"overdue_heartbeat",SIM_HB_LATE,"controller_heartbeat_overdue",200,0,0,0},
        {"heartbeat_completion_deadline",SIM_HB_SLOW,"tx_failure_or_deadline",200,50,1,2},
        {"midstream_node_heartbeat_loss",SIM_HB_NODE_LOSS,"heartbeat_timeout",200,174,4,4}
    };
    simulate_cases(cases,(unsigned)(sizeof cases/sizeof cases[0]),true);
}

void d2d_simulate_trajectory(void){
    static const SimSpec cases[]={
        {"bidirectional_synthetic_trajectory",SIM_MOVE_OK,"none",28,28,0,0},
        {"stuck_feedback_node3",SIM_MOVE_STUCK,"tracking_limit",28,6,0,0},
        {"mid_trajectory_partial_stage",SIM_MOVE_PARTIAL,"tx_failure_or_deadline",28,7,0,0}
    };
    simulate_cases(cases,(unsigned)(sizeof cases/sizeof cases[0]),false);
}

/* Real ESP32 timer/task execution of the existing scheduler, one synthetic
 * stationary axis, no CAN init. Model 120us RPDO TX, 100us feedback delay,
 * 60us SYNC/HB TX; these are injected costs, not measured bus latency. */
void d2d_realtime_dryrun(void){
    unsigned passed=0;
    sim_wall_owner=xTaskGetCurrentTaskHandle();
    esp_timer_create_args_t cfg={.callback=sim_wall_wake,.name="d08_dryrun"};
    if(esp_timer_create(&cfg,&sim_wall_timer)!=ESP_OK){
        printf("D08_J_END,FAIL,reason=timer_create,physical_can_tx=0\n");return;
    }
    for(unsigned test=0;test<2U;++test){
        sim_active=true;sim_wall=true;sim_wall_fault=test!=0U;
        sim_wall_timer_error=false;hil_active=false;sim_case=SIM_HB_OK;
        sim_us=esp_timer_get_time();
        sim_n=sim_syncs=sim_bad_sync=sim_rpdo=sim_tx_mask=sim_rx_mask=0;
        sim_hb_attempts=sim_hb_completed=controller_hb_sent=0;
        controller_hb_active=true;controller_hb_due=sim_us+2000;
        controller_hb_last=controller_hb_max_gap=0;
        memset(&sim_bus,0,sizeof sim_bus);memset(&before,0,sizeof before);
        memset(&p,0,sizeof p);p.count=1;p.cycles=250;p.period_us=2000;
        p.release_jitter_us=250;p.feedback_timeout_us=4000;
        D2dMotor *m=&p.motor[0];m->id=1;
        m->heartbeat_timeout_us=350000;m->run_mask=0xFFFFU;m->run_status=0x0437U;
        m->neutral_cmd=m->reference_feedback=1000;
        m->lower_cmd=m->lower_feedback=900;m->upper_cmd=m->upper_feedback=1100;
        m->neutral_tolerance_raw=m->tracking_tolerance_raw=8;
        hb[0]=sim_us;fb_us[0]=0;previous_expected[0]=1000;peak_error[0]=0;
        sim_motor_hb_due[0]=sim_us+CONTROLLER_HB_PERIOD_US;
        failed=streaming=trace_overflow=cleanup=false;
        reason="none";cycle=complete=frames=other_frames=emcy=0;
        last_release=0;trace=NULL;trace_n=trace_cap=0;bin_width=10;
        memset(&release_stat,0,sizeof release_stat);memset(&period_stat,0,sizeof period_stat);
        memset(&cycle_stat,0,sizeof cycle_stat);memset(age_stat,0,sizeof age_stat);
        memset(feedback_stat,0,sizeof feedback_stat);
        /* Align heartbeat phase to the actual cycle start after setup. */
        sim_us=esp_timer_get_time();controller_hb_due=sim_us+2000;
        hb[0]=sim_us;sim_motor_hb_due[0]=sim_us+CONTROLLER_HB_PERIOD_US;
        bool ok=run_cycles();
        unsigned expected=test?124U:250U;
        bool pass=(test?(!ok&&failed&&!strcmp(reason,"missing_tpdo_before_sync")):(ok&&!failed))&&
            complete==expected&&sim_syncs==expected&&!sim_bad_sync&&
            sim_rpdo==expected+(test?1U:0U)&&
            controller_hb_sent==(test?3U:5U)&&
            sim_hb_completed==controller_hb_sent&&controller_hb_max_gap<=102000&&
            !sim_wall_timer_error;
        controller_hb_active=false;sim_active=false;sim_wall=false;streaming=false;
        printf("D08_J_CASE,%s,%s,completed=%u,rpdo=%u,sync=%u,hb=%u,invalid_sync=%u,reason=%s\n",
            test?"missing_feedback":"nominal",pass?"PASS":"FAIL",complete,sim_rpdo,sim_syncs,controller_hb_sent,sim_bad_sync,reason);
        stats("release_lateness",0,&release_stat);stats("cycle_to_sync",0,&cycle_stat);
        stats("feedback_latency",1,&feedback_stat[0]);
        if(pass)++passed;
    }
    (void)esp_timer_stop(sim_wall_timer);(void)esp_timer_delete(sim_wall_timer);
    printf("D08_J_END,%s,passed=%u,total=2,physical_can_tx=0\n",passed==2U?"PASS":"FAIL",passed);
    printf("Actual ESP32 clock and task/timer scheduling, synthetic frame latency and feedback only. No actuator qualification.\n");
}

/* D08-L/F/E: isolated two-ESP32 transport experiment only.
 * No actuator profiles, SDO, NMT, controlwords or real motor nodes.
 * Physical disconnection of all actuators is mandatory even with synthetic
 * IDs, because SYNC is broadcast. No production path sets hil_active. */
#define HIL_FIRST 101U
#define HIL_COUNT 6U
#define HIL_CYCLES 250U
#define HIL_FAULT_CYCLE 125U
#define HIL_HELLO 0x7E0U
#define HIL_REPLY 0x7E1U
static bool hil_confirm(void){
    printf("ISOLATED TWO-ESP32 CAN BUS ONLY. Physically disconnect ALL actuator CAN cables and power. Two transceivers, 120 ohm at each end, common reference. SYNC broadcast present. Type r only after verifying isolation.\n");
    return test_confirm_run();
}
static void hil_summary_bus(const char *role,bool *ok){
    D2dBusInfo info={0};bool got=d2d_info(&info);
    bool clean=got&&!info.tec&&!info.rec&&!info.errors&&!info.drops&&
        d2d_transport_ok();
    bool quiet=d2d_bus_quiet();
    printf("D08_L_BUS,%s,info=%u,tec=%u,rec=%u,errors=%u,drops=%u,high_water=%u,state=%d,quiet=%u\n",
        role,(unsigned)got,(unsigned)info.tec,(unsigned)info.rec,
        (unsigned)info.errors,(unsigned)info.drops,(unsigned)info.high_water,
        info.state,(unsigned)quiet);
    if(!clean||!quiet)*ok=false;
}
static bool hil_valid_hello(const CanFrame *f){
    return f->id==HIL_HELLO&&f->dlc==8U&&
        f->data[0]==0x44U&&f->data[1]==0x38U&&f->data[2]==0x4CU&&
        f->data[3]<=1U;
}
static bool hil_handshake(bool fault){
    CanFrame tx={.id=HIL_HELLO,.dlc=8,.data={0x44,0x38,0x4C,0,0,0,0,0}};
    uint32_t token=(uint32_t)now();
    tx.data[3]=fault?1U:0U;
    for(unsigned j=0;j<4;j++)tx.data[4+j]=(uint8_t)(token>>(8*j));
    D2dRx r;int64_t done=0,end=now()+1000000LL;
    if(d2d_pop(&r))return error("hil_bus_not_idle");
    if(!d2d_send(&tx,end,&done))return error("hil_hello_tx");
    do{
        while(d2d_pop(&r)){
            if(r.frame.id!=HIL_REPLY||r.frame.dlc!=8U||
               memcmp(r.frame.data,tx.data,8)!=0||r.us<done)
                return error("hil_handshake_mismatch");
            return true;
        }
    }while(d2d_wait(end));
    return error("hil_handshake_timeout");
}
void d2d_hil_controller(bool fault){
    printf("\nD08-%c: isolated real transport, six synthetic nodes, 500Hz.\n",fault?'F':'L');
    if(!hil_confirm()){printf("D08_L_CANCELLED\n");return;}
    sim_active=false;hil_active=false;controller_hb_active=false;
    memset(&p,0,sizeof p);p.count=HIL_COUNT;p.cycles=HIL_CYCLES;
    p.period_us=2000;p.hold_cycles=20;p.move_cycles=200;p.motion=true;
    p.release_jitter_us=250;p.feedback_timeout_us=4000;
    bin_width=10;
    for(unsigned i=0;i<p.count;i++){
        D2dMotor *m=&p.motor[i];m->id=(uint8_t)(HIL_FIRST+i);
        m->heartbeat_timeout_us=350000;m->run_mask=0xFFFFU;m->run_status=0x0437U;
        m->neutral_cmd=m->reference_feedback=1000;
        m->lower_cmd=m->lower_feedback=900;m->upper_cmd=m->upper_feedback=1100;
        m->neutral_tolerance_raw=m->tracking_tolerance_raw=8;
        m->command_counts_per_rad=m->feedback_counts_per_rad=1000;
        m->amplitude_rad=(i%2U)?-0.1:0.1;
        previous_expected[i]=1000;
    }
    if(!d2d_bus_init()){printf("D08_L_END,FAIL,reason=transport_init\n");return;}
    bool ok=d2d_info(&before)&&!before.tec&&!before.rec&&!before.errors&&!before.drops;
    if(!ok)error("hil_bus_baseline");
    if(ok)ok=hil_handshake(fault);
    if(ok){
        hil_active=true;
        ok=await_hb()&&bus_clean();
    }
    if(ok){
        controller_hb_active=true;
        controller_hb_due=now()+p.period_us;
        ok=run_cycles();
    }
    controller_hb_active=false;hil_active=false;streaming=false;
    /* Listen briefly so the peer can finish an already queued heartbeat.
     * Never issue any further commands after success or a fault. */
    int64_t tail=now()+15000LL;
    bool tail_bad=false;
    while(now()<tail&&d2d_transport_ok()){
        D2dRx r;
        while(d2d_pop(&r)){
            const CanFrame *f=&r.frame;
            bool known_hb=f->id>=0x700U+HIL_FIRST&&f->id<0x700U+HIL_FIRST+HIL_COUNT&&
                f->dlc==1U&&f->data[0]==5U;
            if(!known_hb)tail_bad=true;
        }
        (void)d2d_wait(tail);
    }
    bool pass=fault?(!ok&&failed&&complete==HIL_FAULT_CYCLE-1U&&
        !strcmp(reason,"missing_tpdo_before_sync")):(ok&&!failed&&complete==HIL_CYCLES);
    if(tail_bad||controller_hb_sent!=(fault?3U:5U)||controller_hb_max_gap>102000LL)pass=false;
    hil_summary_bus("controller",&pass);
    stats("release_lateness",0,&release_stat);
    stats("cycle_to_sync",0,&cycle_stat);
    for(unsigned i=0;i<p.count;i++)stats("feedback_latency",p.motor[i].id,&feedback_stat[i]);
    printf("D08_L_END,%s,case=%s,completed=%u,expected=%u,hb_sent=%u,hb_max_gap_us=%" PRId64 ",reason=%s\n",
        pass?"PASS":"FAIL",fault?"missing_feedback":"nominal",complete,
        fault?HIL_FAULT_CYCLE-1U:HIL_CYCLES,controller_hb_sent,controller_hb_max_gap,reason);
    printf("Controller result requires matching independent peer log. No motor qualification or automatic retry.\n");
}
static bool hil_peer_send(const CanFrame *f,int64_t deadline){
    int64_t done=0;
    return d2d_send(f,deadline,&done);
}
void d2d_hil_peer(void){
    printf("\nD08-E: six synthetic actuator peers; wait for isolated controller handshake.\n");
    if(!hil_confirm()){printf("D08_E_CANCELLED\n");return;}
    if(!d2d_bus_init()){printf("D08_E_END,FAIL,reason=transport_init\n");return;}
    bool ok=true,started=false,fault=false,hello=false;
    const char *why="none";
    unsigned syncs=0,rpdos=0,replies=0,invalid=0,mask=0,hb_rx=0,hb_tx=0,suppressed=0;
    int32_t applied[HIL_COUNT],pending[HIL_COUNT];
    unsigned peak[HIL_COUNT]={0};
    int64_t due[HIL_COUNT],last_controller_hb=0,max_hb_gap=0,last_demand=0;
    for(unsigned i=0;i<HIL_COUNT;i++)applied[i]=pending[i]=1000;
    int64_t end=esp_timer_get_time()+60000000LL;
    printf("D08_E_READY\n");fflush(stdout);
    while(esp_timer_get_time()<end&&!hello){
        D2dRx r;
        if(!d2d_pop(&r)){(void)d2d_wait(end);continue;}
        if(!hil_valid_hello(&r.frame)){ok=false;why="foreign_before_hello";break;}
        fault=r.frame.data[3]!=0U;
        CanFrame ack=r.frame;ack.id=HIL_REPLY;
        if(!hil_peer_send(&ack,esp_timer_get_time()+2000LL)){ok=false;why="hello_ack_tx";break;}
        hello=true;
    }
    if(!hello){ok=false;if(!strcmp(why,"none"))why="hello_timeout";}
    /* Emit initial state heartbeats, then stagger periodic heartbeat traffic
     * across the six synthetic nodes. No printing during active traffic. */
    if(ok){
        int64_t phase=esp_timer_get_time();
        for(unsigned i=0;i<HIL_COUNT;i++){
            CanFrame f={0};
            if(!canopen_heartbeat_build((uint8_t)(HIL_FIRST+i),CANOPEN_HEARTBEAT_OPERATIONAL,&f)||
               !hil_peer_send(&f,esp_timer_get_time()+2000LL)){ok=false;why="initial_hb_tx";break;}
            ++hb_tx;due[i]=phase+100000LL+(int64_t)i*16000LL;
        }
    }
    end=esp_timer_get_time()+8000000LL;
    while(ok&&esp_timer_get_time()<end){
        int64_t t=esp_timer_get_time();
        if(started&&t-last_demand>=8000LL)break;
        D2dRx rx;
        if(d2d_pop(&rx)){
            CanFrame *f=&rx.frame;
            if(f->id==0x77FU&&f->dlc==1U&&f->data[0]==5U){
                if(last_controller_hb){
                    int64_t gap=rx.us-last_controller_hb;
                    if(gap>max_hb_gap)max_hb_gap=gap;
                }
                last_controller_hb=rx.us;++hb_rx;
            }else if(f->id>=0x500U+HIL_FIRST&&f->id<0x500U+HIL_FIRST+HIL_COUNT){
                unsigned i=f->id-0x500U-HIL_FIRST;
                int32_t v=0;
                if(!avatar_m_parse_rpdo4((uint8_t)(HIL_FIRST+i),f,&v)||
                   v<900||v>1100||(mask&(1U<<i))||!hb_rx){
                    ok=false;why="bad_rpdo";break;
                }
                started=true;last_demand=rx.us;mask|=1U<<i;
                pending[i]=v;++rpdos;
                if(fault&&syncs+1U==HIL_FAULT_CYCLE&&i==2U){
                    ++suppressed;
                }else{
                    CanFrame reply={0};
                    if(!avatar_m_build_tpdo4((uint8_t)(HIL_FIRST+i),applied[i],0x0437U,&reply)||
                       !hil_peer_send(&reply,rx.us+1500LL)){ok=false;why="tpdo_tx_deadline";break;}
                    ++replies;
                }
            }else if(f->id==0x80U&&f->dlc==0U){
                if(mask!=((1U<<HIL_COUNT)-1U)||(fault&&syncs+1U==HIL_FAULT_CYCLE)){
                    ++invalid;ok=false;why="invalid_sync";break;
                }
                last_demand=rx.us;
                for(unsigned i=0;i<HIL_COUNT;i++){
                    applied[i]=pending[i];unsigned d=(unsigned)abs(applied[i]-1000);
                    if(d>peak[i])peak[i]=d;
                }
                mask=0;++syncs;
                if(syncs>HIL_CYCLES){ok=false;why="extra_sync";break;}
            }else{ok=false;why="foreign_frame";break;}
        }else{
            unsigned earliest=0;
            for(unsigned i=1;i<HIL_COUNT;i++)if(due[i]<due[earliest])earliest=i;
            t=esp_timer_get_time();
            if(t>=due[earliest]){
                CanFrame f={0};
                if(t-due[earliest]>2000LL||
                   !canopen_heartbeat_build((uint8_t)(HIL_FIRST+earliest),CANOPEN_HEARTBEAT_OPERATIONAL,&f)||
                   !hil_peer_send(&f,due[earliest]+2000LL)){ok=false;why="peer_hb_deadline";break;}
                ++hb_tx;due[earliest]+=100000LL;
            }else{
                int64_t wake=due[earliest];
                if(started&&last_demand+8000LL<wake)wake=last_demand+8000LL;
                if(wake>end)wake=end;
                (void)d2d_wait(wake);
            }
        }
        if(!d2d_transport_ok()){ok=false;why="peer_transport";break;}
    }
    unsigned expected=fault?HIL_FAULT_CYCLE-1U:HIL_CYCLES;
    bool pass=ok&&hello&&started&&syncs==expected&&!invalid&&hb_rx==(fault?3U:5U)&&max_hb_gap<=102000LL;
    if(fault){
        if(rpdos!=expected*HIL_COUNT+HIL_COUNT||replies!=rpdos-1U||
           suppressed!=1U||mask!=((1U<<HIL_COUNT)-1U))pass=false;
    }else{
        if(rpdos!=expected*HIL_COUNT||replies!=rpdos||mask||suppressed)pass=false;
        for(unsigned i=0;i<HIL_COUNT;i++)if(applied[i]!=1000||peak[i]!=100U)pass=false;
    }
    hil_summary_bus("peer",&pass);
    for(unsigned i=0;i<HIL_COUNT;i++)
        printf("D08_E_NODE,%u,applied=%" PRId32 ",staged=%" PRId32 ",peak=%u\n",
            HIL_FIRST+i,applied[i],pending[i],peak[i]);
    printf("D08_E_END,%s,case=%s,sync=%u,rpdo=%u,tpdo=%u,suppressed=%u,pending_mask=%02X,invalid_sync=%u,hb_rx=%u,hb_tx=%u,hb_max_gap_us=%" PRId64 ",reason=%s\n",
        pass?"PASS":"FAIL",fault?"missing_feedback":"nominal",syncs,rpdos,replies,suppressed,mask,invalid,hb_rx,hb_tx,max_hb_gap,why);
    printf("Synthetic peers only. Reset both ESP32s before a new case.\n");
}
