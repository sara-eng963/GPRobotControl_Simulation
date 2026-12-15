/* DMODE7: isolated J1/node1 functional interpolation candidate.
 * Vendor manual v1.6 pp22,25,28-29. RPDO4 can change CW before SYNC:
 * no RPDO before explicit arm and healthy enable; no fault recovery.
 * Independent physical inhibition, cutoff and verified travel/stop
 * reserve are required. Raw bounds are not a safety-rated function. */
#include "d2d_timed.h"
#include "canopen_sdo.h"
#include "canopen_heartbeat.h"
#include "canopen_nmt.h"
#include "avatar_m_pdo.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "test_console.h"
#include "drive_init.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <inttypes.h>
#include <limits.h>
#include <string.h>

#define NODE ((uint8_t)TEST_NODE)
#define TOLERANCE INT64_C(32)
#define TRAVEL_COUNTS INT64_C(24576)
#define AMPLITUDE INT32_C(16384)
#define TRACK_LIMIT INT64_C(2048)
#define SPEED_LIMIT_RAW 600
#define CYCLE_US INT64_C(2000)
#define LEG_CYCLES 1000U
#define HOLD_CYCLES 250U
#define BLOCK_CYCLES (4U*LEG_CYCLES+2U*HOLD_CYCLES)
#if defined(DM7DN_IMAGE)||defined(DM7D3_IMAGE)||defined(DMODE7I_IMAGE)
#define TRAJECTORY_ROUNDS 1U
#else
#define TRAJECTORY_ROUNDS 3U
#endif
#define TOTAL_CYCLES (TRAJECTORY_ROUNDS*BLOCK_CYCLES)
#define CURRENT_CANDIDATE 3503U
/* Single-variable diagnostic candidate: 6081 is documented for mode1,
 * not confirmed as a mode7 speed limiter. Keep trajectory/guards unchanged. */
#define PROFILE_RPM 100U
#if defined(DM7DN_IMAGE)
#define ISOLATED_ONLY 1U
#define RUN_CYCLES HOLD_CYCLES
#define IMAGE_NAME "DM7DN"
#elif defined(DM7D3_IMAGE)
#define ISOLATED_ONLY 1U
#define RUN_CYCLES 3U
#define IMAGE_NAME "DM7D3"
#elif defined(DMODE7I_IMAGE)
#define IMAGE_NAME "DMODE7I"
#define ISOLATED_ONLY 1U
#define RUN_CYCLES 8U
#else
#define IMAGE_NAME "DMODE7"
#define FULL_MODE7_IMAGE 1
#define ISOLATED_ONLY 0U
#define RUN_CYCLES TOTAL_CYCLES
#endif
#ifdef FULL_MODE7_IMAGE
/* The CAN worker is the sole owner of TWAI, all drive state and timing.
 * The console worker never sends CAN or writes any control register.
 * Explicit command phases prevent preparation input being reused for arm.
 * Stop is sticky for the entire image lifetime; no automatic rearm. */
enum {FULL_INPUT_CLOSED=0U,FULL_INPUT_PREP=1U,FULL_INPUT_ARM=2U,FULL_INPUT_DONE=3U};
typedef struct {unsigned phase;int selection;} FullCommand;
static QueueHandle_t full_commands;
static unsigned full_input_phase,full_stop_latched;
static bool full_disable_readback;
static bool full_restart_requested,full_restart_transition,full_restart_verified;
static unsigned full_phase_get(void){return __atomic_load_n(&full_input_phase,__ATOMIC_ACQUIRE);}
static void full_phase_set(unsigned phase){__atomic_store_n(&full_input_phase,phase,__ATOMIC_RELEASE);}
static bool full_stop_requested(void){return __atomic_load_n(&full_stop_latched,__ATOMIC_ACQUIRE)!=0U;}
static void full_latch_stop(void){__atomic_store_n(&full_stop_latched,1U,__ATOMIC_RELEASE);}
static void full_console_task(void *arg){
    (void)arg;
    unsigned phase_seen=FULL_INPUT_CLOSED,count=0;
    int first=0;
    bool sent=false;
    for(;;){
        unsigned phase=full_phase_get();
        if(phase==FULL_INPUT_DONE)break;
        if(phase!=phase_seen){phase_seen=phase;count=0;first=0;sent=false;}
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='0'){full_latch_stop();count=0;continue;}
        /* A phase change while obtaining input invalidates this byte.
         * Discard input outside the current explicit confirmation window. */
        if(phase!=full_phase_get()){count=0;continue;}
        if((phase!=FULL_INPUT_PREP&&phase!=FULL_INPUT_ARM)||sent)continue;
        if(c=='\r'||c=='\n'){
            if(!count)continue;
            FullCommand cmd={.phase=phase,.selection=count!=1U?-1:
                first=='r'?1:(phase==FULL_INPUT_PREP&&first=='c'?2:-1)};
            if(xQueueSend(full_commands,&cmd,0)!=pdTRUE)full_latch_stop();
            sent=true;count=0;
        }else{
            if(!count)first=c;
            if(count<2U)++count;
        }
    }
    vTaskSuspend(NULL);
}
static int full_take_command(unsigned phase){
    if(full_stop_requested())return -1;
    FullCommand cmd;
    for(unsigned i=0;i<4U;++i){
        if(xQueueReceive(full_commands,&cmd,0)!=pdTRUE)return 0;
        if(cmd.phase==phase)return cmd.selection;
    }
    return 0;
}
static bool full_confirm_preparation(void){
    printf("MODE7_PREP_CONFIRM; r = qualified cold/healthy baseline; c = qualified clean SDO-only shutdown watchdog restart. Both require continuous independent physical torque isolation during preparation, known complete command history and independently qualified pending-target clearance after any preceding fault. No recovery from mode7/retained SYNC/unknown history. 0 cancels.\n");
    fflush(stdout);
    full_phase_set(FULL_INPUT_PREP);
    for(;;){
        int cmd=full_take_command(FULL_INPUT_PREP);
        if(cmd){
            full_phase_set(FULL_INPUT_CLOSED);
            if(TEST_JOINT==3U&&cmd==2){
                printf("MODE7_PREP_BLOCKED,J3_WARM_RESTART_NOT_QUALIFIED\n");
                return false;
            }
            full_restart_requested=cmd==2;
            return (cmd==1||cmd==2)&&!full_stop_requested();
        }
        vTaskDelay(1);
    }
}
#endif
static const char *why="NONE";
static int64_t deadline, hb_last, hb_period=1500000LL, hb_due;
static bool hb_enabled, consumer_required, armed, cleanup;
static bool arm_window, sdo_ambiguous, final_disable_started, reference_valid;
static uint32_t tx, hb_tx, rpdo_count, sync_count, cycles;
static uint8_t state=5U, next_state=5U;
static bool boot_discovery=true;
static bool changing, pdo_pending, pdo_seen, active, demand_pending;
static int64_t rpdo_done, reply_us, hb_last_tx, max_gap, max_release, max_cycle, max_reply, peak_error;
static int32_t actual_pdo, min_pos, max_pos, last_cmd, staged_cmd;
static uint32_t hold_errors;
static unsigned trajectory_rounds_complete;
/* TX-complete callback software timestamps; not hardware bus timestamps. */
static int64_t sync_last_us, sync_min_us=INT64_MAX, sync_max_us, sync_sum_us, sync_max_dev_us;
static unsigned sync_intervals;
static int64_t sync_first_us[16];
#if !defined(DMODE7I_IMAGE)
/* Candidate fixed SYNC submission phase, not a manufacturer jitter limit.
 * Keep the existing 2ms completion deadline and all demand guards. */
#define D3_SYNC_PHASE_US INT64_C(1400)
#define D3_SYNC_LATE_US INT64_C(100)
#define D3_SYNC_EARLY_US INT64_C(250)
static int64_t d3_slot_max_late;
#ifdef FULL_MODE7_IMAGE
static int64_t full_slot_poll_max_us,full_slot_check_max_us,full_tx_start_late_max_us;
static int64_t full_current_slot_us;
static uint32_t full_tx_start_over100;
#endif
#endif
/* Initial-hold samples retained in RAM, printed after streaming stops. */
static struct {int32_t target,actual; int64_t us;} hold_trace[HOLD_CYCLES];
static unsigned hold_trace_n;
static int32_t reference;
static int64_t clock_us(void){return esp_timer_get_time();}
static bool fail(const char *s){
    if(!strcmp(why,"NONE")){
        why=s;
        printf("MODE7_ABORT,reason=%s,armed=%u; %s\n",why,(unsigned)armed,
               (armed||arm_window)?"USE INDEPENDENT CUTOFF NOW":"Maintain independent inhibition");
        fflush(stdout);
    }
    hb_enabled=false;
    return false;
}
static bool clean(void){
    D2dBusInfo b={0};
    return (clock_us()<deadline && d2d_transport_ok() && d2d_no_error_events() &&
            d2d_info(&b) && b.state==0 && !b.tec && !b.rec && !b.errors && !b.drops)
        || fail("BUS_OR_DEADLINE");
}
static bool fresh(void){
    return (hb_last && clock_us()-hb_last<=hb_period)||fail("HEARTBEAT_STALE");
}
static uint32_t le32(const uint8_t *v){
    return (uint32_t)v[0]|((uint32_t)v[1]<<8)|((uint32_t)v[2]<<16)|((uint32_t)v[3]<<24);
}
static int32_t signed_pos(uint32_t raw);
static int64_t dist(int32_t a,int32_t b);
static bool enabled(uint32_t sw);
static bool observe(const D2dRx *r){
    const CanFrame *f=&r->frame;
    if(f->id==(0x700U+NODE)){
        if(f->dlc!=1U)return fail("HEARTBEAT_LENGTH");
        if(!hb_last&&!tx&&boot_discovery&&!armed&&!changing){
            printf("MODE7_BOOT_NMT,observed=%02X\n",(unsigned)f->data[0]);
            if(f->data[0]==4U)state=next_state=4U; /* Upload-only diagnostic. */
        }
#ifdef FULL_MODE7_IMAGE
        /* First observation only, before any application transmission.
         * PRE-OP is not fault clearance. All cold-profile readbacks
         * and explicit operator prerequisites still apply. */
        if(!hb_last&&!tx&&!armed&&!changing&&f->data[0]==0x7FU){
            state=next_state=0x7FU;
            printf("MODE7_STARTUP_NMT,observed=7F,profile_verification_required=1\n");
        }
        if(full_restart_requested&&full_restart_transition&&boot_discovery&&!armed&&
           !changing&&state==4U&&(f->data[0]==5U||f->data[0]==0x7FU)){
            state=next_state=f->data[0];full_restart_transition=false;
            printf("MODE7_RESTART_NMT,observed=%02X\n",(unsigned)state);
        }
#endif
        if(f->data[0]!=state){
            if(!changing||f->data[0]!=next_state){
                printf("MODE7_HEARTBEAT_DETAIL,received=%02X,expected=%02X,next=%02X,transition=%u,armed=%u,tx=%" PRIu32 ",t_us=%" PRId64 "\n",
                    (unsigned)f->data[0],(unsigned)state,(unsigned)next_state,(unsigned)changing,(unsigned)armed,tx,r->us);
                return fail("HEARTBEAT_STATE");
            }
            state=next_state;changing=false;
        }
        hb_last=r->us;return true;
    }
    if(f->id==(0x480U+NODE)){
        if(f->dlc!=6U||!pdo_pending||pdo_seen||r->us<=rpdo_done)
            return fail("TPDO4_CORRELATION");
        uint16_t sw=(uint16_t)f->data[4]|((uint16_t)f->data[5]<<8);
        if(!active||!enabled(sw))return fail("TPDO4_STATUS");
        actual_pdo=signed_pos(le32(f->data));reply_us=r->us;pdo_seen=true;
        return dist(actual_pdo,reference)<=TRAVEL_COUNTS||fail("PDO_TRAVEL");
    }
    if((f->id==(0x180U+NODE)||f->id==(0x280U+NODE))&&f->dlc==6U){
        if(active){
            uint16_t sw=(uint16_t)f->data[4]|((uint16_t)f->data[5]<<8);
            if(!enabled(sw)||dist(signed_pos(le32(f->data)),reference)>TRAVEL_COUNTS)
                return fail("TPDO_STATUS_OR_TRAVEL");
        }
        return true;
    }
    if(f->id==(0x380U+NODE)&&f->dlc==8U){
        if(active){
            uint32_t raw=le32(f->data+4);
            int32_t v=signed_pos(raw);
            if(raw<=65535U&&raw>=32768U)v=(int32_t)raw-65536;
            if(v>SPEED_LIMIT_RAW||v< -SPEED_LIMIT_RAW||
               dist(signed_pos(le32(f->data)),reference)>TRAVEL_COUNTS)
                return fail("TPDO3_SPEED_OR_TRAVEL");
        }
        return true;
    }
    return fail("UNEXPECTED_OR_ORPHAN_RX");
}
static bool drain(void){
    D2dRx r;
    for(unsigned i=0;i<128U;i++){
        if(!d2d_pop(&r))return clean();
        if(!observe(&r))return false;
    }
    return fail("RX_BACKLOG");
}
static bool tx_frame(const CanFrame *f,int64_t *done){
    if((!cleanup&&strcmp(why,"NONE"))||!clean()||!fresh())return false;
    ++tx;
    return (d2d_send(f,clock_us()+50000LL,done)&&clean())||fail("TX");
}
static bool service(void){
    if(!hb_enabled||!consumer_required||clock_us()<hb_due)return true;
    CanFrame f={0};int64_t done=0;
    if(!canopen_heartbeat_build(127U,CANOPEN_HEARTBEAT_OPERATIONAL,&f)||
       !tx_frame(&f,&done))return fail("CONTROLLER_HEARTBEAT");
    if(hb_last_tx){int64_t gap=done-hb_last_tx;if(gap>max_gap)max_gap=gap;if(gap>150000LL)return fail("HEARTBEAT_TX_GAP");}
    hb_last_tx=done;++hb_tx;hb_due=done+100000LL;return true;
}
static bool exchange(CanFrame *f,uint16_t idx,uint8_t sub,uint8_t width,bool write,uint32_t *out){
    if(!drain()||!fresh()||!service())return false;
    sdo_ambiguous=true;
    int64_t done=0;if(!tx_frame(f,&done))return false;
    const int64_t end=clock_us()+50000LL;
    while(clock_us()<end){
        D2dRx r;CanopenSdoResponse v={0};
        if(!d2d_pop(&r)){(void)d2d_wait(end);continue;}
        if(r.frame.id!=(0x580U+NODE)){if(!observe(&r))return false;continue;}
        if(r.us<=done||!canopen_sdo_parse_response(NODE,&r.frame,&v)||
           v.index!=idx||v.subindex!=sub)return fail("SDO_CORRELATION");
        if(write ? v.type!=CANOPEN_SDO_RESPONSE_WRITE_OK :
           (v.type!=CANOPEN_SDO_RESPONSE_READ||v.data_size!=width))
            return fail("SDO_REPLY");
        sdo_ambiguous=false;
        if(!write)*out=v.value;
        return drain()&&fresh()&&service();
    }
    printf("MODE7_TIMEOUT,index=%04X,sub=%u\n",(unsigned)idx,(unsigned)sub);
    return fail("SDO_TIMEOUT");
}
static bool rd(uint16_t idx,uint8_t sub,uint8_t width,uint32_t *out){
    CanFrame f={0};
    return canopen_sdo_build_read(NODE,idx,sub,&f)&&exchange(&f,idx,sub,width,false,out);
}
static bool eq(uint16_t idx,uint8_t sub,uint8_t width,uint32_t expected){
    uint32_t v=0;
    if(!rd(idx,sub,width,&v))return false;
    if(v!=expected){
        printf("MODE7_MISMATCH,index=%04X,expected=%08" PRIX32 ",actual=%08" PRIX32 "\n",(unsigned)idx,expected,v);
        return fail("READBACK");
    }
    return true;
}
static bool wr_sub(uint16_t idx,uint8_t sub,uint8_t width,uint32_t v){
    if(boot_discovery)return fail("BOOT_WRITE_GUARD");
    CanFrame f={0};
    bool cfg=!cleanup&&!armed&&!changing&&state==0x7FU&&
       ((idx==0x6060U&&sub==0U&&width==1U&&v==7U)||
        (idx==0x6081U&&sub==0U&&width==4U&&v==PROFILE_RPM)||
        (idx==0x1403U&&sub==2U&&width==1U&&v==1U)||
        (idx==0x1017U&&sub==0U&&width==2U&&v==100U)||
        (idx==0x1016U&&sub==1U&&width==4U&&v==0x007F07D0U)||
        (idx==0x261DU&&sub==0U&&width==2U&&v==CURRENT_CANDIDATE)||
        (idx==0x607AU&&sub==0U&&width==4U&&reference_valid&&v==(uint32_t)reference));
    bool cw=idx==0x6040U&&sub==0U&&width==2U&&!changing&&
       ((v==0U&&(state==5U||state==0x7FU))||
        (!cleanup&&armed&&state==5U&&(v==6U||v==7U||v==15U)));
    if(!cfg&&!cw)return fail("WRITE_GUARD");
    if(cw&&armed&&v==0U){
        if(final_disable_started)return fail("DISABLE_ALREADY_ATTEMPTED");
        final_disable_started=true;
    }
    bool built=width==1U?canopen_sdo_build_write_u8(NODE,idx,sub,(uint8_t)v,&f):
        width==2U?canopen_sdo_build_write_u16(NODE,idx,sub,(uint16_t)v,&f):
        width==4U?canopen_sdo_build_write_u32(NODE,idx,sub,v,&f):false;
    return built&&exchange(&f,idx,sub,width,true,NULL);
}
static bool wr(uint16_t idx,uint8_t width,uint32_t v){return wr_sub(idx,0,width,v);}
static int32_t signed_pos(uint32_t raw){int32_t p;memcpy(&p,&raw,sizeof p);return p;}
static int64_t dist(int32_t a,int32_t b){int64_t d=(int64_t)a-b;return d<0?-d:d;}
typedef struct{int32_t pos;uint32_t sw,vel,alarm;} Sample;
static bool sample(Sample *s){
    uint32_t raw;
    if(!rd(0x6064,0,4,&raw)||!rd(0x6041,0,2,&s->sw)||
       !rd(0x606C,0,2,&s->vel)||!rd(0x260E,0,2,&s->alarm))return false;
    s->pos=signed_pos(raw);
    if(s->alarm)return fail("DRIVE_ALARM");
    return true;
}
static bool idle(uint32_t v){return v==0U||v==1U||v==0xFFFFU;}
static bool disabled(uint32_t sw){return sw==0x0414U||sw==0x0434U;}
static bool enabled(uint32_t sw){return sw==0x0037U||sw==0x0437U;}
static bool serial_stop(void){
#ifdef FULL_MODE7_IMAGE
    return cleanup||!full_stop_requested()||fail("OPERATOR_STOP");
#else
    if(!armed||cleanup)return true;
    int c=getchar();
    if(c==EOF){clearerr(stdin);return true;}
    return c!='0'||fail("OPERATOR_STOP");
#endif
}
static bool pause_until(int64_t t){
    while(clock_us()<t){
        if(!serial_stop()||!drain()||!fresh()||!service())return false;
        int64_t wake=t;
        if(hb_enabled&&consumer_required&&hb_due<wake)wake=hb_due;
        if(clock_us()<wake)(void)d2d_wait(wake);
    }
    return true;
}

static int32_t speed_signed(uint32_t raw){
    return raw&0x8000U?(int32_t)(raw&0xFFFFU)-65536:(int32_t)(raw&0xFFFFU);
}
static bool electrical(void){
    uint32_t current=0,voltage=0;
    if(!rd(0x6078,0,2,&current)||!rd(0x6079,0,2,&voltage))return false;
    if(current<=3503U&&voltage*10U>=324U*327U&&voltage*10U<=396U*327U)return true;
    printf("MODE7_ELECTRICAL_DETAIL,state=%02X,armed=%u,current_raw=%" PRIu32 ",voltage_raw=%" PRIu32 ",current_limit_raw=3503,voltage_min_deciv=324,voltage_max_deciv=396\n",
        (unsigned)state,(unsigned)armed,current,voltage);
    return fail("ELECTRICAL_GUARD");
}
static bool stationary(int32_t anchor,bool active){
    static unsigned check_id;
    unsigned id=++check_id;
    int64_t until=clock_us()+1200000LL;
    unsigned consecutive=0, attempts=0;
#ifdef FULL_MODE7_IMAGE
    unsigned small_outliers=0;
#elif defined(DM7D3_IMAGE) || defined(DM7DN_IMAGE)
    bool isolated_outlier_used=false;
#endif
    while(clock_us()<until){
        ++attempts;
        Sample s={0};
        if(!serial_stop()||!sample(&s)||!electrical())return false;
        bool state_ok=active?enabled(s.sw):disabled(s.sw);
        bool position_ok=dist(s.pos,anchor)<=TOLERANCE;
        bool velocity_ok=idle(s.vel);
        if(!state_ok||!position_ok||!velocity_ok){
            printf("MODE7_STATIONARY_DETAIL,check=%u,sample=%u,nmt=%02X,armed=%u,expected_active=%u,sw=%04" PRIX32 ",anchor=%" PRId32 ",actual=%" PRId32 ",deviation=%" PRId64 ",velocity_raw=%04" PRIX32 ",velocity_signed=%" PRId32 ",alarm=%04" PRIX32 ",state_ok=%u,position_ok=%u,velocity_ok=%u,tx=%" PRIu32 "\n",
                id,attempts,(unsigned)state,(unsigned)armed,(unsigned)active,s.sw,anchor,s.pos,dist(s.pos,anchor),s.vel,speed_signed(s.vel),s.alarm,(unsigned)state_ok,(unsigned)position_ok,(unsigned)velocity_ok,tx);
#ifdef FULL_MODE7_IMAGE
            /* Bounded settling observation: do not accept an outlier as
             * idle. Before any staged demand, or after confirmed logical
             * disable, allow small transient readings to reset the streak.
             * No further enable edge, RPDO or SYNC until three consecutive
             * original idle samples; no change to motion/fault guards. */
            int32_t speed=speed_signed(s.vel);
            bool no_demand=!sync_count&&!rpdo_count;
            bool post_disable=!active&&full_disable_readback;
            if(state_ok&&position_ok&&!velocity_ok&&!demand_pending&&!pdo_pending&&
               (no_demand||post_disable)&&small_outliers<3U&&attempts<9U&&speed>=-5&&speed<=5){
                ++small_outliers;consecutive=0;
                printf("MODE7_STATIONARY_RESAMPLE,check=%u,attempt=%u,velocity_signed=%" PRId32 ",outliers=%u,required_consecutive=3\n",
                    id,attempts,speed,small_outliers);
                if(!pause_until(clock_us()+20000LL))return false;
                continue;
            }
#elif defined(DM7D3_IMAGE) || defined(DM7DN_IMAGE)
            /* Isolated, pre-SYNC characterization only. One small velocity
             * outlier may reset the settling streak; never accepted as idle.
             * No new demand, enable edge, SYNC, or recovery in this branch. */
            if(state_ok&&position_ok&&!velocity_ok&&!isolated_outlier_used&&
               !sync_count&&!rpdo_count&&!demand_pending&&!pdo_pending&&
               attempts<=3U&&speed_signed(s.vel)>=-3&&speed_signed(s.vel)<=3){
                isolated_outlier_used=true;consecutive=0;
                printf("MODE7_STATIONARY_RESAMPLE,check=%u,attempt=%u,velocity_signed=%" PRId32 ",required_consecutive=3\n",id,attempts,speed_signed(s.vel));
                if(!pause_until(clock_us()+20000LL))return false;
                continue;
            }
#endif
            return fail(!state_ok?"STATIONARY_STATUS":!position_ok?"STATIONARY_POSITION":"STATIONARY_VELOCITY");
        }
        if(++consecutive==3U)return true;
#ifdef FULL_MODE7_IMAGE
        if(attempts>=9U)return fail("STATIONARY_SAMPLE_BUDGET");
#elif defined(DM7D3_IMAGE) || defined(DM7DN_IMAGE)
        if(attempts>=6U)return fail("STATIONARY_SAMPLE_BUDGET");
#endif
        if(!pause_until(clock_us()+20000LL))return false;
    }
    printf("MODE7_STATIONARY_TIMEOUT_DETAIL,check=%u,consecutive=%u,nmt=%02X,armed=%u\n",id,consecutive,(unsigned)state,(unsigned)armed);
    return fail("STATIONARY_TIMEOUT");
}

static bool nmt(CanopenNmtCommand cmd,uint8_t target){
    CanFrame f={0};int64_t done=0;
    if(armed||changing||!((state==5U&&target==0x7FU&&cmd==CANOPEN_NMT_PRE_OPERATIONAL)||
       (state==0x7FU&&target==5U&&cmd==CANOPEN_NMT_START))||
       !drain()||!fresh()||!canopen_nmt_build(cmd,NODE,&f))return fail("NMT_GUARD");
    next_state=target;changing=true;
    if(!tx_frame(&f,&done))return false;
    const int64_t end=clock_us()+2500000LL;
    while(changing&&clock_us()<end){
        if(!drain()||!fresh()||!service())return false;
        int64_t wake=clock_us()+10000LL;if(wake>end)wake=end;
        if(changing)(void)d2d_wait(wake);
    }
    return (!changing&&state==target&&drain()&&fresh())||fail("NMT_TRANSITION");
}
static bool mapping(uint32_t type){
    static const struct{uint16_t idx;uint8_t sub,width;uint32_t val;} m[]={
        {0x1005,0,4,0x80U},{0x1403,1,4,(0x500U+NODE)},{0x1603,0,1,1U},
        {0x1603,1,4,0x607A0020U},{0x1803,1,4,(0x480U+NODE)},{0x1803,2,1,255U},
        {0x1803,3,2,0U},{0x1803,5,2,0U},
        {0x1A03,0,1,2U},{0x1A03,1,4,0x60640020U},{0x1A03,2,4,0x60410010U},
        {0x1800,1,4,(0x180U+NODE)},{0x1A00,1,4,0x60640020U},{0x1A00,2,4,0x60410010U},
        {0x1802,1,4,(0x380U+NODE)},{0x1A02,1,4,0x60640020U},{0x1A02,2,4,0x606C0020U}
    };
    for(unsigned i=0;i<sizeof m/sizeof m[0];++i)
        if(!eq(m[i].idx,m[i].sub,m[i].width,m[i].val))return false;
    return eq(0x1403,2,1,type);
}
#ifdef FULL_MODE7_IMAGE
/* Explicitly authorized, independently torque-isolated clean SDO
 * shutdown restart. Identical eligibility/retention policy to the
 * qualified Mode3 path. No reset, SDO download, RPDO or SYNC in this
 * phase. An old readable cache does not prove pending-buffer clearance. */
static bool full_restart_sdo(const DriveInitSnapshot *initial,const DriveInitProfile *profile){
    if(!full_restart_requested||!boot_discovery||armed||changing||
       demand_pending||pdo_pending||rpdo_count||sync_count||
       !drive_init_sdo_watchdog_signature(state,initial,profile,NODE))
        return fail("RESTART_SIGNATURE");
    const int32_t anchor=signed_pos(initial->position);
    DriveInitSnapshot s={0};DriveInitProfile p={0};
    if((int64_t)anchor<INT32_MIN+TRAVEL_COUNTS||(int64_t)anchor>INT32_MAX-TRAVEL_COUNTS||
       !mapping(255U))return fail("RESTART_MAPPING_OR_TRAVEL");
    for(unsigned i=0;i<2U;++i){
        if(!pause_until(clock_us()+20000LL)||!drive_init_read_entry(rd,&s,&p)||
           !drive_init_sdo_watchdog_signature(state,&s,&p,NODE)||
           !drive_init_same_sdo_restart_profile(initial,&s,profile,&p)||
           dist(signed_pos(s.position),anchor)>TOLERANCE)
            return fail("RESTART_UNSTABLE_ENTRY");
    }
    printf("MODE7_RESTART_ENTRY,verified_disabled_registers=1,history=OPERATOR_QUALIFIED,cache=%08" PRIX32 "\n",initial->cache);
    if(!serial_stop()||!drain()||!fresh())return false;
    consumer_required=true;hb_period=1500000LL;
    full_restart_transition=true;hb_enabled=true;hb_due=clock_us();
    if(!service())return false;
    const int64_t end=clock_us()+2500000LL;
    while(full_restart_transition&&clock_us()<end){
        if(!serial_stop()||!drain()||!fresh()||!service())return false;
        int64_t wake=clock_us()+10000LL;if(wake>end)wake=end;
        if(full_restart_transition)(void)d2d_wait(wake);
    }
    if(full_restart_transition||!(state==5U||state==0x7FU))
        return fail("RESTART_HEARTBEAT_TRANSITION");
    for(unsigned i=0;i<3U;++i){
        if(!drive_init_read_entry(rd,&s,&p)||
           drive_init_classify(state,&s,&p,NODE)!=DRIVE_INIT_DISABLED||
           !drive_init_same_sdo_restart_profile(initial,&s,profile,&p)||
           dist(signed_pos(s.position),anchor)>TOLERANCE||
           !pause_until(clock_us()+20000LL))
            return fail("RESTART_RECOVERED_READBACK");
    }
    if(!mapping(255U)||!serial_stop())return false;
    full_restart_verified=true;
    printf("MODE7_RESTART_COMMUNICATION,PASS,nmt=%02X,cache_retained=%08" PRIX32 ",pending_clearance=NOT_INFERRED\n",(unsigned)state,s.cache);
    return true;
}
#endif
static bool entry(void){
    Sample s={0};
    int64_t end=clock_us()+3500000LL;
    while(!hb_last&&clock_us()<end){
        D2dRx r;if(d2d_pop(&r)){if(!observe(&r))return false;}else (void)d2d_wait(end);
    }
    DriveInitSnapshot init={0};
    DriveInitProfile profile={0};
    if(!fresh()||!drive_init_read_entry(rd,&init,&profile))return fail("BOOT_DISCOVERY");
    hb_period=profile.producer==100U?300000LL:1500000LL;
    s.pos=signed_pos(init.position);s.sw=init.sw;s.vel=init.velocity;s.alarm=init.alarm;
    const uint32_t cw=init.cw,cache=init.cache,mode=init.mode,sync=init.sync;
    const uint32_t producer=profile.producer,consumer=profile.consumer;
    printf("MODE7_BOOT_SNAPSHOT,nmt=%02X,mode=%" PRIu32 ",cw=%04" PRIX32 ",sw=%04" PRIX32 ",alarm=%04" PRIX32 ",pwm=%04" PRIX32 ",sync=%" PRIu32 ",cache=%08" PRIX32 ",velocity_target=%" PRIu32 ",actual=%" PRId32 ",velocity_raw=%04" PRIX32 ",producer=%" PRIu32 ",consumer=%08" PRIX32 ",limit=%" PRIu32 ",current=%" PRIu32 ",voltage=%" PRIu32 "\n",
        (unsigned)state,mode,cw,s.sw,s.alarm,init.pwm,sync,cache,init.velocity_target,s.pos,s.vel,producer,consumer,profile.current_limit,init.current,profile.voltage);
    const uint32_t cur=profile.current_limit;
#ifdef FULL_MODE7_IMAGE
    if(full_restart_requested){
        if(!full_restart_sdo(&init,&profile))return false;
        if(!drive_init_read_entry(rd,&init,&profile)||
           drive_init_classify(state,&init,&profile,NODE)!=DRIVE_INIT_DISABLED||
           init.sync!=0U||init.velocity_target!=0U||
           (init.mode!=1U&&init.mode!=3U)||profile.current_limit!=CURRENT_CANDIDATE||
           dist(signed_pos(init.position),s.pos)>TOLERANCE)
            return fail("RESTART_DISABLED_RECHECK");
        s.pos=signed_pos(init.position);s.sw=init.sw;s.vel=init.velocity;s.alarm=init.alarm;
    }
#endif
    if(state==4U)return fail("BOOT_WATCHDOG_LOCKOUT");
    if(state!=5U&&state!=0x7FU)return fail("BOOT_NMT_UNKNOWN");
#ifndef FULL_MODE7_IMAGE
    if(state!=5U)return fail("BOOT_PREOP_NOT_QUALIFIED");
#endif
    boot_discovery=false;
    if(!mapping(255U))return fail("COLD_ENTRY");
#ifdef FULL_MODE7_IMAGE
    /* Preserve bounded stationary qualification before any write. */
    const DriveInitClass entry_class=drive_init_classify_registers(state,&init,&profile,NODE);
#else
    const DriveInitClass entry_class=drive_init_classify(state,&init,&profile,NODE);
#endif
    printf("MODE7_INIT_CLASS,%s\n",drive_init_class_name(entry_class));
    const bool cold_profile=mode==1U&&sync==0U&&cache==0U&&
        producer==1000U&&consumer==0x007F03E8U&&cur==7003U;
#ifdef FULL_MODE7_IMAGE
    const bool qualified_restart=full_restart_requested&&full_restart_verified&&
        entry_class==DRIVE_INIT_DISABLED&&(init.mode==1U||init.mode==3U)&&
        init.sync==0U&&init.velocity_target==0U&&profile.current_limit==CURRENT_CANDIDATE&&
        profile.producer==1000U&&profile.consumer==0x007F03E8U;
#else
    const bool qualified_restart=false;
#endif
    if(entry_class==DRIVE_INIT_BLOCKED||(!cold_profile&&!qualified_restart)||
       (int64_t)s.pos<INT32_MIN+TRAVEL_COUNTS||
       (int64_t)s.pos>INT32_MAX-TRAVEL_COUNTS)return fail("COLD_STATE");
    consumer_required=true;
    printf("MODE7_ENTRY,cw=%04" PRIX32 ",sw=%04" PRIX32 ",pwm=%04" PRIX32 ",actual=%" PRId32 "\n",
        init.cw,s.sw,init.pwm,s.pos);
#ifdef FULL_MODE7_IMAGE
    /* No single velocity sample decides cold-entry readiness. Use
     * the same bounded stationary observation before any write. */
    if(!stationary(s.pos,false))return false;
    if(state==0x7FU)
        printf("MODE7_PREOP_ALREADY_DISABLED; no redundant NMT transition\n");
    else if(!nmt(CANOPEN_NMT_PRE_OPERATIONAL,0x7FU))return false;
    if(!wr(0x6040,2,0U)||!eq(0x6040,0,2,0U)||!eq(0x2613,0,2,0U)||
       !sample(&s)||!disabled(s.sw))return fail("PREOP_DISABLE");
#else
    if(!nmt(CANOPEN_NMT_PRE_OPERATIONAL,0x7FU)||
       !wr(0x6040,2,0U)||!eq(0x6040,0,2,0U)||!eq(0x2613,0,2,0U)||
       !sample(&s)||!disabled(s.sw)||!idle(s.vel))return fail("PREOP_DISABLE");
#endif
    reference=s.pos;reference_valid=true;min_pos=max_pos=reference;last_cmd=reference;
    if((int64_t)reference<INT32_MIN+TRAVEL_COUNTS||
       (int64_t)reference>INT32_MAX-TRAVEL_COUNTS||!stationary(reference,false)||
       !wr(0x261D,2,CURRENT_CANDIDATE)||!eq(0x261D,0,2,CURRENT_CANDIDATE)||
       !eq(0x6040,0,2,0U)||!wr(0x6081,4,PROFILE_RPM)||!eq(0x6081,0,4,PROFILE_RPM)||
       !eq(0x6040,0,2,0U)||!wr(0x6060,1,7U)||!eq(0x6060,0,1,7U)||
       !eq(0x6040,0,2,0U)||!wr_sub(0x1403,2,1,1U)||!mapping(1U)||
       !wr_sub(0x1016,1,4,0x007F07D0U)||!eq(0x1016,1,4,0x007F07D0U)||
       !wr(0x1017,2,100U)||!eq(0x1017,0,2,100U)||
       !pause_until(clock_us()+1200000LL))return fail("PREOP_CONFIG");
    hb_period=300000LL;
    if(!fresh()||!eq(0x6040,0,2,0U)||!eq(0x2613,0,2,0U)||
       !eq(0x261C,0,2,0U)||!stationary(reference,false)||
       !wr(0x607A,4,(uint32_t)reference)||!eq(0x607A,0,4,(uint32_t)reference)||
       !eq(0x6040,0,2,0U)||!eq(0x2613,0,2,0U)||!stationary(reference,false))
        return fail("NEUTRAL_PREPARE");
    /* Healthy PRE-OP commissioning; watchdog restart, when explicitly
     * requested, has already completed under isolation above. */
    hb_enabled=true;hb_due=clock_us();
    if(!service()||!nmt(CANOPEN_NMT_START,5U)||
       !eq(0x6040,0,2,0U)||!eq(0x2613,0,2,0U)||
       !eq(0x607A,0,4,(uint32_t)reference)||!stationary(reference,false))
        return fail("OP_PREPARE");
#ifdef FULL_MODE7_IMAGE
    if(full_restart_requested){
        DriveInitSnapshot final={0};DriveInitProfile p={0};
        if(!full_restart_verified||!drive_init_read_entry(rd,&final,&p)||
           drive_init_classify(state,&final,&p,NODE)!=DRIVE_INIT_DISABLED||
           state!=5U||final.mode!=7U||final.sync!=0U||
           final.cache!=(uint32_t)reference||dist(signed_pos(final.position),reference)>TOLERANCE||
           p.current_limit!=CURRENT_CANDIDATE||p.producer!=100U||p.consumer!=0x007F07D0U||
           !mapping(1U)||!eq(0x6081,0,4,PROFILE_RPM)||!serial_stop())
            return fail("RESTART_MODE7_READBACK");
        printf("MODE7_RESTART_READY,mode=7,cw=0000,pwm=0000,alarm=0000,sync=0,neutral=%" PRId32 ",enable=0\n",reference);
    }
#endif
    return true;
}
static bool arm_confirm(void){
    arm_window=true;
    printf("MODE7_PREPARED,reference=%" PRId32 ",amplitude=%" PRId32 ",period_us=2000,cycles=%u\n",
        reference,ISOLATED_ONLY?0:AMPLITUDE,RUN_CYCLES);
    if(ISOLATED_ONLY)printf("REGISTER DIAGNOSTIC ONLY: maintain continuous independently verified physical torque isolation, including during logical enable and all SYNC. Never release inhibition. Verified cold entry, sole controller, independent cutoff. Separate r within 30 s authorizes isolated observation only; 0 cancels.\n");
    else printf("Only arm with verified qualified entry and independently qualified pending-target clearance after any preceding fault, independent physical travel/stopping reserve, secured unloaded fixture, full shaft/cable clearance, rated repeated-duty/thermal conditions and independent cutoff. Separate r within 30 s; 0 cancels.\n");
    fflush(stdout);
#ifdef FULL_MODE7_IMAGE
    full_phase_set(FULL_INPUT_ARM);
    int64_t end=clock_us()+30000000LL;
    while(clock_us()<end){
        int cmd=full_take_command(FULL_INPUT_ARM);
        if(cmd){
            full_phase_set(FULL_INPUT_CLOSED);
            if(cmd<0||full_stop_requested())return fail("ARM_CANCELLED");
            armed=true;return true;
        }
        if(!drain()||!fresh()||!service()){full_phase_set(FULL_INPUT_CLOSED);return false;}
        vTaskDelay(1);
    }
    full_phase_set(FULL_INPUT_CLOSED);
    return fail("ARM_TIMEOUT");
#else
    int64_t end=clock_us()+30000000LL;unsigned count=0;int first=0;
    while(clock_us()<end){
        if(!drain()||!fresh()||!service())return false;
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='0')return fail("ARM_CANCELLED");
        if(c=='\r'||c=='\n'){
            if(!count)continue;
            if(count!=1U||first!='r')return fail("ARM_CANCELLED");
            armed=true;return true;
        }
        if(!count)first=c;
        if(count<2U)++count;
    }
    return fail("ARM_TIMEOUT");
#endif
}
static bool prepare_active(void){
    Sample s={0};
    uint32_t accel=0;
    if(!eq(0x6081,0,4,PROFILE_RPM)||!rd(0x6083,0,4,&accel))return false;
    printf("MODE7_PROFILE,6081=%u,6083=%" PRIu32 "\n",PROFILE_RPM,accel);
    if(!eq(0x6040,0,2,0U)||!eq(0x6060,0,1,7U)||!eq(0x261C,0,2,0U)||
       !eq(0x2613,0,2,0U)||!eq(0x607A,0,4,(uint32_t)reference)||
       !eq(0x60FF,0,4,0U)||!mapping(1U)||!stationary(reference,false)||
       !wr(0x6040,2,6U)||!eq(0x6040,0,2,6U)||!sample(&s)||s.sw!=0x0434U||
       !stationary(reference,false)||
       !wr(0x6040,2,7U)||!eq(0x6040,0,2,7U)||!stationary(reference,true)||
       !wr(0x6040,2,15U)||!eq(0x6040,0,2,15U)||!stationary(reference,true))
        return fail("ENABLE_SEQUENCE");
    active=true;return true;
}
static bool send_deadline(const CanFrame *f,int64_t end,int64_t *done){
    if(strcmp(why,"NONE")||!armed||!active||state!=5U||changing||
       clock_us()>=end||!fresh()||!clean())return fail("CYCLE_TX_GUARD");
    ++tx;
    return (d2d_send(f,end,done)&&clock_us()<end&&clean())||fail("CYCLE_TX");
}
static bool stage(int32_t target,int64_t end){
    CanFrame f={0};
    if(!serial_stop()||!drain()||!fresh()||pdo_pending||
       dist(target,reference)>AMPLITUDE||!avatar_m_build_rpdo4(NODE,target,&f))
        return fail("RPDO_GUARD");
    staged_cmd=target;demand_pending=true;pdo_pending=true;pdo_seen=false;
    if(!send_deadline(&f,end,&rpdo_done))return false;
    ++rpdo_count;
    while(clock_us()<end&&!pdo_seen){
        if(!drain())return false;
        if(!pdo_seen)(void)d2d_wait(end);
    }
    if(!pdo_seen||clock_us()>=end||!drain())return fail("TPDO4_MISSING");
    pdo_pending=false;
    int64_t dt=reply_us-rpdo_done;if(dt>max_reply)max_reply=dt;
    return true;
}
static bool sync_once(int32_t target,int64_t end){
    CanFrame f={0};int64_t done=0;
    if(!demand_pending||pdo_pending||!pdo_seen||!serial_stop()||!drain()||
       !fresh()||clock_us()>=end||clock_us()-reply_us>CYCLE_US)
        return fail("SYNC_GUARD");
    avatar_m_build_sync(&f);
#ifdef FULL_MODE7_IMAGE
    int64_t guard_done=clock_us();
    int64_t check_late=guard_done-full_current_slot_us;
    if(check_late>full_slot_check_max_us)full_slot_check_max_us=check_late;
#endif
    if(!send_deadline(&f,end,&done))return false;
#ifdef FULL_MODE7_IMAGE
    /* Owner-task TX diagnostic, not physical wire start. Keep the
     * separate callback interval and existing cycle deadline checks. */
    D2dTxDiagnostic sd=d2d_last_tx();
    int64_t start_late=sd.start_us-full_current_slot_us;
    if(start_late>full_tx_start_late_max_us)full_tx_start_late_max_us=start_late;
    if(start_late>D3_SYNC_LATE_US)++full_tx_start_over100;
#endif
    if(sync_count<16U)sync_first_us[sync_count]=done;
    if(sync_count){
        int64_t dt=done-sync_last_us, dev=dt-CYCLE_US;
        if(dev<0)dev=-dev;
        if(dt<sync_min_us)sync_min_us=dt;
        if(dt>sync_max_us)sync_max_us=dt;
        if(dev>sync_max_dev_us)sync_max_dev_us=dev;
        sync_sum_us+=dt;++sync_intervals;
    }
    sync_last_us=done;
    ++sync_count;demand_pending=false;pdo_seen=false;last_cmd=target;return true;
}
static bool neutral_stream_entry(void){
    /* Withheld-marker behavior already observed in earlier tests.
     * No changed RPDO, SYNC or new demand in this preparation check. */
    if(demand_pending||pdo_pending||rpdo_count||sync_count||
       !eq(0x607A,0,4,(uint32_t)reference)||
       !eq(0x261C,0,2,0U)||!eq(0x6040,0,2,15U)||
       !stationary(reference,true))
        return fail("NEUTRAL_STREAM_ENTRY");
    printf("MODE7_NEUTRAL_ENTRY,reference=%" PRId32 ",marker_staged=0\n",reference);
    return true;
}
/* Repeat the original four 2s smoothstep legs and both 0.5s holds.
 * Each block uses the same reference and raw excursion bound. */
static int32_t trajectory(unsigned k){
    k%=BLOCK_CYCLES;
    if(k<HOLD_CYCLES||k>=HOLD_CYCLES+4U*LEG_CYCLES)return reference;
    unsigned q=k-HOLD_CYCLES,leg=q/LEG_CYCLES,n=q%LEG_CYCLES;
    int64_t N=LEG_CYCLES,x=n;
    int64_t step=(int64_t)AMPLITUDE*x*x*(3*N-2*x)/(N*N*N);
    int64_t d=leg==0?step:leg==1?AMPLITUDE-step:leg==2?-step:-AMPLITUDE+step;
    return reference+(int32_t)d;
}
/* Sequential SDO observations, not simultaneous. Keep them in RAM
 * until the bus is quiet; do not print between the first and last SYNC
 * or while waiting to disable. Partial snapshots survive rejection. */
static const struct {uint16_t index;uint8_t width;const char *name;} snapshot_items[]={
    {0x2613,2,"pwm"},{0x6064,4,"position"},{0x607A,4,"cache"},
    {0x261C,2,"sync"},{0x6040,2,"cw"},{0x6041,2,"sw"},
    {0x606C,2,"velocity"},{0x6078,2,"current"},{0x260E,2,"alarm"}
};
typedef struct {const char *tag;uint32_t v[9];int64_t t[9],begin,last_sync;unsigned n;bool complete;} IsoSnapshot;
static IsoSnapshot iso_snapshots[2];
static unsigned iso_snapshot_count;
#ifndef DM7DN_IMAGE
static bool isolated_snapshot(const char *tag){
    if(iso_snapshot_count>=2U)return fail("SNAPSHOT_BUDGET");
    IsoSnapshot *p=&iso_snapshots[iso_snapshot_count++];
    p->tag=tag;p->begin=clock_us();p->last_sync=sync_last_us;
    for(unsigned i=0;i<9U;++i){
        if(!serial_stop()||!rd(snapshot_items[i].index,0,snapshot_items[i].width,&p->v[i]))return false;
        p->t[i]=clock_us();++p->n;
        uint32_t v=p->v[i];
        if((i==1U&&dist(signed_pos(v),reference)>TOLERANCE)||
           (i==2U&&v!=(uint32_t)reference)||
           (i==3U&&v!=(sync_count?1U:0U))||
           (i==4U&&v!=15U&&v!=47U)||
           (i==5U&&!enabled(v))||(i==6U&&!idle(v))||
           (i==7U&&v>CURRENT_CANDIDATE)||(i==8U&&v!=0U))
            return fail("ISOLATED_SNAPSHOT");
    }
    p->complete=true;return true;
}
#endif
static void print_iso_snapshots(void){
    for(unsigned j=0;j<iso_snapshot_count;++j){
        const IsoSnapshot *p=&iso_snapshots[j];const uint32_t *v=p->v;
        printf("MODE7I_SNAPSHOT_TIMING,%s,begin_us=%" PRId64 ",last_sync_us=%" PRId64 ",reads=%u\n",p->tag,p->begin,p->last_sync,p->n);
        for(unsigned i=0;i<p->n;++i)
            printf("MODE7I_REG,%s,%04X,%s,t_us=%" PRId64 ",raw=%08" PRIX32 "\n",p->tag,(unsigned)snapshot_items[i].index,snapshot_items[i].name,p->t[i],v[i]);
        if(p->complete)printf("MODE7I_SNAPSHOT,%s,cw=%04" PRIX32 ",sw=%04" PRIX32 ",cache=%" PRId32 ",actual=%" PRId32 ",sync=%" PRIu32 ",pwm_signed=%" PRId32 ",velocity_raw=%" PRId32 ",current_raw=%" PRIu32 ",alarm=%04" PRIX32 "\n",
            p->tag,v[4],v[5],signed_pos(v[2]),signed_pos(v[1]),v[3],speed_signed(v[0]),speed_signed(v[6]),v[7],v[8]);
    }
}
#ifdef FULL_MODE7_IMAGE
/* Integrated preflight: synthetic staging, real clock, no CAN init.
 * Automatically executed once before the operator preparation prompt.
 * Not proof of actual CAN timing, hidden demand clearance or safety. */
static TaskHandle_t preflight_owner;
static esp_timer_handle_t preflight_timer;
static bool full_stream_complete;
static void preflight_wake(void *arg){(void)arg;xTaskNotifyGive(preflight_owner);}
static bool preflight_wait(int64_t at){
    while(clock_us()<at){
        int64_t left=at-clock_us();
        if(left<=0)break;
        (void)esp_timer_stop(preflight_timer);
        if(esp_timer_start_once(preflight_timer,(uint64_t)left)!=ESP_OK)return false;
        (void)ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS((uint32_t)(left/1000)+20)+1);
        (void)esp_timer_stop(preflight_timer);
    }
    return true;
}
static bool full_preflight(void){
    printf("MODE7_PREFLIGHT_BEGIN,cycles=%u,can_tx=0,motor_OFF\n",TOTAL_CYCLES);
    fflush(stdout);
    preflight_owner=xTaskGetCurrentTaskHandle();
    esp_timer_create_args_t args={.callback=preflight_wake,.name="m7full_wait"};
    if(esp_timer_create(&args,&preflight_timer)!=ESP_OK)return false;
    const int64_t offsets[]={300,450,650,1000,500,350,800,400};
    int64_t release=clock_us()+CYCLE_US,max_release=0,max_late=0,prev=0,max_dev=0;
    unsigned n=0,late_count=0,release_count=0,stage_missed=0;
    bool ran=true;
    for(unsigned k=0;k<TOTAL_CYCLES;++k,release+=CYCLE_US){
        if(!preflight_wait(release)){ran=false;break;}
        int64_t r=clock_us()-release;
        if(r>max_release)max_release=r;
        if(r>250LL)++release_count;
        if(!preflight_wait(release+offsets[k%8U])){ran=false;break;}
        int64_t slot=release+D3_SYNC_PHASE_US;
        if(clock_us()>=slot)++stage_missed;
        if(!preflight_wait(slot-D3_SYNC_EARLY_US)){ran=false;break;}
        while(clock_us()<slot){}
        int64_t t=clock_us(),late=t-slot;
        if(late>max_late)max_late=late;
        if(late>D3_SYNC_LATE_US)++late_count;
        if(prev){int64_t dev=t-prev-CYCLE_US;if(dev<0)dev=-dev;if(dev>max_dev)max_dev=dev;}
        prev=t;++n;
    }
    (void)esp_timer_stop(preflight_timer);
    bool deleted=esp_timer_delete(preflight_timer)==ESP_OK;
    (void)ulTaskNotifyTake(pdTRUE,0);
    bool pass=ran&&deleted&&n==TOTAL_CYCLES&&!late_count&&!release_count&&!stage_missed;
    printf("MODE7_PREFLIGHT,%s,cycles=%u,release_max_us=%" PRId64 ",slot_late_max_us=%" PRId64 ",slot_over100=%u,release_over250=%u,stage_missed=%u,max_abs_dev_us=%" PRId64 ",can_tx=0\n",
        pass?"PASS":"FAIL",n,max_release,max_late,late_count,release_count,stage_missed,max_dev);
    return pass;
}
#endif
static bool stream(void){
    int32_t block_min=reference,block_max=reference;
    uint32_t block_hold_errors=0;
    int64_t release=clock_us()+CYCLE_US;
    for(unsigned k=0;k<RUN_CYCLES;++k,release+=CYCLE_US){
        while(clock_us()<release){
            if(!serial_stop()||!drain()||!fresh())return false;
            if(clock_us()<release)(void)d2d_wait(release);
        }
        int64_t now=clock_us(),end=release+CYCLE_US;
        int64_t jitter=now-release;if(jitter>max_release)max_release=jitter;
        if(jitter>250LL||now>=end||!clean()||!fresh())return fail("RELEASE_DEADLINE");
        if(hb_enabled&&consumer_required&&now>=hb_due){
            CanFrame f={0};int64_t done=0;
            if(!canopen_heartbeat_build(127U,CANOPEN_HEARTBEAT_OPERATIONAL,&f)||
               !send_deadline(&f,end,&done))return fail("STREAM_HB");
            int64_t gap=done-hb_last_tx;if(gap>max_gap)max_gap=gap;
            if(gap>150000LL)return fail("STREAM_HB_GAP");
            hb_last_tx=done;hb_due=done+100000LL;++hb_tx;
        }
        int32_t target=ISOLATED_ONLY?reference:trajectory(k);
#if !defined(DMODE7I_IMAGE)
        const int64_t sync_slot=release+D3_SYNC_PHASE_US;
        if(!stage(target,sync_slot))return false;
#else
        if(!stage(target,end))return false;
#endif
        if(k<HOLD_CYCLES){
            hold_trace[k].target=target;
            hold_trace[k].actual=actual_pdo;
            hold_trace[k].us=reply_us;
            hold_trace_n=k+1U;
        }
        int64_t e=dist(actual_pdo,last_cmd);if(e>peak_error)peak_error=e;
        if(e>TRACK_LIMIT)return fail("TRACKING_LIMIT");
        if(actual_pdo<min_pos)min_pos=actual_pdo;
        if(actual_pdo>max_pos)max_pos=actual_pdo;
        const unsigned block_k=k%BLOCK_CYCLES;
        if(block_k<HOLD_CYCLES&&dist(actual_pdo,reference)>TOLERANCE)return fail("INITIAL_HOLD");
        if(block_k>=BLOCK_CYCLES-100U&&dist(actual_pdo,reference)>TOLERANCE){
            ++hold_errors;++block_hold_errors;
        }
        if(actual_pdo<block_min)block_min=actual_pdo;
        if(actual_pdo>block_max)block_max=actual_pdo;
#if !defined(DMODE7I_IMAGE)
        /* Wait for the absolute phase, not for a relative delay from TPDO.
         * No heartbeat or new demand inside this wait. Never catch up by
         * sending a late SYNC outside the declared slot budget. */
#ifdef FULL_MODE7_IMAGE
        full_current_slot_us=sync_slot;
        /* Drain/validate before the short final clock wait. The previous
         * loop repeatedly ran serial and TWAI queries right at the
         * phase boundary, so its last iteration could overshoot.
         * Interrupts remain enabled. sync_once() repeats the operator,
         * RX, transport and freshness checks immediately before TX.
         * No command or recovery is issued inside this wait. */
        while(clock_us()<sync_slot-D3_SYNC_EARLY_US){
            int64_t t=clock_us();
            if(!serial_stop()||!drain()||!fresh())return false;
            int64_t elapsed=clock_us()-t;
            if(elapsed>full_slot_poll_max_us)full_slot_poll_max_us=elapsed;
            if(clock_us()<sync_slot-D3_SYNC_EARLY_US)
                (void)d2d_wait(sync_slot-D3_SYNC_EARLY_US);
        }
        int64_t poll_begin=clock_us();
        if(!serial_stop()||!drain()||!fresh())return false;
        int64_t poll_elapsed=clock_us()-poll_begin;
        if(poll_elapsed>full_slot_poll_max_us)full_slot_poll_max_us=poll_elapsed;
        while(clock_us()<sync_slot){}
#else
        while(clock_us()<sync_slot){
            if(!serial_stop()||!drain()||!fresh())return false;
            if(clock_us()<sync_slot)(void)d2d_wait(sync_slot);
        }
#endif
        int64_t slot_late=clock_us()-sync_slot;
        if(slot_late>d3_slot_max_late)d3_slot_max_late=slot_late;
        if(slot_late>D3_SYNC_LATE_US)return fail("D3_SYNC_SLOT_LATE");
#endif
        if(!sync_once(target,end))return false;
        int64_t dt=clock_us()-release;if(dt>max_cycle)max_cycle=dt;
        if(dt>=CYCLE_US)return fail("CYCLE_DEADLINE");
        ++cycles;
        /* Qualify each complete block after its final successful SYNC,
         * before another target is staged. No printing in the live loop. */
        if(!ISOLATED_ONLY&&block_k+1U==BLOCK_CYCLES){
            if(block_hold_errors||block_max<reference+AMPLITUDE-TRACK_LIMIT||
               block_min>reference-AMPLITUDE+TRACK_LIMIT)
                return fail("ROUND_TRAJECTORY_EVIDENCE");
            ++trajectory_rounds_complete;
            block_min=block_max=reference;block_hold_errors=0;
        }
    }
    if(ISOLATED_ONLY)return cycles==RUN_CYCLES&&rpdo_count==RUN_CYCLES&&sync_count==RUN_CYCLES&&!demand_pending;
    if(trajectory_rounds_complete!=TRAJECTORY_ROUNDS||hold_errors||max_pos<reference+AMPLITUDE-TRACK_LIMIT||
       min_pos>reference-AMPLITUDE+TRACK_LIMIT)return fail("TRAJECTORY_EVIDENCE");
    return true;
}
#ifdef DM7DN_IMAGE
static bool neutral_stream_complete, neutral_disable_readback;
/* Do not leave the drive logically enabled for a post-burst performance
 * snapshot. On clean finite completion, issue the existing guarded
 * CW0000 immediately, then observe disabled-state feedback. */
static bool neutral_disable(void){
    if(demand_pending||pdo_pending||sdo_ambiguous||changing||state!=5U||
       !armed||!active||!drain()||!fresh()||!clean())
        return fail("NEUTRAL_DISABLE_GUARD");
    hb_enabled=false;
    active=false;
    if(!wr(0x6040,2,0U)||!eq(0x6040,0,2,0U)||!eq(0x2613,0,2,0U))
        return fail("NEUTRAL_DISABLE_READBACK");
    neutral_disable_readback=true;
    /* Preserve existing disabled-state position/velocity/electrical
     * qualification; the readback evidence is reported separately. */
    if(!stationary(reference,false))return fail("NEUTRAL_POST_DISABLE");
    armed=false;arm_window=false;return true;
}
#endif
#ifndef DM7DN_IMAGE
static bool normal_disable(void){
#ifdef FULL_MODE7_IMAGE
    /* Stream has already passed the final 100-sample position hold.
     * Disable before the terminal SDO sweep; never continue SYNC after
     * stream rejection or attempt a second disable. */
    if(demand_pending||pdo_pending||sdo_ambiguous||changing||state!=5U||
       !armed||!active||!drain()||!fresh()||!clean())
        return fail("FINAL_DISABLE_GUARD");
    hb_enabled=false;active=false;
    if(!wr(0x6040,2,0U)||!eq(0x6040,0,2,0U)||!eq(0x2613,0,2,0U))
        return fail("FINAL_DISABLE_READBACK");
    full_disable_readback=true;
    if(!eq(0x607A,0,4,(uint32_t)reference)||!eq(0x261C,0,2,1U)||
       !eq(0x6060,0,1,7U)||!stationary(reference,false))
        return fail("FINAL_POST_DISABLE");
    armed=false;arm_window=false;return true;
#else
    if(!eq(0x607A,0,4,(uint32_t)reference)||!eq(0x261C,0,2,1U)||
       !eq(0x6060,0,1,7U)||!stationary(reference,true)||
       !electrical())return fail("FINAL_HOLD");
    uint32_t cw;
    if(!rd(0x6040,0,2,&cw)||(cw!=15U&&cw!=47U))return fail("FINAL_CW");
    /* Suppress active PDO status checks only immediately before the
     * explicit disable edge. No further RPDO/SYNC is allowed. */
    active=false;
    if(!wr(0x6040,2,0U)||!eq(0x6040,0,2,0U)||!eq(0x2613,0,2,0U)||
       !stationary(reference,false))return fail("FINAL_DISABLE");
    armed=false;arm_window=false;hb_enabled=false;return true;
#endif
}
#endif
static void mode7_run(void){
    printf("%s_READY,joint=%u,node=%u\n",IMAGE_NAME,(unsigned)TEST_JOINT,(unsigned)TEST_NODE);
    if((TEST_JOINT!=1U&&TEST_JOINT!=2U&&!(TEST_JOINT==3U&&TEST_NODE==3U))||(ISOLATED_ONLY&&(TEST_JOINT!=1U||TEST_NODE!=1U))){printf("DMODE7_END,BLOCKED,reason=JOINT_PROFILE\n");return;}
    if(TEST_JOINT==3U)printf("J3 Mode7 candidate: original J1 raw trajectory; cold entry only, no warm watchdog recovery after incomplete Mode3. Independently qualify pending-target clearance, physical stopping/travel reserve and fault containment before motion. No production release.\n");
    if(TEST_JOINT==2U)printf("J2 candidate: unchanged J1 raw interpolation profile; independent physical travel/stopping envelope and reviewed independent fault containment for prior moving CAN/driver faults required before local authorization. No production release.\n");
    if(ISOLATED_ONLY)printf("%s: ONLY with independent physical torque isolation maintained continuously, CAN logic powered, secured fixture, rated supply, sole controller and independent cutoff. No physical motion authorized. No changed target, %u neutral 2ms cycles. r prepares, separate r authorizes isolated diagnostic; 0 cancels.\n",IMAGE_NAME,RUN_CYCLES);
    else printf("Mode7 candidate: independent physical torque inhibition during preparation, verified cold or qualified clean SDO-only restart entry and independently qualified pending-target clearance after any preceding fault, rated supply, sole controller, secured unloaded actuator, physical travel/stopping reserve, verified repeated-duty/thermal conditions and independent cutoff required. r prepares only, separate r arms; 0 terminates.\n");
#ifdef FULL_MODE7_IMAGE
    if(!full_preflight()){printf("DMODE7_END,BLOCKED,reason=OFFLINE_PREFLIGHT,tx=0\n");return;}
    printf("MODE7_PREFLIGHT_COMPLETE; no CAN initialized. Preparation remains separately authorized and motion prerequisites unchanged.\n");
#endif
#ifdef FULL_MODE7_IMAGE
    if(!full_confirm_preparation()){printf("DMODE7_END,CANCELLED,tx=0\n");return;}
#else
    if(!test_confirm_run()){printf("DMODE7_END,CANCELLED\n");return;}
#endif
    if(!d2d_bus_init()){printf("DMODE7_END,BLOCKED,reason=BUS_INIT\n");return;}
    deadline=clock_us()+120000000LL;
#ifdef DM7DN_IMAGE
    /* No SDO snapshots or serial printing during the neutral stream.
     * Three consecutive stationary samples already required by entry. */
    bool ok=entry()&&arm_confirm()&&prepare_active()&&neutral_stream_entry()&&stream();
    neutral_stream_complete=ok;
    if(ok)ok=neutral_disable();
#elif defined(FULL_MODE7_IMAGE)
    bool ok=entry()&&arm_confirm()&&prepare_active()&&neutral_stream_entry()&&stream();
    full_stream_complete=ok;
    if(ok)ok=normal_disable();
#else
    bool ok=entry()&&arm_confirm()&&prepare_active()&&neutral_stream_entry()&&
        (!ISOLATED_ONLY||isolated_snapshot("BEFORE_SYNC"))&&stream()&&
        (!ISOLATED_ONLY||isolated_snapshot(RUN_CYCLES==3U?"AFTER_3_SYNC":"AFTER_8_SYNC"))&&normal_disable();
#endif
    bool disable_verified=ok,stop_attempted=false,fault_cw0_readback=false;
    hb_enabled=false;
    if(!ok&&(armed||arm_window)){
        if(!strcmp(why,"NONE"))(void)fail("SEQUENCE");
        /* Do not send another RPDO, SYNC, NMT, heartbeat or recovery.
         * Only a one-shot CW0000 when transport and pending state are
         * unambiguous. If pending, independent cutoff is mandatory. */
        if(armed&&!demand_pending&&!pdo_pending&&!sdo_ambiguous&&!final_disable_started&&
           !changing&&state==5U&&drain()&&fresh()&&clean()){
            cleanup=true;active=false;stop_attempted=true;
            fault_cw0_readback=wr(0x6040,2,0U)&&eq(0x6040,0,2,0U);
            cleanup=false;
        }
    }
    D2dBusInfo bus={0};bool info=d2d_info(&bus),quiet=d2d_bus_quiet();
    d2d_print_errors();d2d_print_arbitration();
    print_iso_snapshots();
#ifdef FULL_MODE7_IMAGE
    if(full_restart_requested)
        printf("MODE7_RESTART_CONTINUATION,communication=%u,trajectory_complete=%u,disable_verified=%u\n",
            (unsigned)full_restart_verified,(unsigned)full_stream_complete,(unsigned)disable_verified);
    printf("MODE7_ROUNDS,complete=%u,expected=%u,block_cycles=%u\n",trajectory_rounds_complete,TRAJECTORY_ROUNDS,BLOCK_CYCLES);
    printf("MODE7_FULL_RESULT,trajectory_complete=%u,cw0_pwm0_readback=%u,expected_cycles=%u,pending=%u\n",
        (unsigned)full_stream_complete,(unsigned)full_disable_readback,TOTAL_CYCLES,(unsigned)demand_pending);
    printf("MODE7_LIVE_PHASE,poll_max_us=%" PRId64 ",post_guard_late_max_us=%" PRId64 ",tx_start_late_max_us=%" PRId64 ",tx_start_over100=%" PRIu32 ",source=SOFTWARE\n",
        full_slot_poll_max_us,full_slot_check_max_us,full_tx_start_late_max_us,full_tx_start_over100);
#endif
#ifdef DM7DN_IMAGE
    printf("MODE7_NEUTRAL_RESULT,stream_complete=%u,cw0_pwm0_readback=%u,position_guard_counts=32,changed_target=0\n",
        (unsigned)neutral_stream_complete,(unsigned)neutral_disable_readback);
#endif
#if !defined(DMODE7I_IMAGE)
    printf("MODE7_D3_PHASE,phase_us=%" PRId64 ",slot_late_max_us=%" PRId64 ",late_limit_us=%" PRId64 "\n",D3_SYNC_PHASE_US,d3_slot_max_late,D3_SYNC_LATE_US);
#endif
    ok=ok&&info&&quiet&&!bus.tec&&!bus.rec&&!bus.errors&&!bus.drops&&bus.state==0&&d2d_no_error_events();
    printf("MODE7_TIMING,cycles=%" PRIu32 ",expected=%u,release_max_us=%" PRId64 ",cycle_max_us=%" PRId64 ",tpdo_max_us=%" PRId64 ",hb_gap_max_us=%" PRId64 "\n",
        cycles,RUN_CYCLES,max_release,max_cycle,max_reply,max_gap);
    printf("MODE7_SYNC_TIMING,intervals=%u,min_us=%" PRId64 ",mean_us=%" PRId64 ",max_us=%" PRId64 ",max_abs_dev_us=%" PRId64 ",source=TX_CALLBACK\n",
        sync_intervals,sync_intervals?sync_min_us:0,sync_intervals?sync_sum_us/(int64_t)sync_intervals:0,sync_max_us,sync_max_dev_us);
    for(unsigned i=0;i<sync_count&&i<16U;++i)
        printf("MODE7_SYNC_SAMPLE,k=%u,t_us=%" PRId64 "\n",i,sync_first_us[i]);
    for(unsigned i=0;i<hold_trace_n;++i){
        if(i<16U||i+1U==hold_trace_n||i%25U==0U)
            printf("MODE7_HOLD_SAMPLE,k=%u,t_us=%" PRId64 ",target=%" PRId32 ",actual=%" PRId32 "\n",i,hold_trace[i].us,hold_trace[i].target,hold_trace[i].actual);
    }
    printf("MODE7_LAST,committed_command=%" PRId32 ",staged_command=%" PRId32 ",last_tpdo_actual=%" PRId32 ",pending=%u\n",last_cmd,staged_cmd,actual_pdo,(unsigned)demand_pending);
    printf("MODE7_TRACK,reference=%" PRId32 ",min=%" PRId32 ",max=%" PRId32 ",peak_prev_target_error=%" PRId64 ",final_hold_errors=%" PRIu32 "\n",
        reference,min_pos,max_pos,peak_error,hold_errors);
    printf("DMODE7_END,%s,cycles=%" PRIu32 ",rpdo=%" PRIu32 ",sync=%" PRIu32 ",tx=%" PRIu32 ",hb=%" PRIu32 ",disable_verified=%u,stop_attempted=%u,fault_cw0_readback=%u,pending=%u,tec=%" PRIu32 ",rec=%" PRIu32 ",errors=%" PRIu32 ",drops=%" PRIu32 ",quiet=%u,reason=%s\n",
        ok?"COMPLETE_REVIEW_REQUIRED":"STOPPED",cycles,rpdo_count,sync_count,tx,hb_tx,
        (unsigned)disable_verified,(unsigned)stop_attempted,(unsigned)fault_cw0_readback,(unsigned)demand_pending,
        bus.tec,bus.rec,bus.errors,bus.drops,(unsigned)quiet,why);
    if(ISOLATED_ONLY)printf("DMODE7I_RESULT,%s; register-only, maintain independent torque isolation; no motion permission, no pending-clearance proof, no automatic restart.\n",ok?"COMPLETE_ISOLATED":"STOPPED");
    else printf("Independently establish safe condition. Record physical direction, motion and stop. No automatic restart; no production qualification.\n");
    fflush(stdout);
}

#ifdef FULL_MODE7_IMAGE
static void full_can_task(void *arg){
    (void)arg;
    printf("MODE7_RT_CORES,can_core=%d,can_priority=%u,console_core=0,console_priority=5\n",
        (int)xPortGetCoreID(),(unsigned)uxTaskPriorityGet(NULL));
    mode7_run();
    full_phase_set(FULL_INPUT_DONE);
    /* d2d_timed retains the owner task handle; do not delete/reuse it.
     * No restart of the completed or aborted qualification session. */
    vTaskSuspend(NULL);
}
#endif

void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
#ifdef FULL_MODE7_IMAGE
#if CONFIG_FREERTOS_UNICORE
    printf("DMODE7_END,BLOCKED,reason=DUAL_CORE_REQUIRED,tx=0\n");
#else
    full_commands=xQueueCreate(4U,sizeof(FullCommand));
    if(!full_commands){printf("DMODE7_END,BLOCKED,reason=COMMAND_QUEUE,tx=0\n");return;}
    if(xTaskCreatePinnedToCore(full_console_task,"m7_console",4096,NULL,5,NULL,0)!=pdPASS){
        printf("DMODE7_END,BLOCKED,reason=CONSOLE_TASK_CREATE,tx=0\n");return;
    }
    if(xTaskCreatePinnedToCore(full_can_task,"m7_can",8192,NULL,18,NULL,1)!=pdPASS){
        full_phase_set(FULL_INPUT_DONE);
        printf("DMODE7_END,BLOCKED,reason=CAN_TASK_CREATE,tx=0\n");return;
    }
#endif
#else
    mode7_run();
#endif
}
