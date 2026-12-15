/* DCAN02: J1 first-SYNC control observation, independently inhibited.
 * C allows one operator-approved current-limit download only.
 * No CW/mode changes, changed target, or automatic restart.
 * Not a physical motion or production active-mode qualification. */
#include "d2d_timed.h"
#include "canopen_sdo.h"
#include "canopen_nmt.h"
#include "canopen_heartbeat.h"
#include "avatar_m_pdo.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <inttypes.h>
#include <stdint.h>
#include <string.h>
#define NODE TEST_NODE
static const char *why="NONE";
static bool read_only_session=false, protection_only_session=false, disable_only_session=false;
/* B is a separate operator-authorized, physically inhibited experiment.
 * Existing C/D/G guards are unchanged. Never release physical inhibition. */
static bool batch_session=false,batch_enable_window=false,batch_hb_allowed=false;
static bool final_batch=false,final_disable_only=false;
static bool r01_disable_session=false,r01_post_disable=false,r01_probe_permitted=false,r01_probe_attempted=false;
static const char *r01_disable_verdict="NOT_RUN";
static bool r01_recovery_session=false,r01_restart_permitted=false,r01_restart_attempted=false;
static bool r01_recovery_transition=false;
static bool r02_session=false,r02_replace_permitted=false,r02_replace_attempted=false,r02_replace_verified=false;
static uint32_t r02_replacement=0;
static const char *r02_verdict="NOT_RUN";
static bool r01_sync_off_session=false,r01_sync_off_permitted=false,r01_sync_off_attempted=false,r01_sync_off_verified=false;
static const char *r01_sync_off_verdict="NOT_RUN";
static bool r01_reset_session=false,r01_app_reset_session=false,r01_reset_permitted=false,r01_reset_attempted=false;
static bool r01_reset_window=false,r01_reset_boot=false,r01_reset_preop=false,r01_reset_profile_ok=false;
static int64_t r01_reset_begin=0;
static const char *r01_reset_verdict="NOT_RUN";
static const char *r01_reset_tag(void){return r01_app_reset_session?"R01_F":"R01_E";}
static const char *r01_recovery_verdict="NOT_RUN";
static bool r01_control_ok=false,r01_terminal_ok=false;
static bool final_disable_tx_attempted=false,final_partial_disable_ok=false;
static uint32_t final_last_confirmed_cw=0U;
static bool batch_permit=false,batch_config_ok=false,batch_c07_ok=false,batch_fsm_ok=false;
static bool batch_sync_ok=false,batch_disable_ok=false,batch_terminal_ok=false;
static CanFrame batch_permitted;
static int64_t batch_hb_limit=1500000LL;
static const char *batch_mode_verdict="NOT_RUN";
static unsigned batch_markers=0;
static bool disable_attempted=false,disable_acked=false;
static uint32_t disable_readback=UINT32_MAX,disable_sw=UINT32_MAX;
static bool protection_attempted=false,protection_acked=false;
static uint32_t protection_before=UINT32_MAX,protection_after=UINT32_MAX;
#define J1_APPROVED_CANDIDATE 3503U
static unsigned audit_reads=0;
/* Read-only a accepts the known cold producer period during discovery.
 * After reading 1017, tighten to the corresponding supported window. */
static int64_t audit_hb_limit=1500000LL;
static bool audit_session=false,audit_state_locked=false;
static unsigned audit_hb_consecutive=0,audit_hb_changes=0;
static unsigned audit_pdo_count[3]={0};
static D2dRx audit_pdo_last[3];
static uint8_t state=4U, next_state=4U;
static bool changing=false, position_valid=false, pdo_pending=false,pdo_seen=false;
static unsigned hb_count=0,hb_sent=0,rpdo_sent=0,sync_sent=0;
static int64_t hb_last=0,hb_due=0,hb_tx_last=0,hb_gap=0,session_end=0,rpdo_done=0;
static int64_t pos_min=0,pos_max=0,last_position_rx=0;
static uint32_t cache=0;
static uint32_t sync_samples[6]={UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX};
static int64_t now(void){return esp_timer_get_time();}
static bool fail(const char *s){if(!strcmp(why,"NONE"))why=s;return false;}
static bool clean(void){
    D2dBusInfo v={0};
    return (now()<session_end&&d2d_transport_ok()&&d2d_no_error_events()&&d2d_info(&v)&&
        !v.tec&&!v.rec&&!v.errors&&!v.drops&&v.state==0)||fail("BUS_OR_SESSION");
}
static bool fresh(void){
    const int64_t limit=batch_session?batch_hb_limit:
        ((read_only_session&&audit_session)?audit_hb_limit:300000LL);
    return (hb_last&&now()-hb_last<=limit)||fail("HB_STALE");
}
static uint32_t le32(const uint8_t *v){return (uint32_t)v[0]|((uint32_t)v[1]<<8)|((uint32_t)v[2]<<16)|((uint32_t)v[3]<<24);}
static int64_t s32(uint32_t v){return v&0x80000000U?(int64_t)v-4294967296LL:(int64_t)v;}
static bool sw_ok(uint32_t sw){return sw==0x0414U||sw==0x0434U;}
/* Bit10 is target achievement, not a drive enable bit. Allow its
 * observed change ONLY after first SYNC in the enabled B marker phase.
 * All other bits must match the previously qualified enabled pattern. */
static bool batch_marker_status(uint32_t sw){
    return batch_enable_window&&(sw==0x0437U||(sync_sent>0U&&sw==0x0037U));
}
static bool terminal_only_session=false;
static uint32_t terminal_sync_before=UINT32_MAX,terminal_sync_after=UINT32_MAX;
static bool near_pos(uint32_t raw){
    int64_t v=s32(raw);
    if(!position_valid)return fail("POSITION_REFERENCE_MISSING");
    if(v<pos_min)pos_min=v;
    if(v>pos_max)pos_max=v;
    return pos_max-pos_min<=(batch_session?4LL:2LL)||fail("POSITION_SPAN");
}
static bool observe(const D2dRx *r){
    const CanFrame *f=&r->frame;
    /* A read-only forensic audit must observe the actual state, not
     * reject known TPDOs solely because alarm state was assumed.
     * This branch cannot be entered by either active selector. */
    if(audit_session){
        if(f->id==0x700U+NODE&&f->dlc==1U){
            const uint8_t seen=f->data[0];
            if(r01_reset_session&&r01_reset_window&&r01_reset_attempted&&r01_post_disable&&
               !batch_enable_window&&r->us>=r01_reset_begin){
                if(seen==0U&&!r01_reset_boot){
                    r01_reset_boot=true;state=0U;hb_last=r->us;++hb_count;
                    audit_hb_consecutive=1U;++audit_hb_changes;
                    printf("%s,BOOTUP,t_us=%" PRId64 "\n",r01_reset_tag(),r->us);
                    return true;
                }
                if(seen==0x7FU&&r01_reset_boot&&!r01_reset_preop){
                    r01_reset_preop=true;state=seen;next_state=seen;changing=false;
                    hb_last=r->us;++hb_count;audit_hb_consecutive=1U;++audit_hb_changes;
                    printf("%s,PREOP,t_us=%" PRId64 "\n",r01_reset_tag(),r->us);
                    return true;
                }
            }
            if(seen!=4U&&seen!=5U&&seen!=0x7FU){
                printf("DCAN02_AUDIT_HB_UNEXPECTED,%02X\n",(unsigned)seen);
                return fail("AUDIT_HB_STATE");
            }
            if(!hb_count||seen!=state){
                /* Only the explicitly inhibited H heartbeat recovery window
                 * may observe either healthy state. All other transitions
                 * retain their exact expected-state gate. */
                if(r01_recovery_transition&&r01_recovery_session&&r01_post_disable&&
                   !batch_enable_window&&state==4U&&changing&&hb_tx_last&&
                   (seen==5U||seen==0x7FU)){
                    printf("R01_C,RECOVERY_HEARTBEAT,observed=%02X,t_us=%" PRId64 "\n",
                           (unsigned)seen,r->us);
                    next_state=seen;
                }
                if(batch_session&&audit_state_locked&&(!changing||seen!=next_state)){
                    printf("B_HB_STATE_REJECT,previous=%02X,observed=%02X,expected=%02X,changing=%u,t_us=%" PRId64 "\n",
                           (unsigned)state,(unsigned)seen,(unsigned)next_state,(unsigned)changing,r->us);
                    return fail("B_HB_STATE");
                }
                printf("DCAN02_AUDIT_HB,state=%02X,t_us=%" PRId64 "\n",(unsigned)seen,r->us);
                if(hb_count)++audit_hb_changes;
                state=seen;
                audit_hb_consecutive=0;
                if(audit_state_locked&&!batch_session)return fail("AUDIT_STATE_CHANGED");
                if(batch_session&&changing&&seen==next_state)changing=false;
            }
            ++audit_hb_consecutive;++hb_count;hb_last=r->us;
            return true;
        }
        unsigned slot=3U;
        if(f->id==0x180U+NODE&&f->dlc==6U)slot=0U;
        else if(f->id==0x380U+NODE&&f->dlc==8U)slot=1U;
        else if(f->id==0x480U+NODE&&f->dlc==6U)slot=2U;
        if(slot<3U){
            if(batch_session){
                if(slot==2U){
                    AvatarMFeedback fb={0};
                    if(!pdo_pending||pdo_seen||r->us<=rpdo_done||
                       !avatar_m_parse_tpdo4(NODE,f,&fb))return fail("B_TPDO4_MATCH");
                    const bool replacement_reply=r02_session&&r01_post_disable&&
                        r02_replace_attempted&&!batch_enable_window&&!r02_replace_verified;
                    if(!(replacement_reply?sw_ok(fb.statusword):batch_marker_status(fb.statusword)))
                        return fail("B_TPDO4_STATUS");
                    if(position_valid&&!near_pos(le32(f->data)))return false;
                    pdo_seen=true;
                }else if(position_valid){
                    if(final_disable_only){
                        const int64_t x=s32(le32(f->data));
                        if(x<pos_min)pos_min=x;
                        if(x>pos_max)pos_max=x;
                    }else if(!near_pos(le32(f->data)))return false;
                    if(slot==0U){
                        uint16_t sw=(uint16_t)f->data[4]|((uint16_t)f->data[5]<<8);
                        if(!sw_ok(sw)&&!batch_marker_status(sw))return fail("B_TPDO1_STATUS");
                    }else{
                        uint32_t v=le32(f->data+4);
                        if(!final_disable_only&&v!=0U&&v!=1U&&v!=UINT32_MAX&&v!=65535U)return fail("B_TPDO3_VELOCITY");
                    }
                }
            }
            ++audit_pdo_count[slot];
            audit_pdo_last[slot]=*r;
            return true;
        }
        printf("DCAN02_AUDIT_UNEXPECTED,id=%03" PRIX32 ",dlc=%u\n",(uint32_t)f->id,(unsigned)f->dlc);
        return fail("UNEXPECTED_RX");
    }
    if(f->id==0x700U+NODE&&f->dlc==1U){
        if(changing&&f->data[0]==next_state){state=next_state;changing=false;}
        else if(f->data[0]!=state)return fail("HB_STATE");
        hb_last=r->us;++hb_count;return true;
    }
    const bool op=state==5U||(changing&&next_state==5U);
    if(op&&f->id==0x180U+NODE&&f->dlc==6U){
        uint16_t sw=(uint16_t)f->data[4]|((uint16_t)f->data[5]<<8);
        return (sw_ok(sw)&&near_pos(le32(f->data)))||fail("TPDO1_STATE");
    }
    if(op&&f->id==0x380U+NODE&&f->dlc==8U){
        uint32_t v=le32(f->data+4);
        return ((v==0U||v==1U||v==UINT32_MAX||v==65535U)&&near_pos(le32(f->data)))||fail("TPDO3_STATE");
    }
    if(state==5U&&f->id==0x480U+NODE){
        AvatarMFeedback fb={0};
        if(!pdo_pending||pdo_seen||r->us<=rpdo_done||
           !avatar_m_parse_tpdo4(NODE,f,&fb))return fail("TPDO4_MATCH");
        uint32_t raw=0;memcpy(&raw,&fb.actual_position,4);
        if(!sw_ok(fb.statusword)||!near_pos(raw))return fail("TPDO4_STATE");
        pdo_seen=true;
        return true;
    }
    printf("DCAN02_UNEXPECTED,id=%03" PRIX32 ",dlc=%u\n",(uint32_t)f->id,(unsigned)f->dlc);
    return fail("UNEXPECTED_RX");
}
static bool drain(void){
    D2dRx r;unsigned n=0;
    while(d2d_pop(&r))if(++n>64U||!observe(&r))return fail("RX_DRAIN");
    return clean();
}
static bool send_frame(const CanFrame *f,int64_t deadline,int64_t *done){
    if(batch_session){
        const bool upload=f->id==0x601U&&f->dlc==8U&&f->data[0]==0x40U&&
            !f->data[4]&&!f->data[5]&&!f->data[6]&&!f->data[7];
        const bool heartbeat=batch_hb_allowed&&hb_due&&f->id==0x77FU&&
            f->dlc==1U&&f->data[0]==5U;
        const bool permitted=batch_permit&&f->id==batch_permitted.id&&
            f->dlc==batch_permitted.dlc&&!memcmp(f->data,batch_permitted.data,f->dlc);
        /* R01 post-disable: no new RPDO or enable. Only selector-specific
         * single-use exact interventions and a disabled-state probe, with
         * independent physical torque isolation mandatory throughout. */
        if(r01_post_disable&&!upload&&!heartbeat){
            if(r02_session&&r02_replace_permitted&&!r02_replace_attempted&&permitted&&
               state==5U&&!changing&&!batch_enable_window&&pdo_pending&&
               f->id==0x501U&&f->dlc==4U&&le32(f->data)==r02_replacement){
                r02_replace_attempted=true;
            }else if(r01_reset_session&&r01_reset_permitted&&!r01_reset_attempted&&permitted&&
               state==5U&&!changing&&!batch_enable_window&&!hb_due&&!batch_hb_allowed&&
               f->id==0U&&f->dlc==2U&&f->data[0]==(r01_app_reset_session?0x81U:0x82U)&&f->data[1]==NODE){
                r01_reset_attempted=true;r01_reset_begin=now();
            }else if(r01_sync_off_session&&r01_sync_off_permitted&&!r01_sync_off_attempted&&permitted&&
               state==5U&&!changing&&!batch_enable_window&&f->id==0x601U&&f->dlc==8U&&
               f->data[0]==0x2BU&&f->data[1]==0x1CU&&f->data[2]==0x26U&&
               f->data[3]==0U&&f->data[4]==0U&&f->data[5]==0U&&
               f->data[6]==0U&&f->data[7]==0U){
                r01_sync_off_attempted=true;
            }else if((r01_recovery_session||(r01_reset_session&&r01_reset_profile_ok))&&r01_restart_permitted&&!r01_restart_attempted&&permitted&&
               state==0x7FU&&!changing&&f->id==0U&&f->dlc==2U&&
               f->data[0]==1U&&f->data[1]==NODE){
                r01_restart_attempted=true;
            }else{
                if(!r01_probe_permitted||r01_probe_attempted||!permitted||state!=5U||changing||
                   (r01_sync_off_session&&!r01_sync_off_verified)||
                   (r02_session&&!r02_replace_verified)||
                   (r01_reset_session&&(!r01_reset_profile_ok||!r01_restart_attempted))||
                   f->id!=0x80U||f->dlc!=0U)return fail("R01_POST_DISABLE_TX_GUARD");
                r01_probe_attempted=true;
            }
        }
        if(final_disable_only&&!upload){
            if(final_disable_tx_attempted||!permitted||state!=5U||changing||hb_due||
               f->id!=0x601U||f->dlc!=8U||f->data[0]!=0x2BU||
               f->data[1]!=0x40U||f->data[2]!=0x60U||f->data[3]||
               f->data[4]||f->data[5]||f->data[6]||f->data[7])
                return fail("F_DISABLE_ONLY_TX_GUARD");
            final_disable_tx_attempted=true;
        }
        if(!upload&&!heartbeat&&!permitted)return fail("B_TX_GUARD");
        if(permitted)batch_permit=false;
    }
    /* All diagnostic/configuration traffic is upload-only except the
     * one exact J1 protection download. No heartbeat, NMT, PDO or SYNC
     * may leave the C path. A failed/ambiguous download is never retried. */
    if(read_only_session||protection_only_session||disable_only_session){
        bool upload=f->id==0x600U+NODE&&f->dlc==8U&&f->data[0]==0x40U&&
            !f->data[4]&&!f->data[5]&&!f->data[6]&&!f->data[7];
        if(!upload&&disable_only_session){
            if(disable_attempted||state!=4U||!audit_state_locked||changing||
               hb_due||hb_sent||rpdo_sent||sync_sent||
               f->id!=0x601U||f->dlc!=8U||f->data[0]!=0x2BU||
               f->data[1]!=0x40U||f->data[2]!=0x60U||f->data[3]||
               f->data[4]||f->data[5]||f->data[6]||f->data[7])
                return fail("DISABLE_TX_GUARD");
            disable_attempted=true;
        }else if(!upload){
            if(read_only_session||!protection_only_session||protection_attempted||
               state!=4U||changing||hb_due||hb_sent||rpdo_sent||sync_sent||
               f->id!=0x601U||f->dlc!=8U||f->data[0]!=0x2BU||
               f->data[1]!=0x1DU||f->data[2]!=0x26U||f->data[3]!=0U||
               f->data[4]!=0xAFU||f->data[5]!=0x0DU||f->data[6]||f->data[7])
                return fail("CONFIG_TX_GUARD");
            protection_attempted=true;
        }
    }
    return (clean()&&fresh()&&d2d_send(f,deadline,done)&&clean())||fail("TX_FAILURE");
}
static bool service(void){
    if(!hb_due||now()<hb_due)return true;
    CanFrame f={0};int64_t done=0;
    if(now()>hb_due+20000LL||!canopen_heartbeat_build(127U,CANOPEN_HEARTBEAT_OPERATIONAL,&f)||
       !send_frame(&f,hb_due+20000LL,&done))return fail("HB_TX");
    if(hb_tx_last){
        int64_t gap=done-hb_tx_last;if(gap>hb_gap)hb_gap=gap;
        if(gap>120000LL||gap<75000LL)return fail("HB_INTERVAL");
    }
    hb_tx_last=done;hb_due+=100000LL;++hb_sent;return true;
}
static bool wait_to(int64_t end){
    while(now()<end){
        if(!drain()||!fresh()||!service())return false;
        int64_t wake=end;if(hb_due&&hb_due<wake)wake=hb_due;
        if(now()<wake)(void)d2d_wait(wake);
    }
    return drain()&&fresh()&&service();
}
static bool reserve(void){
    if(!drain()||!fresh()||!service())return false;
    if(hb_due&&hb_due-now()<60000LL)return wait_to(hb_due);
    return true;
}
static bool read_obj(uint16_t index,uint8_t sub,uint8_t width,uint32_t *value){
    CanFrame tx={0};int64_t done=0;
    if(!reserve()||!canopen_sdo_build_read(NODE,index,sub,&tx))return fail("SDO_PRE");
    int64_t end=now()+50000LL;
    if(!send_frame(&tx,end,&done))return false;
    while(now()<end){
        D2dRx r;CanopenSdoResponse v={0};
        if(!d2d_pop(&r)){(void)d2d_wait(end);continue;}
        if(r.frame.id==0x580U+NODE){
            if(r.us<=done||!canopen_sdo_parse_response(NODE,&r.frame,&v)||
               v.index!=index||v.subindex!=sub||v.type!=CANOPEN_SDO_RESPONSE_READ||v.data_size!=width)
                return fail("SDO_MATCH");
            *value=v.value;
            if(index==0x6064U&&sub==0U)last_position_rx=r.us;
            return drain()&&fresh()&&service();
        }
        if(!observe(&r))return false;
    }
    printf("DCAN02_TIMEOUT,index=%04X,sub=%u\n",(unsigned)index,(unsigned)sub);
    return fail("SDO_TIMEOUT");
}
static bool eq(uint16_t index,uint8_t sub,uint8_t width,uint32_t expected){
    uint32_t v=0;if(!read_obj(index,sub,width,&v))return false;
    if(v!=expected){printf("DCAN02_MISMATCH,%04X,%u,expected=%08" PRIX32 ",actual=%08" PRIX32 "\n",(unsigned)index,(unsigned)sub,expected,v);return fail("READBACK");}
    return true;
}
static bool feedback(uint32_t *pos){
    /* F only: a single SDO velocity outlier starts a bounded read-only
     * settling check. No changed demand or controlword during this check.
     * Every position sample is included in the existing span guard.
     * Two consecutive accepted samples after an outlier are required;
     * no numerical expansion of the uncalibrated active envelope. */
    unsigned idle=0U;
    bool outlier=false;
    for(unsigned i=0U;i<(final_batch?5U:1U);++i){
        uint32_t vel=0;
        if(!read_obj(0x606C,0,2,&vel)||!read_obj(0x6064,0,4,pos))return false;
        if(!near_pos(*pos))return false;
        const bool stationary=vel==0U||vel==1U||vel==65535U;
        if(!stationary){outlier=true;idle=0U;}
        else ++idle;
        if(stationary&&(!outlier||idle>=2U))return true;
        printf("DCAN02_VELOCITY_%s,raw=%04" PRIX32 ",actual=%08" PRIX32 ",sample=%u,idle=%u\n",
               final_batch?"SETTLE":"REJECT",vel,*pos,i+1U,idle);
        if(!final_batch||i==4U)break;
        if(!wait_to(now()+20000LL))return false;
    }
    return fail("VELOCITY");
}
static bool equal_fresh_position(void){
    /* G only: accept the observed +/-1 count quantization envelope in
     * the independently inhibited same-target register experiment.
     * C remains exact. This is not physical neutrality or calibration.
     * Preserve <=2 total span including cache, idle velocity, <=20ms
     * freshness, and fail on any transport/state error. No new target. */
    const int64_t tolerance=protection_only_session?0LL:1LL;
    uint32_t pos=0;
    for(unsigned attempt=1U;attempt<=5U;++attempt){
        if(!feedback(&pos)||!drain()||!fresh())return false;
        const int64_t delta=s32(pos)-s32(cache);
        const int64_t age=last_position_rx?now()-last_position_rx:-1LL;
        const bool accepted=delta>=-tolerance&&delta<=tolerance&&age>=0LL&&age<=20000LL;
        printf("DCAN02_FRESH,%s,attempt=%u,state=%02X,cache=%08" PRIX32 ",actual=%08" PRIX32 ",delta=%" PRId64 ",age_us=%" PRId64 ",span=%" PRId64 ",tolerance=%" PRId64 "\n",
            accepted?"PASS":"WAIT",attempt,(unsigned)state,cache,pos,delta,age,pos_max-pos_min,tolerance);
        /* Account for console output latency as well. */
        if(accepted&&now()-last_position_rx<=20000LL&&drain()&&
           now()-last_position_rx<=20000LL)return true;
        if(strcmp(why,"NONE"))return false;
        /* Unlike immediate repeated samples, B permits a bounded
         * observation interval with heartbeat service and RX checks.
         * No widening of the accepted position or velocity envelope. */
        if(batch_session&&attempt<5U&&!wait_to(now()+80000LL))return false;
    }
    return fail("CACHE_NOT_FRESH_EQUAL");
}
static bool snapshot(unsigned stage,uint32_t alarm){
    uint32_t sw=0,pos=0,v=0,sync=0,cur=0;
    if(stage>=6U||!eq(0x6040,0,2,0U)||!read_obj(0x6041,0,2,&sw)||!sw_ok(sw)||
       !eq(0x260E,0,2,alarm)||!eq(0x6060,0,1,7U)||
       !eq(0x6081,0,4,0U)||!eq(0x60FF,0,4,0U)||!eq(0x607A,0,4,cache)||
       !read_obj(0x6079,0,2,&v)||v*10U<324U*327U||v*10U>396U*327U||
       !read_obj(0x6078,0,2,&cur)||cur>100U||
       !feedback(&pos)||!read_obj(0x261C,0,2,&sync))return fail("SNAPSHOT");
    sync_samples[stage]=sync;
    printf("DCAN02_SNAPSHOT,%u,state=%02X,cw=0000,sw=%04" PRIX32 ",alarm=%04" PRIX32 ",requested=7,cache=%08" PRIX32 ",pos=%08" PRIX32 ",sync=%" PRIu32 ",voltage_raw=%" PRIu32 ",current_raw=%" PRIu32 "\n",
        stage,(unsigned)state,sw,alarm,cache,pos,sync,v,cur);
    return sync<=1U||fail("UNKNOWN_SYNC_VALUE");
}
static bool transition(uint8_t expected,int64_t deadline){
    next_state=expected;changing=true;
    while(changing&&now()<deadline){
        if(!drain()||!fresh()||!service())return false;
        int64_t wake=deadline;if(hb_due&&hb_due<wake)wake=hb_due;
        if(changing&&now()<wake)(void)d2d_wait(wake);
    }
    return (!changing&&state==expected&&drain()&&fresh())||fail("STATE_TRANSITION");
}
static bool nmt(CanopenNmtCommand command,uint8_t expected){
    CanFrame f={0};int64_t done=0;
    if(!reserve()||!canopen_nmt_build(command,NODE,&f))return fail("NMT_PRE");
    /* No receive dispatch between this send and transition(). Never broadcast. */
    if(command==CANOPEN_NMT_START&&(!equal_fresh_position()||now()-last_position_rx>20000LL))return false;
    if(!send_frame(&f,now()+8000LL,&done))return false;
    return transition(expected,now()+400000LL);
}
static bool entry_heartbeat(void){
    int64_t end=now()+800000LL;
    while(hb_count<3U&&now()<end){
        if(!drain())return false;
        if(hb_count<3U)(void)d2d_wait(end);
    }
    return (hb_count>=3U&&fresh())||fail("ENTRY_HEARTBEAT");
}
static bool current_limit_read(uint32_t *value){
    if(!read_obj(0x261D,0,2,value))return false;
    printf("DCAN02_CURRENT_LIMIT,raw=%" PRIu32 ",hex=%04" PRIX32 ",candidate_min=10,candidate_max=3509\n",*value,*value);
    return true;
}
/* Manual v1.6 pp12-15. Observe values, including values outside the
 * stated range. 2601 is a setting, not independently verified torque
 * feedback. No writes, mode changes, heartbeat recovery or stimulus. */
static bool audit_passive_entry(void){
    /* Observe with no application TX for longer than the configured
     * 2000ms watchdog interval. A surviving HB05 is evidence, not
     * authorization. Lock the observed HB state for the upload sweep. */
    const int64_t end=now()+3500000LL;
    while(now()<end){
        if(!drain())return false;
        if(now()<end)(void)d2d_wait(end);
    }
    if(!drain()||audit_hb_consecutive<3U||!fresh())
        return fail("AUDIT_NO_STABLE_HEARTBEAT");
    printf("DCAN02_AUDIT_PASSIVE,state=%02X,hb=%u,consecutive=%u,changes=%u,tpdo1=%u,tpdo3=%u,tpdo4=%u,application_tx=0\n",
        (unsigned)state,hb_count,audit_hb_consecutive,audit_hb_changes,
        audit_pdo_count[0],audit_pdo_count[1],audit_pdo_count[2]);
    audit_state_locked=true;
    return true;
}
static bool manual_audit(void){
    if(!audit_passive_entry())return false;
    uint32_t period=0U;
    if(!read_obj(0x1017,0,2,&period))return false;
    ++audit_reads;
    printf("DCAN02_AUDIT,1017,0,2,heartbeat_period_ms,hex=%08" PRIX32 ",raw=%" PRIu32 "\n",period,period);
    if(period!=100U&&period!=1000U)return fail("AUDIT_UNQUALIFIED_HB_PERIOD");
    audit_hb_limit=period==100U?300000LL:1500000LL;
    if(!fresh())return false;
    static const struct {uint16_t idx;uint8_t width;const char *name;} checks[]={
        {0x6040,2,"controlword"},
        {0x6041,2,"statusword"},
        {0x260E,2,"alarm"},
        {0x261C,2,"sync_control"},
        {0x2613,2,"output_pwm_raw"},
        {0x6078,2,"actual_current_raw"},
        {0x607A,4,"target_cache"},
        {0x6064,4,"actual_position"},
        {0x606C,2,"actual_velocity_raw"},
        {0x6060,1,"work_mode_readback"},
        {0x2601,2,"drive_output_setting"},
        {0x2618,2,"stationary_output_setting"},
        {0x2619,2,"special_mode_setting"},
        {0x60FD,2,"input_port_state"},
        {0x261D,2,"current_limit_setting"},
        {0x6079,2,"voltage_raw"}
    };
    for(unsigned i=0;i<sizeof checks/sizeof checks[0];++i){
        uint32_t value=0;
        if(!read_obj(checks[i].idx,0,checks[i].width,&value)){
            printf("DCAN02_AUDIT_STOP,index=%04X,name=%s\n",(unsigned)checks[i].idx,checks[i].name);
            D2dTxDiagnostic tx=d2d_last_tx();
            printf("DCAN02_AUDIT_LAST_TX,id=%03" PRIX32 ",stage=%u,submit_rc=%d,callback_seen=%u,callback_ok=%u,start_us=%" PRId64 ",callback_us=%" PRId64 "\n",
                tx.id,tx.stage,tx.submit_rc,(unsigned)tx.callback_seen,(unsigned)tx.callback_ok,tx.start_us,tx.callback_us);
            return false;
        }
        ++audit_reads;
        printf("DCAN02_AUDIT,%04X,0,%u,%s,hex=%08" PRIX32 ",raw=%" PRIu32 "\n",
            (unsigned)checks[i].idx,(unsigned)checks[i].width,checks[i].name,value,value);
    }
    return hb_sent==0U&&rpdo_sent==0U&&sync_sent==0U&&drain()&&fresh();
}
static void print_audit_rx(void){
    printf("DCAN02_AUDIT_RX,state=%02X,hb=%u,consecutive=%u,changes=%u\n",
        hb_count?(unsigned)state:255U,hb_count,audit_hb_consecutive,audit_hb_changes);
    for(unsigned i=0;i<3U;++i){
        if(!audit_pdo_count[i])continue;
        const D2dRx *r=&audit_pdo_last[i];
        printf("DCAN02_AUDIT_TPDO,id=%03" PRIX32 ",count=%u,last_us=%" PRId64 ",data=",
            (uint32_t)r->frame.id,audit_pdo_count[i],r->us);
        for(unsigned j=0;j<r->frame.dlc;++j)printf("%02X",(unsigned)r->frame.data[j]);
        putchar('\n');
    }
}
/* Separate inhibited alarm-state disable characterization. No recovery,
 * SYNC, NMT, target, mode, protection or save writes. Never assert that
 * register 0000 or HB04 establishes physical torque removal. */
static bool disable_snapshot(const char *phase,uint32_t *cw,uint32_t *sw,
                             uint32_t *target,uint32_t *pos){
    uint32_t alarm=0,sync=0,pwm=0,current=0,vel=0,mode=0,limit=0,voltage=0;
    if(!read_obj(0x6040,0,2,cw)||!read_obj(0x6041,0,2,sw)||
       !read_obj(0x260E,0,2,&alarm)||!read_obj(0x261C,0,2,&sync)||
       !read_obj(0x2613,0,2,&pwm)||!read_obj(0x6078,0,2,&current)||
       !read_obj(0x607A,0,4,target)||!read_obj(0x6064,0,4,pos)||
       !read_obj(0x606C,0,2,&vel)||!read_obj(0x6060,0,1,&mode)||
       !read_obj(0x261D,0,2,&limit)||!read_obj(0x6079,0,2,&voltage))
        return false;
    printf("DCAN02_DISABLE_SNAPSHOT,%s,state=%02X,cw=%04" PRIX32 ",sw=%04" PRIX32 ",alarm=%04" PRIX32 ",sync=%" PRIu32 ",pwm=%04" PRIX32 ",current=%" PRIu32 ",target=%08" PRIX32 ",actual=%08" PRIX32 ",vel=%04" PRIX32 ",mode=%" PRIu32 ",limit=%" PRIu32 ",voltage=%" PRIu32 "\n",
        phase,(unsigned)state,*cw,*sw,alarm,sync,pwm,current,*target,*pos,vel,mode,limit,voltage);
    if(terminal_only_session){
        if(disable_attempted)terminal_sync_after=sync;else terminal_sync_before=sync;
        if(disable_attempted&&pwm!=0U)return fail("TERMINAL_PWM");
    }
    return (state==4U&&alarm==0x20U&&(terminal_only_session?sync<=1U:sync==0U)&&mode==7U&&
        limit==J1_APPROVED_CANDIDATE&&voltage*10U>=324U*327U&&
        voltage*10U<=396U*327U&&current<=100U&&
        (vel==0U||vel==1U||vel==65535U))||fail("DISABLE_SNAPSHOT_STATE");
}
static bool disable_one_write(void){
    CanFrame tx={0};int64_t done=0;
    if(!disable_only_session||disable_attempted||!reserve()||
       !canopen_sdo_build_write_u16(NODE,0x6040,0,0U,&tx))
        return fail("DISABLE_WRITE_PRE");
    int64_t end=now()+50000LL;
    if(!send_frame(&tx,end,&done))return false;
    while(now()<end){
        D2dRx r;CanopenSdoResponse v={0};
        if(!d2d_pop(&r)){(void)d2d_wait(end);continue;}
        if(r.frame.id==0x580U+NODE){
            if(r.us<=done||!canopen_sdo_parse_response(NODE,&r.frame,&v)||
               v.index!=0x6040U||v.subindex!=0U)
                return fail("DISABLE_ACK_MATCH");
            if(v.type==CANOPEN_SDO_RESPONSE_ABORT){
                printf("DCAN02_DISABLE_ABORT,code=%08" PRIX32 "\n",v.abort_code);
                return fail("DISABLE_ABORT");
            }
            if(v.type!=CANOPEN_SDO_RESPONSE_WRITE_OK)return fail("DISABLE_ACK_TYPE");
            disable_acked=true;
            return drain()&&fresh();
        }
        if(!observe(&r))return false;
    }
    return fail("DISABLE_ACK_TIMEOUT");
}
static bool alarm_disable(void){
    uint32_t cw=0,sw=0,target=0,pos=0,after_target=0,after_pos=0;
    if(!audit_passive_entry()||state!=4U||
       !eq(0x2615,0,2,1U)||!eq(0x1017,0,2,100U)||
       !eq(0x1016,1,4,0x007F07D0U)||
       !eq(0x1403,2,1,1U)||!eq(0x60FF,0,4,0U)||
       !eq(0x6081,0,4,0U)||
       !disable_snapshot("before",&cw,&sw,&target,&pos)||
       !(terminal_only_session?
          ((cw==0x000FU||cw==0x002FU)&&(sw==0x0037U||sw==0x0437U)&&target==0x001B773EU):
          (cw==0x002FU&&sw==0x0437U&&target==0x001B773DU)))
        return fail("DISABLE_ENTRY");
    if(!eq(0x6040,0,2,cw)||!eq(0x6041,0,2,sw)||
       !eq(0x260E,0,2,0x20U)||!disable_one_write())return false;
    if(!disable_snapshot("after",&disable_readback,&disable_sw,&after_target,&after_pos))
        return false;
    if(disable_readback!=0U||!sw_ok(disable_sw)||after_target!=target)
        return fail("DISABLE_POST_STATE");
    if(!wait_to(now()+350000LL)||
       !disable_snapshot("retained",&disable_readback,&disable_sw,&after_target,&after_pos))
        return false;
    return (disable_readback==0U&&sw_ok(disable_sw)&&after_target==target&&
        state==4U&&!hb_sent&&!rpdo_sent&&!sync_sent&&clean())||
        fail("DISABLE_RETENTION");
}
/* Operator-approved candidate: catalogue p6 rated 3.5A, manual p15
 * threshold/delay encoding; preserves the existing last digit 3.
 * This is not a manufacturer-qualified protection setting or motion
 * release. Keep independent physical inhibition throughout.
 * No save/reset, heartbeat restoration, controlword or target changes. */
static bool protection_write(void){
    CanFrame tx={0};int64_t done=0;
    if(!protection_only_session||protection_attempted||!reserve()||
       !canopen_sdo_build_write_u16(NODE,0x261D,0,J1_APPROVED_CANDIDATE,&tx))
        return fail("PROTECTION_WRITE_PRE");
    int64_t end=now()+50000LL;
    if(!send_frame(&tx,end,&done))return false;
    while(now()<end){
        D2dRx r;CanopenSdoResponse v={0};
        if(!d2d_pop(&r)){(void)d2d_wait(end);continue;}
        if(r.frame.id==0x580U+NODE){
            if(r.us<=done||!canopen_sdo_parse_response(NODE,&r.frame,&v)||
               v.index!=0x261DU||v.subindex!=0U)
                return fail("PROTECTION_ACK_MATCH");
            if(v.type==CANOPEN_SDO_RESPONSE_ABORT){
                printf("DCAN02_PROTECTION_ABORT,code=%08" PRIX32 "\n",v.abort_code);
                return fail("PROTECTION_ABORT");
            }
            if(v.type!=CANOPEN_SDO_RESPONSE_WRITE_OK)return fail("PROTECTION_ACK_TYPE");
            protection_acked=true;
            return drain()&&fresh();
        }
        if(!observe(&r))return false;
    }
    return fail("PROTECTION_ACK_TIMEOUT");
}
static bool configure_protection(void){
    if(!entry_heartbeat()||!eq(0x2615,0,2,1U)||
       !eq(0x1017,0,2,100U)||!eq(0x1016,1,4,0x007F07D0U)||
       !eq(0x1403,2,1,1U)||!read_obj(0x607A,0,4,&cache)||!cache)
        return fail("PROTECTION_ENTRY");
    position_valid=true;pos_min=pos_max=s32(cache);
    if(!snapshot(0,0x20U)||sync_samples[0]!=0U||
       !current_limit_read(&protection_before))return fail("PROTECTION_BASELINE");
    if(protection_before!=7003U&&protection_before!=J1_APPROVED_CANDIDATE)
        return fail("PROTECTION_UNEXPECTED_OLD");
    if(protection_before==7003U){
        if(!equal_fresh_position()||!eq(0x6040,0,2,0U)||
           !eq(0x260E,0,2,0x20U)||!protection_write())return false;
    }
    if(!read_obj(0x261D,0,2,&protection_after)||
       protection_after!=J1_APPROVED_CANDIDATE)return fail("PROTECTION_READBACK");
    if(!snapshot(1,0x20U)||sync_samples[1]!=0U||
       !wait_to(now()+350000LL)||
       !eq(0x261D,0,2,J1_APPROVED_CANDIDATE)||
       !eq(0x6040,0,2,0U)||!eq(0x260E,0,2,0x20U)||
       !eq(0x607A,0,4,cache)||!eq(0x6060,0,1,7U)||
       !eq(0x261C,0,2,0U))return fail("PROTECTION_RETENTION");
    return state==4U&&!hb_due&&!hb_sent&&!rpdo_sent&&!sync_sent&&clean();
}
static bool run_batch(void){
    if(!entry_heartbeat())return false;
    uint32_t current_limit=0;
    if(!eq(0x2615,0,2,NODE)||!eq(0x1017,0,2,100U)||!eq(0x1016,1,4,0x007F07D0U)||
       !eq(0x1005,0,4,0x80U)||!eq(0x1403,1,4,0x501U)||!eq(0x1403,2,1,1U)||
       !eq(0x1603,0,1,1U)||!eq(0x1603,1,4,0x607A0020U)||
       !eq(0x1803,1,4,0x481U)||!eq(0x1803,2,1,255U)||
       !eq(0x1A03,0,1,2U)||!eq(0x1A03,1,4,0x60640020U)||!eq(0x1A03,2,4,0x60410010U)||
       !eq(0x1800,1,4,0x181U)||!eq(0x1A00,0,1,2U)||!eq(0x1A00,1,4,0x60640020U)||!eq(0x1A00,2,4,0x60410010U)||
       !eq(0x1802,1,4,0x381U)||!eq(0x1A02,0,1,2U)||!eq(0x1A02,1,4,0x60640020U)||!eq(0x1A02,2,4,0x606C0020U)||
       !current_limit_read(&current_limit))return fail("ENTRY_PROFILE");
    if(current_limit!=J1_APPROVED_CANDIDATE)return fail("CURRENT_LIMIT_NOT_APPROVED_CANDIDATE");
    if(!read_obj(0x607A,0,4,&cache)||!cache)return fail("ENTRY_CACHE");
    printf("DCAN02_ENTRY,current_limit_raw=%" PRIu32 ",cache=%08" PRIX32 "\n",current_limit,cache);
    position_valid=true;pos_min=pos_max=s32(cache);
    if(!snapshot(0,0x20U)||sync_samples[0]!=0U)return fail("ENTRY_SYNC");
    uint32_t pos=0;
    for(unsigned i=0;i<5U;i++){
        if(i&&!wait_to(now()+50000LL))return false;
        if(!feedback(&pos))return false;
    }
    if(!equal_fresh_position())return false;
    /* Independent torque inhibition must persist with CAN alive.
     * Heartbeat restoration may reactivate retained drive demand. */
    hb_due=now();
    if(!transition(0x7FU,now()+1500000LL)||!snapshot(1,0U)||sync_samples[1]!=0U||
       !eq(0x261D,0,2,J1_APPROVED_CANDIDATE))return fail("RECOVERY");
    if(!nmt(CANOPEN_NMT_START,5U)||!snapshot(2,0U)||sync_samples[2]!=0U)return fail("START_SYNC");
    CanFrame f={0};int32_t target=0;memcpy(&target,&cache,4);
    if(!avatar_m_build_rpdo4(NODE,target,&f)||!reserve()||!equal_fresh_position())return fail("RPDO_PRE");
    pdo_pending=true;
    if(!send_frame(&f,now()+8000LL,&rpdo_done))return false;
    ++rpdo_sent;
    int64_t reply_end=rpdo_done+8000LL;
    while(!pdo_seen&&now()<reply_end){
        if(!drain())return false;
        if(!pdo_seen)(void)d2d_wait(reply_end);
    }
    if(!pdo_seen||now()>=reply_end||!drain())return fail("TPDO4_MISSING");
    pdo_pending=false;
    /* Intentional diagnostic delay: not the production 2ms cycle. */
    if(!snapshot(3,0U)||sync_samples[3]!=0U||
       !eq(0x261D,0,2,J1_APPROVED_CANDIDATE))return fail("PRE_SYNC_BASELINE_CHANGED");
    if(!reserve()||!equal_fresh_position())return fail("SYNC_PRE");
    avatar_m_build_sync(&f);
    int64_t done=0;
    if(!send_frame(&f,now()+8000LL,&done))return false;
    ++sync_sent;
    if(!snapshot(4,0U)||!nmt(CANOPEN_NMT_PRE_OPERATIONAL,0x7FU))return false;
    /* Record post-PREOP value separately, then withhold all application TX. */
    uint32_t preop_sync=0;
    if(!read_obj(0x261C,0,2,&preop_sync)||preop_sync>1U)return fail("POST_PREOP_SYNC");
    printf("DCAN02_PREOP_SYNC,%" PRIu32 "\n",preop_sync);
    hb_due=0;
    if(!transition(4U,now()+3500000LL)||!snapshot(5,0x20U))return false;
    return clean();
}

/* B: one bounded cold-to-terminal qualification. All potentially
 * actuating traffic is explicitly authorized by the local B selection;
 * continuous independently verified physical torque inhibition is
 * mandatory, including during the logical enable and cache markers.
 * Never infer physical inhibition from sampled registers. */
static bool b_send(const CanFrame *f,int64_t end,int64_t *done){
    if(!batch_session||batch_permit||f->dlc>8U)return fail("B_PERMIT");
    batch_permitted=*f;batch_permit=true;
    const bool ok=send_frame(f,end,done);
    batch_permit=false;
    return ok;
}
static bool b_write(uint16_t idx,uint8_t sub,uint8_t width,uint32_t value){
    CanFrame tx={0};int64_t done=0;
    /* Exact allowlist for this one experiment. No save, reset, RPDO
     * mapping change, arbitrary demand, or enable in PRE-OP. */
    const bool configuration=state==0x7FU&&!batch_enable_window&&
        ((idx==0x6060U&&sub==0&&width==1&&value==7U)||
         (idx==0x6081U&&sub==0&&width==4&&value==0U)||
         (idx==0x1016U&&sub==1&&width==4&&value==0x007F07D0U)||
         (idx==0x1017U&&sub==0&&width==2&&value==100U)||
         (idx==0x1403U&&sub==2&&width==1&&value==1U)||
         (idx==0x261DU&&sub==0&&width==2&&value==J1_APPROVED_CANDIDATE)||
         (idx==0x607AU&&sub==0&&width==4&&position_valid&&value==cache)||
         (idx==0x6040U&&sub==0&&width==2&&value==0U));
    const bool control=state==5U&&batch_config_ok&&batch_c07_ok&&idx==0x6040U&&
        sub==0&&width==2&&(value==0U||value==6U||
        (batch_enable_window&&(value==7U||value==15U)));
    const bool sync_off=r01_sync_off_session&&r01_post_disable&&
        r01_sync_off_permitted&&!r01_sync_off_attempted&&!batch_enable_window&&
        state==5U&&!changing&&batch_config_ok&&batch_c07_ok&&
        idx==0x261CU&&sub==0U&&width==2U&&value==0U;
    if(!configuration&&!control&&!sync_off)return fail("B_WRITE_GUARD");
    if(!reserve())return false;
    if(idx==0x607AU&&(!equal_fresh_position()||!eq(0x6040,0,2,0U)))return false;
    if(control&&value!=0U&&!equal_fresh_position())return false;
    if(sync_off&&(!eq(0x6040,0,2,0U)||!eq(0x260E,0,2,0U)||
                 !eq(0x2613,0,2,0U)||!eq(0x261C,0,2,1U)||
                 !eq(0x607A,0,4,cache)))return false;
    bool built=width==1?canopen_sdo_build_write_u8(NODE,idx,sub,(uint8_t)value,&tx):
        width==2?canopen_sdo_build_write_u16(NODE,idx,sub,(uint16_t)value,&tx):
        width==4?canopen_sdo_build_write_u32(NODE,idx,sub,value,&tx):false;
    if(!built)return fail("B_BUILD_WRITE");
    int64_t end=now()+50000LL;
    if(!b_send(&tx,end,&done))return false;
    while(now()<end){
        D2dRx r;CanopenSdoResponse v={0};
        if(!d2d_pop(&r)){(void)d2d_wait(end);continue;}
        if(r.frame.id==0x581U){
            if(r.us<=done||!canopen_sdo_parse_response(NODE,&r.frame,&v)||
               v.index!=idx||v.subindex!=sub)return fail("B_ACK_MATCH");
            if(v.type==CANOPEN_SDO_RESPONSE_ABORT){
                printf("B_ABORT,%04X,%u,%08" PRIX32 "\n",(unsigned)idx,(unsigned)sub,v.abort_code);
                return fail("B_ACK_ABORT");
            }
            if(v.type!=CANOPEN_SDO_RESPONSE_WRITE_OK)return fail("B_ACK_TYPE");
            if(!drain()||!fresh()||!service()||!eq(idx,sub,width,value))return false;
            printf("B_WRITE,%04X,%u,value=%08" PRIX32 ",ACK_READBACK\n",(unsigned)idx,(unsigned)sub,value);
            return true;
        }
        if(!observe(&r))return false;
    }
    return fail("B_WRITE_TIMEOUT");
}
static bool b_nmt(CanopenNmtCommand cmd,uint8_t expected){
    CanFrame f={0};int64_t done=0;
    if(!((cmd==CANOPEN_NMT_PRE_OPERATIONAL&&state==5U&&expected==0x7FU)||
        (cmd==CANOPEN_NMT_START&&state==0x7FU&&expected==5U&&batch_config_ok&&batch_c07_ok&&
         !batch_enable_window&&batch_hb_allowed)))return fail("B_NMT_GUARD");
    if(!reserve()||!canopen_nmt_build(cmd,NODE,&f))return false;
    if(cmd==CANOPEN_NMT_START&&(!eq(0x6040,0,2,0U)||!equal_fresh_position()))return false;
    if(!b_send(&f,now()+8000LL,&done))return false;
    return transition(expected,now()+(batch_hb_limit==1500000LL?2500000LL:400000LL));
}
/* sw_expected==UINT32_MAX means either observed disabled raw status;
 * cw_expected==UINT32_MAX means only the two explicitly enabled patterns
 * 000F/002F, not permission to accept enable from disabled state. */
static bool b_snapshot(const char *phase,uint32_t cw_expected,uint32_t sw_expected,
                       uint32_t expected_cache,uint32_t expected_sync,uint32_t expected_alarm){
    uint32_t cw=0,sw=0,alarm=0,mode=0,target=0,sync=0,pwm=0,cur=0,voltage=0,pos=0;
    /* F: observe the disabled register edge before establishing a new
     * stationary reference. Never reuse this exception for active states,
     * nonzero cache, heartbeat recovery or the marker phase. */
    const bool disabled_edge=final_batch&&state==0x7FU&&!hb_sent&&!rpdo_sent&&!sync_sent&&
        cw_expected==0U&&expected_cache==0U&&expected_sync==0U&&expected_alarm==0U&&
        !strcmp(phase,"C07_AFTER");
    if(!read_obj(0x6040,0,2,&cw)||!read_obj(0x6041,0,2,&sw)||
       !read_obj(0x260E,0,2,&alarm)||!read_obj(0x6060,0,1,&mode)||
       !read_obj(0x607A,0,4,&target)||!read_obj(0x261C,0,2,&sync)||
       !read_obj(0x2613,0,2,&pwm)||!read_obj(0x6078,0,2,&cur)||
       !read_obj(0x6079,0,2,&voltage)||
       !(disabled_edge?read_obj(0x6064,0,4,&pos):feedback(&pos)))return false;
    if(disabled_edge)printf("F_DISABLED_EDGE,position=%08" PRIX32 ",stationarity=PENDING\n",pos);
    printf("B_SNAPSHOT,%s,state=%02X,cw=%04" PRIX32 ",sw=%04" PRIX32 ",alarm=%04" PRIX32 ",mode=%" PRIu32 ",cache=%08" PRIX32 ",actual=%08" PRIX32 ",sync=%" PRIu32 ",pwm=%04" PRIX32 ",current=%" PRIu32 ",voltage=%" PRIu32 "\n",
        phase,(unsigned)state,cw,sw,alarm,mode,target,pos,sync,pwm,cur,voltage);
    if(!(cw_expected==UINT32_MAX?(cw==15U||cw==47U):cw==cw_expected)||
       !(sw_expected==UINT32_MAX?sw_ok(sw):(sw_expected==0x0437U&&sync_sent>0U?batch_marker_status(sw):sw==sw_expected))||
       alarm!=expected_alarm||mode!=7U||target!=expected_cache||
       !(expected_sync==UINT32_MAX?sync<=1U:sync==expected_sync)||
       cur>100U||voltage*10U<324U*327U||voltage*10U>396U*327U||
       (cw_expected==0U&&pwm!=0U))
        return fail("B_SNAPSHOT_MISMATCH");
    return eq(0x261D,0,2,J1_APPROVED_CANDIDATE)&&eq(0x6081,0,4,0U)&&
        eq(0x60FF,0,4,0U)&&eq(0x1403,2,1,1U)&&clean();
}
static bool b_map(void){
    static const struct {uint16_t idx;uint8_t sub,width;uint32_t value;} map[]={
        {0x1005,0,4,0x80U},{0x1403,1,4,0x501U},{0x1603,0,1,1U},{0x1603,1,4,0x607A0020U},
        {0x1803,1,4,0x481U},{0x1803,2,1,255U},{0x1A03,0,1,2U},
        {0x1A03,1,4,0x60640020U},{0x1A03,2,4,0x60410010U},
        {0x1800,1,4,0x181U},{0x1A00,0,1,2U},{0x1A00,1,4,0x60640020U},{0x1A00,2,4,0x60410010U},
        {0x1802,1,4,0x381U},{0x1A02,0,1,2U},{0x1A02,1,4,0x60640020U},{0x1A02,2,4,0x606C0020U}
    };
    for(unsigned i=0;i<sizeof map/sizeof map[0];++i)
        if(!eq(map[i].idx,map[i].sub,map[i].width,map[i].value))return false;
    return true;
}
/* Read-only settling after explicit disable, before target staging.
 * Every position sample counts toward the original four-count envelope.
 * No change to active velocity, freshness or position criteria. */
static bool b_stationary_anchor(void){
    if(state!=0x7FU||!batch_c07_ok||!batch_config_ok||
       !eq(0x6040,0,2,0U)||!eq(0x260E,0,2,0U)||
       !eq(0x2613,0,2,0U)||!eq(0x607A,0,4,0U))return fail("B_SETTLE_ENTRY");
    position_valid=false;
    int64_t lo=0,hi=0;
    unsigned consecutive=0;
    uint32_t pos=0,vel=0;
    const int64_t end=now()+2500000LL;
    for(unsigned i=0;i<25U&&now()<end;++i){
        if(!read_obj(0x606C,0,2,&vel)||!read_obj(0x6064,0,4,&pos))return false;
        const int64_t x=s32(pos);
        if(!i)lo=hi=x;
        if(x<lo)lo=x;
        if(x>hi)hi=x;
        const bool idle=vel==0U||vel==1U||vel==65535U;
        printf("B_SETTLE,sample=%u,velocity_raw=%04" PRIX32 ",position=%08" PRIX32 ",span=%" PRId64 ",idle=%u\n",
            i+1U,vel,pos,hi-lo,(unsigned)idle);
        if(hi-lo>4LL)return fail("B_SETTLE_SPAN");
        consecutive=idle?consecutive+1U:0U;
        if(consecutive>=5U){
            cache=pos;pos_min=lo;pos_max=hi;position_valid=true;
            printf("B_SETTLE_END,PASS,anchor=%08" PRIX32 ",span=%" PRId64 ",consecutive=%u\n",cache,hi-lo,consecutive);
            return clean()&&fresh()&&eq(0x6040,0,2,0U)&&
                eq(0x260E,0,2,0U)&&eq(0x2613,0,2,0U);
        }
        if(!wait_to(now()+80000LL))return false;
    }
    return fail("B_SETTLE_VELOCITY");
}
static bool b_finish_prepare(void){
    if(!b_stationary_anchor()||
       !b_snapshot("DISABLED_SETTLED",0U,UINT32_MAX,0U,0U,0U))return false;
    if(!b_write(0x607A,0,4,cache)||!b_snapshot("PREOP_NEUTRAL",0U,UINT32_MAX,cache,0U,0U)||
       !equal_fresh_position())return false;
    batch_hb_allowed=true;hb_due=now();
    if(!wait_to(now()+350000LL)||!b_snapshot("PREOP_HB",0U,UINT32_MAX,cache,0U,0U))return false;
    return b_nmt(CANOPEN_NMT_START,5U)&&b_snapshot("OP_DISABLED",0U,UINT32_MAX,cache,0U,0U);
}
/* Only the exact disabled PRE-OP checkpoint from the stopped B run
 * is resumable. No alarm recovery or retained target is accepted. */
static bool b_resume_prepare(void){
    uint32_t sw=0,v=0,cur=0;
    batch_hb_limit=300000LL;
    if(state!=0x7FU||audit_hb_changes||audit_pdo_count[0]||
       audit_pdo_count[1]||audit_pdo_count[2]||!fresh()||
       !eq(0x2615,0,2,1U)||!eq(0x6040,0,2,0U)||
       !read_obj(0x6041,0,2,&sw)||!sw_ok(sw)||
       !eq(0x260E,0,2,0U)||!eq(0x6060,0,1,7U)||
       !eq(0x1017,0,2,100U)||!eq(0x1016,0,1,1U)||
       !eq(0x1016,1,4,0x007F07D0U)||!eq(0x1403,2,1,1U)||
       !eq(0x261D,0,2,J1_APPROVED_CANDIDATE)||!eq(0x261C,0,2,0U)||
       !eq(0x607A,0,4,0U)||!eq(0x6081,0,4,0U)||
       !eq(0x60FF,0,4,0U)||!eq(0x2613,0,2,0U)||
       !read_obj(0x6079,0,2,&v)||v*10U<324U*327U||v*10U>396U*327U||
       !read_obj(0x6078,0,2,&cur)||cur>100U||!b_map())
        return fail("B_RESUME_ENTRY");
    batch_config_ok=true;batch_c07_ok=true;
    printf("B_RESUME,VERIFIED_DISABLED_PREOP,prior_healthy_disable_evidence=1\n");
    return b_finish_prepare();
}

static bool b_prepare(void){
    uint32_t lim=0,v=0,cur=0,vel=0,anchor=0;
    if(!audit_passive_entry())return false;
    if(state==0x7FU)return b_resume_prepare();
    if(state!=5U||
       !eq(0x2615,0,2,1U)||!eq(0x6040,0,2,2U)||!eq(0x6041,0,2,0x0414U)||
       !eq(0x260E,0,2,0U)||!eq(0x6060,0,1,1U)||!eq(0x1017,0,2,1000U)||
       !eq(0x1016,1,4,0x007F03E8U)||!eq(0x1403,2,1,255U)||
       !eq(0x261C,0,2,0U)||!eq(0x607A,0,4,0U)||!eq(0x60FF,0,4,0U)||
       !read_obj(0x261D,0,2,&lim)||(lim!=7003U&&lim!=J1_APPROVED_CANDIDATE)||
       !read_obj(0x6079,0,2,&v)||v*10U<324U*327U||v*10U>396U*327U||
       !read_obj(0x6078,0,2,&cur)||cur>100U||!read_obj(0x606C,0,2,&vel)||
       (vel!=0U&&vel!=1U&&vel!=65535U))return fail("B_COLD_ENTRY");
    printf("B_COLD_LIMIT,%" PRIu32 "\n",lim);
    if(!b_nmt(CANOPEN_NMT_PRE_OPERATIONAL,0x7FU)||
       !eq(0x6040,0,2,2U)||!eq(0x6041,0,2,0x0414U)||!eq(0x260E,0,2,0U)||
       !eq(0x6060,0,1,1U)||!eq(0x607A,0,4,0U))return fail("B_PREOP_ENTRY");
    if(!b_map())return false;
    if(!b_write(0x6060,0,1,7U)||!b_write(0x6081,0,4,0U)||
       !b_write(0x1016,1,4,0x007F07D0U)||!b_write(0x1017,0,2,100U)||
       !b_write(0x1403,2,1,1U))return false;
    unsigned old_hb=hb_count;
    if(!wait_to(now()+1200000LL)||hb_count-old_hb<3U)return fail("B_PRODUCER_OBSERVATION");
    batch_hb_limit=300000LL;
    if(!fresh()||!eq(0x6040,0,2,2U)||!eq(0x6041,0,2,0x0414U)||!eq(0x260E,0,2,0U))return false;
    if(lim==7003U&&!b_write(0x261D,0,2,J1_APPROVED_CANDIDATE))return false;
    if(!eq(0x261D,0,2,J1_APPROVED_CANDIDATE)||!eq(0x261C,0,2,0U)||
       !eq(0x607A,0,4,0U)||!eq(0x60FF,0,4,0U)||!eq(0x6040,0,2,2U)||
       !read_obj(0x6064,0,4,&anchor))return false;
    cache=anchor;position_valid=true;pos_min=pos_max=s32(anchor);
    batch_config_ok=true;
    printf("B_CONFIGURATION,VERIFIED_REGISTER,anchor=%08" PRIX32 "\n",cache);
    if(!b_snapshot("C07_BEFORE",2U,0x0414U,0U,0U,0U)||
       !b_write(0x6040,0,2,0U))return false;
    if(final_batch)position_valid=false;
    if(!b_snapshot("C07_AFTER",0U,UINT32_MAX,0U,0U,0U))return false;
    batch_c07_ok=true;
    return b_finish_prepare();
}
/* R01 marker observation only: the fixed disabled reference, all
 * sampled feedback and the existing four-count total-span gate remain
 * unchanged. Exact target readback is a separate measurement.
 * This is an independently torque-isolated diagnostic envelope,
 * NOT an allowed following error or motion-calibrated tolerance.
 * Cold preparation, neutral staging, NMT and enable retain +/-1. */
static bool marker_feedback(void){
    if(!r01_disable_session)return equal_fresh_position();
    if(!batch_fsm_ok||!position_valid||state!=5U||changing||
       (!batch_enable_window&&!r01_post_disable))return fail("R01_FEEDBACK_CONTEXT");
    uint32_t pos=0;
    if(!feedback(&pos)||!drain()||!fresh())return false;
    const int64_t delta=s32(pos)-s32(cache);
    const int64_t age=last_position_rx?now()-last_position_rx:-1LL;
    const bool bounded=pos_min<=s32(cache)&&s32(cache)<=pos_max&&
        pos_max-pos_min<=4LL&&age>=0LL&&age<=20000LL;
    printf("R01_MARKER_FEEDBACK,%s,cache=%08" PRIX32 ",actual=%08" PRIX32
           ",delta=%" PRId64 ",span=%" PRId64 ",age_us=%" PRId64 "\n",
           bounded?"PASS":"REJECT",cache,pos,delta,pos_max-pos_min,age);
    return (bounded&&drain()&&fresh()&&now()-last_position_rx<=20000LL)||
        fail("R01_MARKER_FEEDBACK");
}
static bool b_stage_marker(uint32_t old,uint32_t target,uint32_t sync_before){
    CanFrame f={0};int32_t signed_target=0;memcpy(&signed_target,&target,4);
    if(!batch_enable_window||!batch_fsm_ok||state!=5U||old==target||
       s32(target)-s32(cache)<-1LL||s32(target)-s32(cache)>1LL||
       !b_snapshot("BEFORE_RPDO",UINT32_MAX,0x0437U,old,sync_before,0U)||
       !reserve()||!marker_feedback()||!avatar_m_build_rpdo4(NODE,signed_target,&f))
        return fail("B_MARKER_GUARD");
    pdo_seen=false;pdo_pending=true;
    if(!b_send(&f,now()+8000LL,&rpdo_done))return false;
    ++rpdo_sent;
    int64_t end=rpdo_done+8000LL;
    while(!pdo_seen&&now()<end){
        if(!drain())return false;
        if(!pdo_seen)(void)d2d_wait(end);
    }
    if(!pdo_seen||now()>=end||!drain())return fail("B_TPDO4_MISSING");
    pdo_pending=false;
    /* Unlike G, this test intentionally establishes logical enable
     * first. 002F is only accepted within that explicit enable window.
     * Changed cache before SYNC fails; no SYNC follows a failed guard. */
    if(!b_snapshot("WITHHELD_SYNC",UINT32_MAX,0x0437U,old,sync_before,0U)||
       !reserve()||!marker_feedback())return false;
    return true;
}
static bool b_marker(uint32_t old,uint32_t target,uint32_t sync_before){
    if(!b_stage_marker(old,target,sync_before))return false;
    CanFrame f={0};avatar_m_build_sync(&f);int64_t done=0;
    if(!b_send(&f,now()+8000LL,&done))return false;
    ++sync_sent;
    if(!b_snapshot("AFTER_SYNC",UINT32_MAX,0x0437U,target,1U,0U))return false;
    ++batch_markers;return true;
}
/* Optional 6061 evidence in a NEW context: Operational, mode7 requested,
 * explicit disable and neutral cache staged, before logical enable. No inferred mode from
 * cache behavior. A timeout permits only a bounded receive quarantine;
 * late/orphan SDO is fatal. Heartbeats are serviced independently. */
static bool b_mode_probe(void){
    CanFrame f={0};int64_t done=0;
    if(!batch_config_ok||!batch_c07_ok||state!=5U||batch_enable_window||
       !eq(0x6040,0,2,0U)||!eq(0x260E,0,2,0U)||!eq(0x6060,0,1,7U)||
       !eq(0x607A,0,4,cache)||!eq(0x2613,0,2,0U)||
       !reserve()||!canopen_sdo_build_read(NODE,0x6061,0,&f)||
       !b_send(&f,now()+8000LL,&done))return false;
    int64_t end=done+250000LL;
    batch_mode_verdict="TIMEOUT_BLOCKED";
    while(now()<end){
        D2dRx r;CanopenSdoResponse v={0};
        if(!d2d_pop(&r)){
            if(!clean()||!fresh()||!service())return false;
            int64_t wake=end;if(hb_due&&hb_due<wake)wake=hb_due;
            if(now()<wake)(void)d2d_wait(wake);
            continue;
        }
        if(r.frame.id==0x581U){
            if(r.us<=done||!canopen_sdo_parse_response(NODE,&r.frame,&v)||
               v.index!=0x6061U||v.subindex!=0U)return fail("B_MODE_MATCH");
            if(v.type==CANOPEN_SDO_RESPONSE_ABORT){
                batch_mode_verdict="ABORT_BLOCKED";
                printf("B_MODE_ABORT,%08" PRIX32 "\n",v.abort_code);
            }else if(v.type==CANOPEN_SDO_RESPONSE_READ&&v.data_size==1U){
                batch_mode_verdict=v.value==7U?"DISPLAY_7":"DISPLAY_MISMATCH";
                printf("B_MODE_DISPLAY,%" PRIu32 "\n",v.value);
            }else return fail("B_MODE_WIDTH");
            break;
        }
        if(!observe(&r))return false;
    }
    printf("B_ACTUAL_MODE,%s\n",batch_mode_verdict);
    /* No subsequent SDO until a receive-only SDO quarantine with
     * continuing controller HB; no late response accepted. */
    if(!wait_to(now()+350000LL))return false;
    return strcmp(batch_mode_verdict,"DISPLAY_MISMATCH")!=0||fail("B_MODE_MISMATCH");
}
/* F has one disable-only tail: no heartbeat restoration, NMT, target or
 * SYNC traffic after entering it. Feedback is recorded, not used to
 * block a disable download. This does not authorize physical motion
 * or provide a hardware stop. On transport/state ambiguity, no download. */
static bool f_terminal_snapshot(const char *phase,uint32_t expected_cache,
                                uint32_t expected_sync,bool disabled,uint32_t expected_alarm){
    uint32_t cw=0,sw=0,alarm=0,mode=0,target=0,sync=0,pwm=0,cur=0,v=0,pos=0,vel=0;
    if(!read_obj(0x6040,0,2,&cw)||!read_obj(0x6041,0,2,&sw)||
       !read_obj(0x260E,0,2,&alarm)||!read_obj(0x6060,0,1,&mode)||
       !read_obj(0x607A,0,4,&target)||!read_obj(0x261C,0,2,&sync)||
       !read_obj(0x2613,0,2,&pwm)||!read_obj(0x6078,0,2,&cur)||
       !read_obj(0x6079,0,2,&v)||!read_obj(0x6064,0,4,&pos)||
       !read_obj(0x606C,0,2,&vel))return false;
    printf("F_DISABLE_SNAPSHOT,%s,state=%02X,cw=%04" PRIX32 ",sw=%04" PRIX32
           ",alarm=%04" PRIX32 ",mode=%" PRIu32 ",cache=%08" PRIX32
           ",actual=%08" PRIX32 ",sync=%" PRIu32 ",pwm=%04" PRIX32
           ",current=%" PRIu32 ",voltage=%" PRIu32 ",velocity=%04" PRIX32 "\n",
           phase,(unsigned)state,cw,sw,alarm,mode,target,pos,sync,pwm,cur,v,vel);
    const int64_t x=s32(pos);
    if(x<pos_min)pos_min=x;
    if(x>pos_max)pos_max=x;
    return (state==(expected_alarm?4U:5U)&&alarm==expected_alarm&&mode==7U&&
            target==expected_cache&&sync==expected_sync&&
            (disabled?(cw==0U&&sw_ok(sw)&&pwm==0U):
                ((final_last_confirmed_cw==6U&&cw==6U&&sw==0x0434U)||
                 (final_last_confirmed_cw==7U&&cw==7U&&sw==0x0437U)||
                 (final_last_confirmed_cw==15U&&(cw==15U||(batch_fsm_ok&&cw==47U))&&
                  batch_marker_status(sw))))&&
            cur<=100U&&v*10U>=324U*327U&&v*10U<=396U*327U&&
            eq(0x261D,0,2,J1_APPROVED_CANDIDATE)&&eq(0x6081,0,4,0U)&&
            eq(0x60FF,0,4,0U)&&eq(0x1403,2,1,1U)&&clean())||
            fail("F_DISABLE_SNAPSHOT_MISMATCH");
}
static bool f_finish(uint32_t marker,bool marker_ok){
    const char *marker_reason=why;
    /* A confirmed partial transition may also reach the zero-only
     * disable tail. It is NOT a successful full-enable final-disable
     * qualification. Any uncertain transport, PDO or state stays blocked. */
    if((final_last_confirmed_cw!=6U&&final_last_confirmed_cw!=7U&&
        final_last_confirmed_cw!=15U)||state!=5U||changing||pdo_pending||
       !clean()||!fresh()||
       (!marker_ok&&strcmp(marker_reason,"POSITION_SPAN")&&
                    strcmp(marker_reason,"CACHE_NOT_FRESH_EQUAL")&&
                    strcmp(marker_reason,"VELOCITY")&&
                    strcmp(marker_reason,"B_TPDO3_VELOCITY")))
        return false;
    uint32_t expected_cache=sync_sent==1U?marker:cache;
    uint32_t expected_sync=sync_sent?1U:0U;
    hb_due=0;batch_hb_allowed=false;final_disable_only=true;
    printf("F_DISABLE_TAIL,marker_ok=%u,marker_reason=%s,expected_cache=%08" PRIX32
           ",expected_sync=%" PRIu32 "\n",(unsigned)marker_ok,marker_reason,expected_cache,expected_sync);
    if(!f_terminal_snapshot("OP_BEFORE",expected_cache,expected_sync,false,0U)||
       !b_write(0x6040,0,2,0U)||
       !f_terminal_snapshot("OP_AFTER",expected_cache,expected_sync,true,0U))return false;
    batch_enable_window=false;
    batch_disable_ok=batch_fsm_ok;
    final_partial_disable_ok=!batch_fsm_ok;
    printf("F_HEALTHY_DISABLE,%s\n",batch_fsm_ok?"VERIFIED_REGISTER":"PARTIAL_TRANSITION_ONLY");
    /* No NMT after the isolated tail. Observe the watchdog directly
     * from verified disabled Operational state. */
    if(!transition(4U,now()+3500000LL)||
       !f_terminal_snapshot("WATCHDOG_FINAL",expected_cache,expected_sync,true,0x20U))
        return false;
    batch_terminal_ok=true;
    printf("F_TERMINAL,VERIFIED_REGISTER,pending_target_clearance=UNVERIFIED\n");
    return marker_ok&&clean();
}
/* R01-B: one deliberately unconsumed marker across a healthy explicit
 * disable, then one SYNC in verified disabled Operational context.
 * Independent physical torque isolation must persist throughout. A
 * negative observation cannot distinguish clearing from application
 * gating. Never re-enable to force a result; no heartbeat recovery. */
/* C only: independently inhibited, logically disabled recovery.
 * Snapshot every event; never issue a nonzero controlword after disable.
 * A missing marker after the probe is NOT proof of clearance. */
static bool r01_c_checkpoint(const char *name,uint8_t expected_state,uint32_t alarm,
                             uint32_t marker,uint32_t *target,uint32_t *sync){
    if(state!=expected_state||!read_obj(0x607A,0,4,target)||
       !read_obj(0x261C,0,2,sync))return false;
    printf("R01_C,%s,state=%02X,cache=%08" PRIX32 ",sync=%" PRIu32 "\n",
           name,(unsigned)state,*target,*sync);
    if((*target!=cache&&*target!=marker)||*sync>1U)
        return fail("R01_C_UNEXPECTED_CACHE_OR_SYNC");
    return b_snapshot(name,0U,UINT32_MAX,*target,*sync,alarm)&&
        eq(0x1017,0,2,100U)&&eq(0x1016,1,4,0x007F07D0U)&&
        state==expected_state&&clean()&&fresh();
}
static bool r01_c_wait_recovery(void){
    if(!r01_recovery_session||!r01_post_disable||batch_enable_window||
       state!=4U||changing||hb_due||batch_hb_allowed)return fail("R01_C_RECOVERY_CONTEXT");
    r01_recovery_transition=true;
    next_state=0x7FU;changing=true;
    hb_tx_last=0;batch_hb_allowed=true;hb_due=now();
    const int64_t deadline=now()+1500000LL;
    bool ok=true;
    while(changing&&now()<deadline){
        if(!drain()||!fresh()||!service()){ok=false;break;}
        int64_t wake=deadline;if(hb_due&&hb_due<wake)wake=hb_due;
        if(changing&&now()<wake)(void)d2d_wait(wake);
    }
    r01_recovery_transition=false;
    return (ok&&!changing&&(state==5U||state==0x7FU)&&drain()&&fresh())||
        fail("R01_C_RECOVERY_TRANSITION");
}
/* R02 isolates replacement after the R01-C watchdog/recovery path.
 * All three digital values must differ; an unchanged cache cannot
 * demonstrate replacement. No physical motion or re-enable, no retry.
 * The opposite one-count marker is not a calibrated neutral demand. */
static bool r02_run(uint32_t stale){
    if(!r02_session||!r01_post_disable||batch_enable_window||
       state!=5U||changing||pdo_pending||r02_replace_attempted||
       s32(cache)==INT32_MIN||s32(cache)==INT32_MAX||
       !b_snapshot("R02_BEFORE_REPLACEMENT",0U,UINT32_MAX,cache,1U,0U)||
       !reserve()||!marker_feedback())return fail("R02_BASELINE");
    r02_replacement=stale==cache+1U?cache-1U:cache+1U;
    if(r02_replacement==cache||r02_replacement==stale||
       (s32(r02_replacement)-s32(cache)!=1LL&&s32(r02_replacement)-s32(cache)!=-1LL))
        return fail("R02_MARKER_DISTINCT");
    printf("R02,MARKERS,committed=%08" PRIX32 ",stale=%08" PRIX32 ",replacement=%08" PRIX32 "\n",
           cache,stale,r02_replacement);
    if(!eq(0x6040,0,2,0U)||!eq(0x260E,0,2,0U)||
       !eq(0x2613,0,2,0U)||!eq(0x261C,0,2,1U)||
       !eq(0x607A,0,4,cache)||!reserve()||!marker_feedback())return false;
    CanFrame f={0};int32_t signed_target=0;memcpy(&signed_target,&r02_replacement,4);
    if(!avatar_m_build_rpdo4(NODE,signed_target,&f))return false;
    pdo_seen=false;pdo_pending=true;r02_replace_permitted=true;
    const bool sent=b_send(&f,now()+8000LL,&rpdo_done);
    r02_replace_permitted=false;
    if(!sent)return false;
    ++rpdo_sent;
    const int64_t end=rpdo_done+8000LL;
    while(!pdo_seen&&now()<end){
        if(!drain())return false;
        if(!pdo_seen)(void)d2d_wait(end);
    }
    if(!pdo_seen||now()>=end||!drain())return fail("R02_TPDO4_MISSING");
    pdo_pending=false;
    /* A matched feedback frame is not proof of target acceptance.
     * Require unchanged readable cache, disabled CW/SW/PWM, then
     * discriminate the candidate via one guarded SYNC. */
    if(!b_snapshot("R02_WITHHELD_SYNC",0U,UINT32_MAX,cache,1U,0U)||
       !reserve()||!marker_feedback()||!eq(0x6040,0,2,0U)||
       !eq(0x260E,0,2,0U)||!eq(0x2613,0,2,0U)||
       !eq(0x607A,0,4,cache)||!reserve()||!marker_feedback())return false;
    r02_replace_verified=true;
    avatar_m_build_sync(&f);int64_t done=0;
    r01_probe_permitted=true;
    const bool probed=b_send(&f,now()+8000LL,&done);
    r01_probe_permitted=false;
    if(!probed)return false;
    ++sync_sent;
    uint32_t target=0,sync=0;
    if(!read_obj(0x607A,0,4,&target)||!read_obj(0x261C,0,2,&sync))return false;
    printf("R02,AFTER_SYNC,committed=%08" PRIX32 ",stale=%08" PRIX32
           ",replacement=%08" PRIX32 ",observed=%08" PRIX32 "\n",
           cache,stale,r02_replacement,target);
    if((target!=cache&&target!=stale&&target!=r02_replacement)||sync!=1U||
       !b_snapshot("R02_AFTER_DISABLED_SYNC",0U,UINT32_MAX,target,1U,0U))
        return fail("R02_AFTER_PROBE");
    r02_verdict=target==r02_replacement?"REPLACEMENT_APPLIED_AFTER_RECOVERY":
        target==stale?"STALE_TARGET_APPLIED":"NO_REPLACEMENT_OBSERVED";
    printf("R02,OBSERVATION,%s\n",r02_verdict);
    hb_due=0;batch_hb_allowed=false;final_disable_only=true;
    if(!transition(4U,now()+3500000LL)||
       !f_terminal_snapshot("R02_WATCHDOG_FINAL",target,1U,true,0x20U))return false;
    r01_terminal_ok=batch_terminal_ok=true;
    return clean();
}
static bool r01_c_run(uint32_t marker){
    uint32_t target=0,sync=0;
    if(!r01_recovery_session||!r01_post_disable||batch_enable_window||
       !r01_c_checkpoint("C_BEFORE_TIMEOUT",5U,0U,marker,&target,&sync)||
       target!=cache||sync!=1U)return fail("R01_C_BASELINE");
    hb_due=0;batch_hb_allowed=false;
    if(!transition(4U,now()+3500000LL)||
       !r01_c_checkpoint("C_WATCHDOG",4U,0x20U,marker,&target,&sync))return false;
    if(target==marker){
        r01_recovery_verdict="MARKER_APPLIED_BY_WATCHDOG_CHECKPOINT";
        r01_terminal_ok=batch_terminal_ok=true;
        return clean();
    }
    /* One bounded, explicit recovery trial. Exact disabled/alarm
     * snapshot above is mandatory, physical isolation never released.
     * Reset only the diagnostic heartbeat timing reference. */
    if(!r01_c_wait_recovery())return false;
    const uint8_t recovered_state=state;
    if(!r01_c_checkpoint("C_HEARTBEAT_RESTORED",recovered_state,0U,marker,&target,&sync))return false;
    if(target==marker)r01_recovery_verdict="MARKER_APPLIED_BY_HEARTBEAT_RECOVERY_CHECKPOINT";
    else if(sync!=1U)r01_recovery_verdict="SYNC_CHANGED_CLEARANCE_UNPROVEN";
    else{
        /* PREOP gates PDOs. One addressed NMT Start, no CW writes,
         * then verify disabled Operational before a single SYNC probe. */
        if(recovered_state==0x7FU){
            r01_restart_permitted=true;
            const bool started=b_nmt(CANOPEN_NMT_START,5U);
            r01_restart_permitted=false;
            if(!started)return false;
        }else{
            printf("R01_C,NMT_START_SKIPPED,already_operational=1\n");
        }
        if(!r01_c_checkpoint("C_OPERATIONAL_DISABLED",5U,0U,marker,&target,&sync))
            return false;
        if(target==marker)r01_recovery_verdict=recovered_state==0x7FU?
            "MARKER_APPLIED_BY_NMT_START_CHECKPOINT":"MARKER_APPLIED_BY_OPERATIONAL_CHECKPOINT";
        else if(sync!=1U)r01_recovery_verdict="SYNC_CHANGED_CLEARANCE_UNPROVEN";
        else{
            if(r02_session)return r02_run(marker);
            if(!reserve()||!marker_feedback()||!eq(0x6040,0,2,0U)||
               !eq(0x260E,0,2,0U)||!eq(0x607A,0,4,cache))return false;
            CanFrame f={0};avatar_m_build_sync(&f);int64_t done=0;
            r01_probe_permitted=true;
            const bool sent=b_send(&f,now()+8000LL,&done);
            r01_probe_permitted=false;
            if(!sent)return false;
            ++sync_sent;
            if(!r01_c_checkpoint("C_AFTER_DISABLED_SYNC",5U,0U,marker,&target,&sync))return false;
            r01_recovery_verdict=target==marker?"RETAINED_AND_APPLIED_AFTER_RECOVERY":
                "NOT_APPLIED_CLEARANCE_UNPROVEN";
        }
    }
    printf("R01_C,OBSERVATION,%s\n",r01_recovery_verdict);
    hb_due=0;batch_hb_allowed=false;final_disable_only=true;
    if(!transition(4U,now()+3500000LL)||
       !f_terminal_snapshot("C_WATCHDOG_FINAL",target,sync,true,0x20U))return false;
    r01_terminal_ok=batch_terminal_ok=true;
    return clean();
}
/* D: isolate 261C=0 while logically disabled and independently
 * physically torque isolated. No watchdog recovery, NMT reset, new
 * RPDO or nonzero CW after disable. A negative probe cannot distinguish
 * a discarded marker from a marker gated by synchronization state. */
static bool r01_d_run(uint32_t marker){
    uint32_t target=0U,sync=0U;
    if(!r01_sync_off_session||!r01_post_disable||batch_enable_window||
       state!=5U||changing||!b_snapshot("D_BEFORE_SYNC_OFF",0U,UINT32_MAX,cache,1U,0U)||
       !marker_feedback())return fail("R01_D_BASELINE");
    r01_sync_off_permitted=true;
    const bool wrote=b_write(0x261C,0,2,0U);
    r01_sync_off_permitted=false;
    if(!wrote||!r01_sync_off_attempted)return false;
    r01_sync_off_verified=true;
    if(!read_obj(0x607A,0,4,&target)||!read_obj(0x261C,0,2,&sync)||
       (target!=cache&&target!=marker)||sync!=0U||
       !b_snapshot("D_AFTER_SYNC_OFF",0U,UINT32_MAX,target,0U,0U))
        return fail("R01_D_AFTER_WRITE");
    printf("R01_D,AFTER_SYNC_OFF,cache=%08" PRIX32 ",sync=%" PRIu32 "\n",target,sync);
    if(target==marker){
        r01_sync_off_verdict="MARKER_APPLIED_BY_SYNC_OFF_CHECKPOINT";
    }else{
        if(!reserve()||!marker_feedback()||!eq(0x6040,0,2,0U)||
           !eq(0x260E,0,2,0U)||!eq(0x2613,0,2,0U)||
           !eq(0x261C,0,2,0U)||!eq(0x607A,0,4,cache))return false;
        CanFrame f={0};avatar_m_build_sync(&f);int64_t done=0;
        r01_probe_permitted=true;
        const bool sent=b_send(&f,now()+8000LL,&done);
        r01_probe_permitted=false;
        if(!sent)return false;
        ++sync_sent;
        if(!read_obj(0x607A,0,4,&target)||!read_obj(0x261C,0,2,&sync)||
           (target!=cache&&target!=marker)||sync>1U||
           !b_snapshot("D_AFTER_DISABLED_SYNC",0U,UINT32_MAX,target,sync,0U))
            return fail("R01_D_AFTER_PROBE");
        printf("R01_D,AFTER_DISABLED_SYNC,cache=%08" PRIX32 ",old=%08" PRIX32
               ",marker=%08" PRIX32 ",sync=%" PRIu32 "\n",target,cache,marker,sync);
        r01_sync_off_verdict=target==marker?"RETAINED_AND_APPLIED_AFTER_SYNC_OFF":
            "NOT_APPLIED_CLEARANCE_UNPROVEN";
    }
    printf("R01_D,OBSERVATION,%s\n",r01_sync_off_verdict);
    hb_due=0;batch_hb_allowed=false;final_disable_only=true;
    if(!transition(4U,now()+3500000LL)||
       !f_terminal_snapshot("D_WATCHDOG_FINAL",target,sync,true,0x20U))return false;
    r01_terminal_ok=batch_terminal_ok=true;
    return clean();
}
/* E/F: one addressed communication/application reset after a verified disabled
 * pending-marker baseline. No automatic reconfiguration. Read-only
 * reset audit even when reset restores a different saved profile. A
 * single disabled probe is conditional on the exact retained profile.
 * No physical motion; independent hardware torque isolation persists. */
static bool r01_reset_run(uint32_t marker){
    if(!r01_reset_session||!r01_post_disable||batch_enable_window||
       state!=5U||changing||!b_snapshot(r01_app_reset_session?"F_BEFORE_RESET":"E_BEFORE_RESET",0U,UINT32_MAX,cache,1U,0U)||
       !marker_feedback()||!reserve())return fail(r01_app_reset_session?"R01_F_BASELINE":"R01_E_BASELINE");
    CanFrame f={0};int64_t done=0;
    if(!canopen_nmt_build(r01_app_reset_session?CANOPEN_NMT_RESET_APPLICATION:CANOPEN_NMT_RESET_COMMUNICATION,NODE,&f))return false;
    hb_due=0;batch_hb_allowed=false;
    r01_reset_permitted=true;r01_reset_window=true;
    const bool sent=b_send(&f,now()+8000LL,&done);
    r01_reset_permitted=false;
    if(!sent)return false;
    const int64_t deadline=now()+3500000LL;
    while(!r01_reset_preop&&now()<deadline){
        if(!drain())return false;
        if(!r01_reset_preop)(void)d2d_wait(deadline);
    }
    r01_reset_window=false;
    if(!r01_reset_boot||!r01_reset_preop||state!=0x7FU||!clean())
        return fail(r01_app_reset_session?"R01_F_BOOT_PREOP":"R01_E_BOOT_PREOP");
    /* Discovery permits the known cold heartbeat period only for
     * this read-only audit. No heartbeat or NMT until profile verified. */
    batch_hb_limit=1500000LL;
    static const struct {uint16_t idx;uint8_t sub,width;} fields[]={
        {0x1017,0,2},{0x1016,1,4},{0x1403,2,1},{0x6040,0,2},{0x6041,0,2},
        {0x260E,0,2},{0x6060,0,1},{0x261C,0,2},{0x607A,0,4},{0x2613,0,2},
        {0x6064,0,4},{0x606C,0,2},{0x261D,0,2},{0x6081,0,4},{0x60FF,0,4},
        {0x6078,0,2},{0x6079,0,2}
    };
    uint32_t v[sizeof fields/sizeof fields[0]]={0};
    for(unsigned i=0;i<sizeof fields/sizeof fields[0];++i){
        if(!read_obj(fields[i].idx,fields[i].sub,fields[i].width,&v[i]))return false;
        printf("%s,POST_RESET,%04X,%u,value=%08" PRIX32 "\n",
               r01_reset_tag(),(unsigned)fields[i].idx,(unsigned)fields[i].sub,v[i]);
        if(i==0U){
            if(v[i]!=100U&&v[i]!=1000U)return fail(r01_app_reset_session?"R01_F_HB_PERIOD":"R01_E_HB_PERIOD");
            batch_hb_limit=v[i]==100U?300000LL:1500000LL;
        }
    }
    if(state!=0x7FU||!fresh()||!clean())return fail(r01_app_reset_session?"R01_F_AUDIT_STATE":"R01_E_AUDIT_STATE");
    const bool profile=v[0]==100U&&v[1]==0x007F07D0U&&v[2]==1U&&
        v[3]==0U&&sw_ok(v[4])&&v[5]==0U&&v[6]==7U&&v[7]<=1U&&
        v[8]==cache&&v[9]==0U&&
        (v[11]==0U||v[11]==1U||v[11]==65535U)&&
        v[12]==J1_APPROVED_CANDIDATE&&v[13]==0U&&v[14]==0U&&
        v[15]<=100U&&v[16]*10U>=324U*327U&&v[16]*10U<=396U*327U;
    if(v[8]==marker){
        r01_reset_verdict="MARKER_PRESENT_AFTER_RESET";
    }else if(!profile){
        r01_reset_verdict="PROFILE_OR_STATE_CHANGED_CLEARANCE_UNPROVEN";
    }else{
        /* Confirm all PDO mappings, fixed reference, and disabled state
         * before the single permitted Start and probe. No downloads. */
        if(!near_pos(v[10])||!b_map()||!equal_fresh_position()||
           !eq(0x6040,0,2,0U)||!eq(0x260E,0,2,0U)||
           !eq(0x607A,0,4,cache))return false;
        r01_reset_profile_ok=true;
        hb_tx_last=0;batch_hb_allowed=true;hb_due=now();
        if(!wait_to(now()+250000LL)||
           !b_snapshot(r01_app_reset_session?"F_PREOP_VERIFIED":"E_PREOP_VERIFIED",0U,UINT32_MAX,cache,v[7],0U))return false;
        r01_restart_permitted=true;
        const bool started=b_nmt(CANOPEN_NMT_START,5U);
        r01_restart_permitted=false;
        if(!started)return false;
        uint32_t target=0,sync=0;
        if(!read_obj(0x607A,0,4,&target)||!read_obj(0x261C,0,2,&sync)||
           (target!=cache&&target!=marker)||sync>1U||
           !b_snapshot(r01_app_reset_session?"F_OPERATIONAL_DISABLED":"E_OPERATIONAL_DISABLED",0U,UINT32_MAX,target,sync,0U))return false;
        if(target==marker)r01_reset_verdict="MARKER_PRESENT_AFTER_START";
        else{
            if(!reserve()||!marker_feedback()||!eq(0x6040,0,2,0U)||
               !eq(0x260E,0,2,0U)||!eq(0x2613,0,2,0U)||
               !eq(0x607A,0,4,cache))return false;
            avatar_m_build_sync(&f);
            r01_probe_permitted=true;
            const bool probed=b_send(&f,now()+8000LL,&done);
            r01_probe_permitted=false;
            if(!probed)return false;
            ++sync_sent;
            if(!read_obj(0x607A,0,4,&target)||!read_obj(0x261C,0,2,&sync)||
               (target!=cache&&target!=marker)||sync>1U||
               !b_snapshot(r01_app_reset_session?"F_AFTER_DISABLED_SYNC":"E_AFTER_DISABLED_SYNC",0U,UINT32_MAX,target,sync,0U))return false;
            r01_reset_verdict=target==marker?(r01_app_reset_session?"RETAINED_AND_APPLIED_AFTER_APP_RESET":"RETAINED_AND_APPLIED_AFTER_COMM_RESET"):
                "NOT_APPLIED_CLEARANCE_UNPROVEN";
        }
        hb_due=0;batch_hb_allowed=false;final_disable_only=true;
        if(!transition(4U,now()+3500000LL)||
           !f_terminal_snapshot(r01_app_reset_session?"F_WATCHDOG_FINAL":"E_WATCHDOG_FINAL",target,sync,true,0x20U))return false;
        r01_terminal_ok=batch_terminal_ok=true;
    }
    printf("%s,OBSERVATION,%s,reset=%u,boot=%u,preop=%u,profile=%u\n",
           r01_reset_tag(),r01_reset_verdict,(unsigned)r01_reset_attempted,(unsigned)r01_reset_boot,
           (unsigned)r01_reset_preop,(unsigned)r01_reset_profile_ok);
    return clean();
}
static bool r01_disable_run(uint32_t marker){
    if(!r01_disable_session||!batch_fsm_ok||!batch_enable_window||
       !b_marker(cache,marker,0U)||!b_marker(marker,cache,1U))return false;
    r01_control_ok=true;batch_sync_ok=true;
    printf("R01_A,VERIFIED_REGISTER,positive_control=1,cache=%08" PRIX32 "\n",cache);
    if(!b_stage_marker(cache,marker,1U))return false;
    printf("R01_B,STAGED,old=%08" PRIX32 ",marker=%08" PRIX32 ",sync_withheld=1\n",cache,marker);
    /* A confirmed zero-controlword write is the only event between
     * this withheld marker and the disabled-state observation. */
    if(!b_write(0x6040,0,2,0U))return false;
    r01_post_disable=true;batch_enable_window=false;
    uint32_t observed=0;
    if(!read_obj(0x607A,0,4,&observed))return false;
    printf("R01_B,AFTER_DISABLE,cache=%08" PRIX32 "\n",observed);
    if(observed!=cache&&observed!=marker)return fail("R01_UNEXPECTED_CACHE");
    if(!f_terminal_snapshot("R01_DISABLED",observed,1U,true,0U))return false;
    batch_disable_ok=true;
    if(r01_recovery_session&&observed==cache)return r01_c_run(marker);
    if(r01_sync_off_session&&observed==cache)return r01_d_run(marker);
    if(r01_reset_session&&observed==cache)return r01_reset_run(marker);
    if(observed==marker){
        if(r01_recovery_session)r01_recovery_verdict="CONFOUNDED_MARKER_APPLIED_DURING_DISABLE";
        if(r01_sync_off_session)r01_sync_off_verdict="CONFOUNDED_MARKER_APPLIED_DURING_DISABLE";
        if(r01_reset_session)r01_reset_verdict="CONFOUNDED_MARKER_APPLIED_DURING_DISABLE";
        r01_disable_verdict="MARKER_APPLIED_DURING_DISABLE";
    }else{
        /* One explicitly selected inhibited probe, no new RPDO and
         * no enable transition. Keep the existing reference checks. */
        if(!reserve()||!marker_feedback()||
           !b_snapshot("R01_BEFORE_DISABLED_SYNC",0U,UINT32_MAX,cache,1U,0U)||
           !reserve()||!marker_feedback()||!eq(0x6040,0,2,0U))return false;
        CanFrame f={0};avatar_m_build_sync(&f);int64_t done=0;
        r01_probe_permitted=true;
        const bool sent=b_send(&f,now()+8000LL,&done);
        r01_probe_permitted=false;
        if(!sent)return false;
        ++sync_sent;
        if(!read_obj(0x607A,0,4,&observed))return false;
        printf("R01_B,AFTER_DISABLED_SYNC,cache=%08" PRIX32 ",old=%08" PRIX32 ",marker=%08" PRIX32 "\n",observed,cache,marker);
        if(observed!=cache&&observed!=marker)return fail("R01_UNEXPECTED_CACHE");
        if(!f_terminal_snapshot("R01_AFTER_DISABLED_SYNC",observed,1U,true,0U))return false;
        r01_disable_verdict=observed==marker?"RETAINED_AND_APPLIED":"NOT_APPLIED_CLEARANCE_UNPROVEN";
    }
    printf("R01_B,OBSERVATION,%s\n",r01_disable_verdict);
    /* End without further demand, SYNC, recovery or reset. The final
     * observed cache may be the marker; no restoration is attempted. */
    hb_due=0;batch_hb_allowed=false;final_disable_only=true;
    if(!transition(4U,now()+3500000LL)||
       !f_terminal_snapshot("R01_WATCHDOG_FINAL",observed,1U,true,0x20U))return false;
    r01_terminal_ok=true;batch_terminal_ok=true;
    return clean();
}
static bool b_run(void){
    if(!b_prepare())return false;
    if(final_batch){
        batch_mode_verdict=r01_disable_session?"6060_VENDOR_CONFIRMED_REPORTED":"UNAVAILABLE_PREVIOUSLY_OBSERVED";
        printf("B_ACTUAL_MODE,%s\n",batch_mode_verdict);
    }else{
        if(!b_mode_probe()||
           !b_snapshot("OP_DISABLED_POST_MODE",0U,UINT32_MAX,cache,0U,0U))return false;
    }
    /* Logical state characterization: no physical movement authorized.
     * These expected pairs are candidate J2-derived observations;
     * mismatch is a result, never a forced state adaptation. */
    if(!b_write(0x6040,0,2,6U))return false;
    if(final_batch)final_last_confirmed_cw=6U;
    if(!b_snapshot("CW0006",6U,0x0434U,cache,0U,0U))
        return final_batch?f_finish(cache,false):false;
    batch_enable_window=true;
    if(!b_write(0x6040,0,2,7U))return final_batch?f_finish(cache,false):false;
    if(final_batch)final_last_confirmed_cw=7U;
    if(!b_snapshot("CW0007",7U,0x0437U,cache,0U,0U))
        return final_batch?f_finish(cache,false):false;
    if(!b_write(0x6040,0,2,15U))return final_batch?f_finish(cache,false):false;
    if(final_batch)final_last_confirmed_cw=15U;
    if(!b_snapshot("CW000F",15U,0x0437U,cache,0U,0U))
        return final_batch?f_finish(cache,false):false;
    batch_fsm_ok=true;
    uint32_t marker=s32(cache)==INT32_MAX?cache-1U:cache+1U;
    if(r01_disable_session){
        const bool observed=r01_disable_run(marker);
        /* R01 uses the same reviewed disable-only tail as F if a
         * feedback guard stops the test BEFORE any target or SYNC TX.
         * Do not restore heartbeat or attempt a probe after failure.
         * In particular, no cleanup path is inferred for ambiguous
         * RPDO submission, pending demand or a failed disable write. */
        if(!observed&&!rpdo_sent&&!sync_sent&&!pdo_pending&&
           !r01_post_disable&&!final_disable_only&&
           (!strcmp(why,"CACHE_NOT_FRESH_EQUAL")||
            !strcmp(why,"POSITION_SPAN")||
            !strcmp(why,"VELOCITY")||
            !strcmp(why,"B_TPDO3_VELOCITY"))){
            printf("R01_ABORT_CLEANUP,PRE_MARKER_FEEDBACK_REJECTION\n");
            (void)f_finish(marker,false);
            r01_terminal_ok=batch_terminal_ok;
        }
        return observed;
    }
    const bool markers_ok=b_marker(cache,marker,0U)&&b_marker(marker,cache,1U);
    batch_sync_ok=markers_ok;
    if(final_batch)return f_finish(marker,markers_ok);
    if(!markers_ok)return false;
    if(!b_write(0x6040,0,2,0U)||!b_snapshot("OP_DISABLE",0U,UINT32_MAX,cache,1U,0U))return false;
    batch_enable_window=false;batch_disable_ok=true;
    if(!b_nmt(CANOPEN_NMT_PRE_OPERATIONAL,0x7FU)||
       !b_snapshot("PREOP_FINAL",0U,UINT32_MAX,cache,UINT32_MAX,0U))return false;
    hb_due=0;batch_hb_allowed=false;
    if(!transition(4U,now()+3500000LL)||
       !b_snapshot("WATCHDOG_FINAL",0U,UINT32_MAX,cache,UINT32_MAX,0x20U))return false;
    batch_terminal_ok=true;
    return clean();
}

void app_main(void){
    printf("DCAN02 J1/node1: inhibited register characterization. C: single current-limit candidate download. D: single alarm-state disable download. G: first-SYNC, no SDO downloads. B: separate logical enable and one-count cache-marker qualification.\n");
    printf("r = read-only current-limit diagnostic. a = passive state observation + read-only terminal audit (17 uploads including 1017). C = set 261D 7003 to 3503, verify only; operator-approved candidate. D = alarm-state CW002F to CW0000, readback only. G = guarded first-SYNC test. Maintain independent hardware torque inhibition with CAN logic powered, secured unloaded fixture, rated supply, independent cutoff, sole controller. Cutoff alone or CW0000 is insufficient. B = cold-start or verified disabled PRE-OP resume batch: explicitly authorizes logical enable and changed cache while independently physically torque-inhibited; NO physical motion. T = terminal-only disable after interrupted first SYNC, exact alarm/marker context, no recovery. F = targeted remaining register checks (two one-count markers, restore, isolated final disable; no 6061). Same independent hardware inhibition required. R = R01-A/B positive control and one pending-marker disable observation, one disabled-state SYNC probe, no re-enable or recovery. Independent physical torque inhibition with CAN logic powered is mandatory throughout R; no physical motion. H = R01-C isolated watchdog/heartbeat recovery with disabled register checks, one addressed NMT Start and one disabled-state SYNC only if qualified; continuous independent hardware torque isolation mandatory, no physical movement or re-enable. Y = R01-D isolated 261C zero write and one disabled-state SYNC observation, no recovery or re-enable; independent physical torque inhibition mandatory. E = R01-E isolated addressed communication reset with post-reset read-only audit; probe only if exact disabled profile retained. Continuous independent physical torque inhibition mandatory, no re-enable or configuration restoration. X = R01-F isolated addressed application reset with post-reset read-only audit; probe only if exact disabled profile retained. Continuous independent physical torque inhibition mandatory, no re-enable or configuration restoration. Z = R02 pending-target replacement after watchdog recovery, one distinct one-count replacement and one disabled-state SYNC, no re-enable or physical motion; continuous independent hardware torque isolation mandatory. Enter a, r, C, D, G, B, T, F, R, H, Y, E, X or Z then Enter; otherwise cancel.\n");
    if(TEST_JOINT!=1U||NODE!=1U){printf("DCAN02_END,BLOCKED,reason=JOINT\n");return;}
    fflush(stdout);
    unsigned n=0;int first=0;
    for(;;){int c=getchar();if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){if(n)break;continue;}if(!n)first=c;if(n<2U)++n;}
    if(n!=1U||(first!='G'&&first!='r'&&first!='a'&&first!='C'&&first!='D'&&first!='B'&&first!='T'&&first!='F'&&first!='R'&&first!='H'&&first!='Y'&&first!='E'&&first!='X'&&first!='Z')){printf("DCAN02_END,CANCELLED\n");return;}
    if(!d2d_bus_init()){printf("DCAN02_END,BLOCKED,reason=BUS_INIT\n");return;}
    r02_session=first=='Z';
    r01_recovery_session=first=='H'||r02_session;
    r01_sync_off_session=first=='Y';
    r01_app_reset_session=first=='X';
    r01_reset_session=first=='E'||r01_app_reset_session;
    r01_disable_session=first=='R'||r01_recovery_session||r01_sync_off_session||r01_reset_session;
    final_batch=first=='F'||r01_disable_session;
    batch_session=first=='B'||final_batch;
    session_end=now()+(batch_session?45000000LL:18000000LL);
    read_only_session=first=='r'||first=='a';
    terminal_only_session=first=='T';
    disable_only_session=first=='D'||terminal_only_session;
    audit_session=first=='a'||disable_only_session||batch_session;
    protection_only_session=first=='C';
    uint32_t limit=0;
    bool ok=batch_session?b_run():disable_only_session?alarm_disable():first=='C'?configure_protection():first=='a'?manual_audit():first=='r'?(entry_heartbeat()&&current_limit_read(&limit)):run_batch();
    hb_due=0;
    D2dBusInfo bus={0};bool info=d2d_info(&bus),quiet=d2d_bus_quiet();
    if(!info||!quiet||bus.tec||bus.rec||bus.errors||bus.drops||bus.state!=0||!d2d_transport_ok()||!d2d_no_error_events())ok=fail("TERMINAL_TRANSPORT");
    d2d_print_errors();
    if(batch_session){
        print_audit_rx();
        printf("B_VERDICT,configuration=%u,healthy_disable=%u,logical_enable=%u,sync_cache=%u,actual_mode=%s,final_disable=%u,terminal=%u\n",
            (unsigned)batch_config_ok,(unsigned)batch_c07_ok,(unsigned)batch_fsm_ok,(unsigned)batch_sync_ok,
            batch_mode_verdict,(unsigned)batch_disable_ok,(unsigned)batch_terminal_ok);
        printf("DCAN02_BATCH_END,%s,markers=%u,rpdo=%u,sync=%u,hb=%u,span=%" PRId64 ",tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,reason=%s\n",
            ok?(r02_session?"COMPLETE_R02_OBSERVATION":r01_reset_session?(r01_app_reset_session?"COMPLETE_R01_F_OBSERVATION":"COMPLETE_R01_E_OBSERVATION"):r01_sync_off_session?"COMPLETE_R01_D_OBSERVATION":r01_recovery_session?"COMPLETE_R01_C_OBSERVATION":r01_disable_session?"COMPLETE_R01_AB_OBSERVATION":"COMPLETE_REGISTER_CAMPAIGN"):"STOPPED",batch_markers,rpdo_sent,sync_sent,hb_sent,pos_max-pos_min,
            (unsigned)bus.tec,(unsigned)bus.rec,(unsigned)bus.errors,(unsigned)bus.drops,(unsigned)quiet,why);
        if(r01_disable_session){
            if(r02_session)printf("R02_RESULT,verdict=%s,replace_attempted=%u,replace_verified=%u,probe=%u,terminal=%u,transport=%s\n",r02_verdict,(unsigned)r02_replace_attempted,(unsigned)r02_replace_verified,(unsigned)r01_probe_attempted,(unsigned)r01_terminal_ok,ok?"CLEAN":"INCOMPLETE");
            printf("R01_RESULT,A=%s,B=%s,probe_attempted=%u,terminal=%u,transport=%s,C=%s,D=%s,E=%s,F=%s\n",
                r01_control_ok?"VERIFIED_REGISTER":"NOT_RUN",r01_disable_verdict,(unsigned)r01_probe_attempted,(unsigned)r01_terminal_ok,ok?"CLEAN":"INCOMPLETE",r01_recovery_verdict,r01_sync_off_verdict,r01_app_reset_session?"NOT_RUN":r01_reset_verdict,r01_app_reset_session?r01_reset_verdict:"NOT_RUN");
        }else if(final_batch)printf("F_RESULT,sync_restore=%u,healthy_disable=%u,terminal=%u,disable_attempted=%u,partial_disable=%u\n",(unsigned)batch_sync_ok,(unsigned)batch_disable_ok,(unsigned)batch_terminal_ok,(unsigned)final_disable_tx_attempted,(unsigned)final_partial_disable_ok);
        printf("Maintain independent hardware inhibition and independently establish safe condition. No further commands, automatic recovery, or physical motion qualification.\n");return;
    }
    if(disable_only_session){
        print_audit_rx();
        if(terminal_only_session)printf("DCAN02_TERMINAL_SYNC,before=%" PRIu32 ",after=%" PRIu32 "\n",terminal_sync_before,terminal_sync_after);
        printf("DCAN02_DISABLE_END,%s,attempted=%u,acked=%u,cw=%04" PRIX32 ",sw=%04" PRIX32 ",hb_sent=%u,rpdo=%u,sync=%u,tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,reason=%s\n",
            ok?"COMPLETE_REGISTER_ONLY":"STOPPED",(unsigned)disable_attempted,
            (unsigned)disable_acked,disable_readback,disable_sw,hb_sent,rpdo_sent,sync_sent,
            (unsigned)bus.tec,(unsigned)bus.rec,(unsigned)bus.errors,(unsigned)bus.drops,(unsigned)quiet,why);
        printf("Maintain independent inhibition. No recovery, SYNC, NMT, target, save or further control commands. No physical stop proof.\n");return;
    }
    if(first=='C'){
        printf("DCAN02_PROTECTION_END,%s,old=%" PRIu32 ",readback=%" PRIu32 ",attempted=%u,acked=%u,hb_sent=%u,rpdo=%u,sync=%u,tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,reason=%s\n",
            ok?"COMPLETE_REGISTER_ONLY":"STOPPED",protection_before,protection_after,
            (unsigned)protection_attempted,(unsigned)protection_acked,hb_sent,rpdo_sent,sync_sent,
            (unsigned)bus.tec,(unsigned)bus.rec,(unsigned)bus.errors,(unsigned)bus.drops,(unsigned)quiet,why);
        printf("No save, reset, heartbeat restoration, NMT, PDO or SYNC. Maintain independent inhibition. No automatic continuation or rollback.\n");return;
    }
    if(first=='a'){
        print_audit_rx();
        printf("DCAN02_AUDIT_END,%s,reads=%u,expected=17,hb_sent=%u,rpdo=%u,sync=%u,tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,reason=%s\n",
            ok?"COMPLETE_READ_ONLY":"STOPPED",audit_reads,hb_sent,rpdo_sent,sync_sent,
            (unsigned)bus.tec,(unsigned)bus.rec,(unsigned)bus.errors,(unsigned)bus.drops,(unsigned)quiet,why);
        printf("No heartbeat restoration, downloads, NMT, RPDO or SYNC. Readback is not proof of physical torque or active mode.\n");return;
    }
    if(first=='r'){
        printf("DCAN02_LIMIT_END,%s,raw=%" PRIu32 ",within_candidate=%u,tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,reason=%s\n",ok?"COMPLETE_READ_ONLY":"STOPPED",limit,(unsigned)(ok&&limit>=10U&&limit<=3509U),(unsigned)bus.tec,(unsigned)bus.rec,(unsigned)bus.errors,(unsigned)bus.drops,(unsigned)quiet,why);
        printf("No heartbeat restoration, writes, NMT, RPDO or SYNC. Maintain independent inhibition.\n");return;
    }
    printf("DCAN02_END,%s,hb_sent=%u,hb_gap_us=%" PRId64 ",rpdo=%u,sync=%u,span=%" PRId64 ",tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,reason=%s\n",
        ok?"COMPLETE_REGISTER_ONLY":"STOPPED",hb_sent,hb_gap,rpdo_sent,sync_sent,pos_max-pos_min,
        (unsigned)bus.tec,(unsigned)bus.rec,(unsigned)bus.errors,(unsigned)bus.drops,(unsigned)quiet,why);
    printf("P04_ACTUAL_MODE,BLOCKED; C07_HEALTHY_DISABLE_TRANSITION,NOT_RUN; P05_OBSERVATION,%s\n",ok?"COMPLETE":"INCOMPLETE");
    printf("No further CAN commands or automatic recovery. Maintain independent hardware inhibition; verify terminal condition independently. No physical motion qualification.\n");
}
