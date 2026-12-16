/* AVATAR synchronous regression transport; no ESP-IDF, SDO or host UI. */
#include "motion_stream.h"
#include "avatar_m_pdo.h"
#include <stddef.h>

static int64_t gap(int32_t a,int32_t b)
{
    int64_t d=(int64_t)a-b; return d<0?-d:d;
}
static void maximum(int64_t *v,int64_t n) { if(n>*v)*v=n; }
void motion_stream_begin(MotionStream *s,int32_t ref,int64_t now)
{
    *s=(MotionStream){.reference=ref,.last_target=ref,.actual=ref,
        .min_position=ref,.max_position=ref,.release=now+MOTION_CYCLE_US};
}
static const char *drain(MotionStream *s,const MotionStreamIo *io)
{
    for(unsigned i=0;i<64;++i) {
        CanFrame f={0}; int64_t t=0;
        CanBackendResult rc=io->receive(&f,&t);
        if(rc==CAN_BACKEND_WOULD_BLOCK) return io->guard(io->context);
        if(rc!=CAN_BACKEND_OK) return "MOTION_RX";
        const char *e=io->observe(io->context,&f,t);
        if(e) return e;
        if(f.id==0x480U+io->node) {
            AvatarMFeedback fb;
            if(!s->pending || s->seen || t<=s->rpdo_done ||
                !avatar_m_parse_tpdo4(io->node,&f,&fb)) return "MOTION_TPDO_CORRELATION";
            if(fb.statusword!=0x0037 && fb.statusword!=0x0437)
                return "MOTION_TPDO_STATUS";
            if(gap(fb.actual_position,s->reference)>24576) return "MOTION_TRAVEL";
            s->actual=fb.actual_position; s->statusword=fb.statusword;
            s->reply_us=t; s->seen=true;
        }
    }
    return "MOTION_RX_BACKLOG";
}
const char *motion_stream_cycle(MotionStream *s,const MotionStreamIo *io,const MotionProfile *p)
{
    if(!s || !io || !motion_profile_valid(p) || s->pending ||
        s->cycles>=motion_profile_total_cycles(p)) return "MOTION_STREAM_STATE";
    const int64_t release=s->release, slot=release+1400, end=release+MOTION_CYCLE_US;
    if(!motion_wait_release(io->now_us,io->wait_until,release,&s->release_timing))
        return "MOTION_TIMER";
    int64_t late=io->now_us()-release;
    maximum(&s->max_release,late);
    if(late>250) return "MOTION_RELEASE_DEADLINE";
    const char *e=drain(s,io);
    if(e) return e;
    if((e=io->heartbeat(io->context,slot))) return e;
    if((e=io->guard(io->context))) return e;
    int32_t target=s->reference+motion_profile_offset(p,s->cycles);
    CanFrame f={0};
    if(!avatar_m_build_rpdo4(io->node,target,&f)) return "MOTION_RPDO_BUILD";
    if(io->now_us()>=slot) return "MOTION_STAGE_DEADLINE";
    // A target may be retained even if its transmission result is uncertain.
    s->pending=true; s->seen=false;
    if(io->send(&f,slot,&s->rpdo_done)!=CAN_BACKEND_OK) return "MOTION_RPDO_TX";
    ++s->rpdo_count;
    do {
        if((e=drain(s,io))) return e;
        if(s->seen) break;
    } while(io->now_us()<slot);
    if(!s->seen || io->now_us()>=slot) return "MOTION_TPDO_TIMEOUT";
    maximum(&s->max_reply,s->reply_us-s->rpdo_done);
    int64_t error=gap(s->actual,s->last_target);
    maximum(&s->peak_error,error);
    if(error>2048) return "MOTION_TRACKING_LIMIT";
    if(s->actual<s->min_position) s->min_position=s->actual;
    if(s->actual>s->max_position) s->max_position=s->actual;
    uint32_t k=s->cycles%motion_profile_block_cycles(p);
    if((k<p->hold_ms/2 || k>=motion_profile_block_cycles(p)-100) &&
        gap(s->actual,s->reference)>32) return "MOTION_HOLD_POSITION";
    if(!io->wait_until(slot-250)) return "MOTION_TIMER";
    if((e=drain(s,io))) return e;
    while(io->now_us()<slot) {}
    if((e=io->guard(io->context))) return e;
    late=io->now_us()-slot;
    maximum(&s->max_slot_late,late);
    if(late>100 || io->now_us()-s->reply_us>=MOTION_CYCLE_US) return "MOTION_SYNC_SLOT";
    avatar_m_build_sync(&f);
    int64_t done=0;
    if(io->send(&f,end,&done)!=CAN_BACKEND_OK) return "MOTION_SYNC_TX";
    ++s->sync_count;
    s->pending=false; s->seen=false;
    if(s->last_sync) {
        int64_t d=done-s->last_sync-MOTION_CYCLE_US;
        maximum(&s->max_interval_error,d<0?-d:d);
    }
    s->last_sync=done; s->last_target=target;
    ++s->cycles; s->release+=MOTION_CYCLE_US;
    int64_t finished=io->now_us();
    maximum(&s->max_cycle_us,finished-release);
    if(finished>=end) return "MOTION_CYCLE_DEADLINE";
    if(s->cycles==motion_profile_total_cycles(p) &&
        (s->min_position>s->reference-(int32_t)p->amplitude+2048 ||
         s->max_position<s->reference+(int32_t)p->amplitude-2048))
        return "MOTION_TRAJECTORY_EVIDENCE";
    return NULL;
}
