/* Common AVATAR register qualification and recovery policy.
 * Platform-neutral, no direct CAN ownership or motion command construction. */
#include "motor_lifecycle.h"
#include "motor_supply_profile.h"
#include <stddef.h>
#include <string.h>

bool motor_lifecycle_idle_velocity(uint32_t v)
{
    return v==0 || v==1 || v==0xffff;
}
bool motor_lifecycle_disabled_status(uint32_t sw)
{
    return sw==0x0414 || sw==0x0434;
}

typedef struct { uint16_t index; uint8_t sub, width; size_t offset; } Field;
#define FIELD(index, sub, width, member) {index, sub, width, offsetof(MotorInitReport, member)}
static const Field fields[] = {
    FIELD(0x2615,0,2,node), FIELD(0x6060,0,1,mode),
    FIELD(0x261C,0,2,sync), FIELD(0x2613,0,2,pwm),
    FIELD(0x6040,0,2,cw), FIELD(0x6041,0,2,sw),
    FIELD(0x260E,0,2,alarm), FIELD(0x607A,0,4,cache),
    FIELD(0x60FF,0,4,velocity_target), FIELD(0x6064,0,4,position),
    FIELD(0x606C,0,2,velocity), FIELD(0x1017,0,2,producer),
    FIELD(0x1016,1,4,consumer), FIELD(0x261D,0,2,current_limit),
    FIELD(0x6078,0,2,current), FIELD(0x6079,0,2,voltage),
    FIELD(0x6081,0,4,profile_velocity), FIELD(0x6083,0,4,profile_acceleration),
};
#undef FIELD

const char *motor_lifecycle_snapshot(const MotorInitIo *io, MotorInitReport *s)
{
    for (size_t i = 0; i < sizeof fields / sizeof fields[0]; ++i) {
        const Field *f = &fields[i];
        uint32_t *value = (uint32_t *)((unsigned char *)s + f->offset);
        const char *e = io->read(io->context, f->index, f->sub, f->width, value);
        if (e) return e;
    }
    s->nmt = io->nmt(io->context);
    return NULL;
}

/* Observed settings are not identity signatures. The vendor's heartbeat
 * object is a uint16 interval, and 0x261D is documented as 0..10009.
 * Discovery/freshness still enforce the actual bench heartbeat timing.
 * Configured output settings are checked separately by initialization. */
static bool consumer_valid(uint32_t v)
{
    return v==0 || ((v>>24)==0 && ((v>>16)&0xff)<=127);
}
static const char *observed_entry_reason(const MotorInitReport *s,
                                         uint8_t expected)
{
    if(!s || !expected || expected>126 || s->node!=expected) return "INIT_NODE_MISMATCH";
    if(!motor_lifecycle_idle_velocity(s->velocity)) return "INIT_ENTRY_MOVING";
    if(s->velocity_target) return "INIT_NONZERO_VELOCITY_DEMAND";
    if(s->current>100 || !motor_supply_observed_band(s->voltage))
        return "INIT_ELECTRICAL_GUARD";
    if(!s->producer || s->producer>65535 || !consumer_valid(s->consumer) ||
        s->current_limit>10009) return "INIT_OBSERVED_CONFIG_RANGE";
    if(s->mode!=1 && s->mode!=3 && s->mode!=7) return "INIT_UNSUPPORTED_MODE";
    if((s->mode!=7 && s->sync) || s->sync>1) return "INIT_SYNC_STATE";
    return NULL;
}

const char *motor_lifecycle_entry_reason(const MotorInitReport *s,
                                         uint8_t expected,bool confirmed)
{
    const char *e=observed_entry_reason(s,expected);
    if(e) return e;
    return s->mode==7 && !confirmed ? "INIT_PENDING_CLEARANCE_REQUIRED" : NULL;
}

MotorEntry motor_lifecycle_classify(const MotorInitReport *s,uint8_t expected,bool confirmed)
{
    if(motor_lifecycle_entry_reason(s,expected,confirmed)) return ENTRY_BLOCKED;
    /* Watchdog recovery only if the consumed heartbeat is ours. Keep the
     * established disabled/alarm predicates, not old setting values. */
    if(s->nmt==4 && !s->cw && !s->pwm &&
        motor_lifecycle_disabled_status(s->sw) && s->alarm==0x0020 &&
        (s->consumer>>16)==127 && (s->consumer&0xffff))
        return ENTRY_WATCHDOG;
    if(s->alarm) return ENTRY_BLOCKED;
    if((s->nmt==5 || s->nmt==127) && !s->cw && !s->pwm &&
        motor_lifecycle_disabled_status(s->sw))
        return ENTRY_DISABLED;
    /* The documented/observed CW2 startup state is not enabled. The
     * only permitted first write is disable, with physical isolation and
     * qualified history. Do not require factory heartbeat/current values.
     * A retained position cache needs explicit independent qualification. */
    if(s->nmt==5 && s->cw==2 && s->sw==0x0414 &&
        s->mode==1 && !s->sync && (!s->cache || confirmed))
        return ENTRY_COLD;
    return ENTRY_BLOCKED;
}

static int64_t signed_position(uint32_t raw)
{
    return raw <= INT32_MAX ? (int64_t)raw : (int64_t)raw - INT64_C(4294967296);
}

bool motor_lifecycle_same_motion_state(const MotorInitReport *anchor, const MotorInitReport *s)
{
    int64_t d = signed_position(s->position) - signed_position(anchor->position);
    return d >= -32 && d <= 32 && s->node == anchor->node &&
        s->mode == anchor->mode && s->sync == anchor->sync && s->cache == anchor->cache &&
        s->velocity_target == anchor->velocity_target &&
        motor_supply_observed_band(anchor->voltage) != 0 &&
        motor_supply_observed_band(s->voltage) == motor_supply_observed_band(anchor->voltage);
}

bool motor_lifecycle_unchanged(const MotorInitReport *anchor, const MotorInitReport *s)
{
    return motor_lifecycle_same_motion_state(anchor, s) && s->nmt == anchor->nmt &&
        s->producer == anchor->producer && s->consumer == anchor->consumer &&
        s->current_limit == anchor->current_limit &&
        s->profile_velocity == anchor->profile_velocity &&
        s->profile_acceleration == anchor->profile_acceleration;
}


const char *motor_lifecycle_requalify_write(const MotorInitIo *io,uint8_t expected,
    bool confirmed,const MotorInitReport *before,MotorEntry before_entry,
    const MotorInitReport *after,MotorEntry after_entry,bool *applied)
{
    if(!io || !io->read || !io->pause || !io->nmt || !before || !after || !applied ||
       (before_entry!=ENTRY_COLD && before_entry!=ENTRY_DISABLED) ||
       after_entry!=ENTRY_DISABLED ||
       motor_lifecycle_classify(before,expected,confirmed)!=before_entry ||
       motor_lifecycle_classify(after,expected,confirmed)!=after_entry ||
       !motor_lifecycle_same_motion_state(before,after) || before->nmt!=after->nmt)
        return "INIT_REQUALIFY_ARGUMENT";
    bool selected=false;
    MotorInitReport first={0};
    for(unsigned i=0;i<3;++i) {
        MotorInitReport sample={0};
        const char *e=io->pause(io->context);
        if(e || (e=motor_lifecycle_snapshot(io,&sample))) return e;
        MotorEntry entry=motor_lifecycle_classify(&sample,expected,confirmed);
        bool old=entry==before_entry && motor_lifecycle_unchanged(before,&sample);
        bool done=entry==after_entry && motor_lifecycle_unchanged(after,&sample);
        if(old==done) return "INIT_REQUALIFY_STATE";
        if(i && (selected!=done || !motor_lifecycle_unchanged(&first,&sample)))
            return "INIT_REQUALIFY_UNSTABLE";
        if(!i) {selected=done;first=sample;}
    }
    *applied=selected;
    return NULL;
}

/* The fault-disable route intentionally does not depend on pending-demand
 * clearance. Disabling cannot establish clearance or authorize restart. */
static bool watchdog_fault_base(const MotorInitReport *s,uint8_t expected)
{
    return !observed_entry_reason(s,expected) && s->nmt==4 &&
        s->alarm==0x0020 && (s->consumer>>16)==127 && (s->consumer&0xffff);
}
static bool watchdog_disabled(const MotorInitReport *s,uint8_t expected)
{
    return watchdog_fault_base(s,expected) && !s->cw && !s->pwm &&
        motor_lifecycle_disabled_status(s->sw);
}
bool motor_lifecycle_fault_disable_eligible(const MotorInitReport *s,uint8_t expected)
{
    if(!watchdog_fault_base(s,expected) || (s->sw!=0x0037 && s->sw!=0x0437))
        return false;
    /* DCAN02 and the inhibited absolute-SDO regression provide these
     * candidate signatures; no joint ID or factory-setting constants. */
    return (s->mode==1 && s->cw==0x002f) ||
        (s->mode==3 && s->cw==0x000f) ||
        (s->mode==7 && (s->cw==0x000f || s->cw==0x002f));
}
const char *motor_lifecycle_fault_disable(const MotorInitIo *io,uint8_t expected,
                                         MotorInitReport *result)
{
    if(!io || !result || !io->read || !io->disable || !io->pause || !io->nmt)
        return "INTERNAL";
    *result=(MotorInitReport){0};
    MotorInitReport anchor={0},sample={0};
    const char *e=motor_lifecycle_snapshot(io,&anchor);
    if(e) return e;
    *result=anchor;
    bool already=watchdog_disabled(&anchor,expected);
    if(!already && !motor_lifecycle_fault_disable_eligible(&anchor,expected))
        return "FAULT_DISABLE_ENTRY";
    for(unsigned i=0;i<2;++i) {
        if((e=io->pause(io->context)) || (e=motor_lifecycle_snapshot(io,&sample))) return e;
        if(!motor_lifecycle_unchanged(&anchor,&sample) ||
           (already ? !watchdog_disabled(&sample,expected) :
             (!motor_lifecycle_fault_disable_eligible(&sample,expected) ||
              sample.cw!=anchor.cw || sample.sw!=anchor.sw)))
            return "FAULT_DISABLE_ENTRY_UNSTABLE";
    }
    if(!already) {
        result->disable_writes=1; /* attempt, not confirmation */
        if((e=io->disable(io->context))) return e;
    }
    for(unsigned i=0;i<3;++i) {
        if((i && (e=io->pause(io->context))) ||
           (e=motor_lifecycle_snapshot(io,&sample))) return e;
        if(!watchdog_disabled(&sample,expected) ||
           !motor_lifecycle_unchanged(&anchor,&sample))
            return "FAULT_DISABLE_READBACK";
    }
    *result=sample;
    result->disable_writes=already?0:1;
    return NULL;
}

const char *motor_lifecycle_restore_watchdog(const MotorInitIo *io, uint8_t expected,
    const MotorInitReport *anchor, MotorInitReport *sample, bool confirmed)
{
    if(motor_lifecycle_classify(anchor,expected,confirmed)!=ENTRY_WATCHDOG)
        return "INIT_WATCHDOG_ENTRY";
    const char *e=io->restore_heartbeat(io->context);
    if(e) return e;
    for(unsigned i=0;i<3;++i) {
        if((i && (e=io->pause(io->context))) ||
            (e=motor_lifecycle_snapshot(io,sample))) return e;
        MotorInitReport expected_state=*anchor;
        expected_state.nmt=sample->nmt;
        if(motor_lifecycle_classify(sample,expected,confirmed)!=ENTRY_DISABLED ||
            !motor_lifecycle_unchanged(&expected_state,sample))
            return "INIT_WATCHDOG_READBACK";
    }
    return NULL;
}

const char *motor_lifecycle_normalize_sync(const MotorInitIo *io,uint8_t expected,
    MotorInitReport *anchor,MotorInitReport *sample,bool confirmed)
{
    if(!sample->sync) return NULL;
    if(!confirmed || sample->mode!=7 || sample->sync!=1 ||
        motor_lifecycle_classify(sample,expected,confirmed)!=ENTRY_DISABLED)
        return "INIT_PENDING_CLEARANCE_REQUIRED";
    const char *e;
    MotorInitReport before=*anchor;
    before.nmt=sample->nmt;
    if(!motor_lifecycle_unchanged(&before,sample)) return "INIT_SYNC_ENTRY_DRIFT";
    if(sample->nmt==5 && (e=io->preoperational(io->context))) return e;
    if((e=motor_lifecycle_snapshot(io,sample))) return e;
    before.nmt=127;
    if(sample->nmt!=127 || motor_lifecycle_classify(sample,expected,confirmed)!=ENTRY_DISABLED ||
        !motor_lifecycle_unchanged(&before,sample)) return "INIT_SYNC_PREOP_READBACK";
    /* No NMT Start, SYNC frame, target write or enable. Leave any previously
     * configured RPDO type unchanged: its original value was lost on reboot. */
    if((e=io->configure(io->context,0x261c,0,2,0))) return e;
    before.sync=0;
    for(unsigned i=0;i<3;++i) {
        if((i && (e=io->pause(io->context))) ||
            (e=motor_lifecycle_snapshot(io,sample))) return e;
        if(motor_lifecycle_classify(sample,expected,confirmed)!=ENTRY_DISABLED ||
            !motor_lifecycle_unchanged(&before,sample)) return "INIT_SYNC_READBACK";
    }
    // Keep the original position reference across normalization.
    anchor->sync=0;
    anchor->nmt=127;
    return NULL;
}

bool motor_lifecycle_clean_timing_fault(const char *reason,uint8_t mode,
    bool clean_route,bool pending,uint32_t cycles,uint32_t rpdo,uint32_t sync)
{
    return reason && mode==7 && clean_route && !pending &&
        cycles==rpdo && cycles==sync &&
        (!strcmp(reason,"MOTION_RELEASE_DEADLINE") ||
         !strcmp(reason,"MOTION_CYCLE_DEADLINE"));
}
