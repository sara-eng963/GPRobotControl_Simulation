/* Common AVATAR register qualification and recovery policy.
 * Platform-neutral, no direct CAN ownership or motion command construction. */
#include "motor_lifecycle.h"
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

MotorEntry motor_lifecycle_classify(const MotorInitReport *s, uint8_t expected, bool confirmed)
{
    bool idle = motor_lifecycle_idle_velocity(s->velocity);
    bool profile = s->node == expected && (s->producer == 100 || s->producer == 1000) &&
        (s->consumer == 0 || s->consumer == 0x007f03e8 || s->consumer == 0x007f07d0) &&
        (s->current_limit == 7003 || s->current_limit == 3503) &&
        s->voltage * 10U >= 324U * 327U && s->voltage * 10U <= 396U * 327U &&
        s->current <= 100;
    if (!idle || !profile || s->velocity_target) return ENTRY_BLOCKED;
    /* A retained interpolation mode is never qualified from register values alone. */
    bool mode_ok = ((s->mode == 1 || s->mode == 3) && s->sync == 0) ||
                   (s->mode == 7 && s->sync <= 1 && confirmed);
    /* Derived from the clean SDO-only restart signature in drive_init.h.
     * Accept Studio's existing 2 s consumer setting as well as 1 s.
     * The existing operator confirmation establishes history/isolation;
     * matching registers alone do not prove clearance of hidden demands. */
    if (s->nmt == 4 && s->cw == 0 && s->pwm == 0 &&
        motor_lifecycle_disabled_status(s->sw) && s->alarm == 0x0020 &&
        mode_ok && s->current_limit == 3503 &&
        (s->consumer == 0x007f03e8 || s->consumer == 0x007f07d0))
        return ENTRY_WATCHDOG;
    if (s->alarm) return ENTRY_BLOCKED;
    if ((s->nmt == 5 || s->nmt == 127) && s->cw == 0 && !s->pwm &&
        motor_lifecycle_disabled_status(s->sw) &&
        mode_ok)
        return ENTRY_DISABLED;
    if (s->nmt == 5 && s->cw == 2 && s->sw == 0x0414 &&
        s->mode == 1 && !s->sync && !s->cache &&
        s->producer == 1000 && s->consumer == 0x007f03e8 && s->current_limit == 7003)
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
        s->velocity_target == anchor->velocity_target;
}

bool motor_lifecycle_unchanged(const MotorInitReport *anchor, const MotorInitReport *s)
{
    return motor_lifecycle_same_motion_state(anchor, s) && s->nmt == anchor->nmt &&
        s->producer == anchor->producer && s->consumer == anchor->consumer &&
        s->current_limit == anchor->current_limit &&
        s->profile_velocity == anchor->profile_velocity &&
        s->profile_acceleration == anchor->profile_acceleration;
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
