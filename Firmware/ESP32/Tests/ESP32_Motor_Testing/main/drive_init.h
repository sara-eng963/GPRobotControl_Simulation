#ifndef DRIVE_INIT_H
#define DRIVE_INIT_H

/* Shared, side-effect-free initialization policy for qualified AVATAR J1
 * bench profiles. The caller owns transport, physical isolation, entry
 * provenance and pending-demand clearance. A classification is NOT an
 * authorization to enable, recover a fault or release isolation. */
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t cw,sw,pwm,alarm,mode,sync,cache,velocity_target,position,velocity,current;
} DriveInitSnapshot;
typedef struct {
    uint32_t node,producer,consumer,current_limit,voltage;
} DriveInitProfile;
typedef enum {
    DRIVE_INIT_BLOCKED=0,
    DRIVE_INIT_DISABLED,
    DRIVE_INIT_COLD_NEEDS_DISABLE
} DriveInitClass;

/* Shared upload-only discovery, including alarmed entry. No NMT,
 * heartbeat, target or controlword writes. Transport/freshness is
 * enforced by the caller's correlated SDO upload implementation. */
typedef bool (*DriveInitRead)(uint16_t,uint8_t,uint8_t,uint32_t *);
static inline bool drive_init_read_entry(DriveInitRead rd,
    DriveInitSnapshot *s,DriveInitProfile *p)
{
    return rd(0x2615,0,2,&p->node)&&rd(0x6060,0,1,&s->mode)&&
        rd(0x261C,0,2,&s->sync)&&rd(0x2613,0,2,&s->pwm)&&
        rd(0x6040,0,2,&s->cw)&&rd(0x6041,0,2,&s->sw)&&
        rd(0x260E,0,2,&s->alarm)&&rd(0x607A,0,4,&s->cache)&&
        rd(0x60FF,0,4,&s->velocity_target)&&rd(0x6064,0,4,&s->position)&&
        rd(0x606C,0,2,&s->velocity)&&rd(0x1017,0,2,&p->producer)&&
        rd(0x1016,1,4,&p->consumer)&&rd(0x261D,0,2,&p->current_limit)&&
        rd(0x6078,0,2,&s->current)&&rd(0x6079,0,2,&p->voltage);
}
static inline bool drive_init_observable_nmt(uint8_t nmt)
{
    return nmt==5U||nmt==0x7FU||nmt==4U;
}
static inline bool drive_init_disabled(uint8_t nmt,const DriveInitSnapshot *s)
{
    return (nmt==5U||nmt==0x7FU)&&s->cw==0U&&
        (s->sw==0x0414U||s->sw==0x0434U)&&s->pwm==0U&&s->alarm==0U&&
        s->velocity_target==0U&&(s->mode==1U||s->mode==3U||s->mode==7U)&&
        s->sync<=1U;
}
static inline bool drive_init_idle(const DriveInitSnapshot *s)
{
    return s->velocity==0U||s->velocity==1U||s->velocity==0xFFFFU;
}
static inline bool drive_init_profile_ok(const DriveInitProfile *p,
                                         const DriveInitSnapshot *s,
                                         uint8_t expected_node)
{
    return p->node==expected_node&&(p->producer==100U||p->producer==1000U)&&
        (p->consumer==0U||p->consumer==0x007F03E8U||p->consumer==0x007F07D0U)&&
        (p->current_limit==7003U||p->current_limit==3503U)&&
        p->voltage*10U>=324U*327U&&p->voltage*10U<=396U*327U&&
        s->current<=100U;
}
/* Eligibility signature for a separately authorized, known-clean
 * SDO-only shutdown followed by watchdog expiry. This is NOT evidence
 * of command history or hidden-buffer clearance. The caller must
 * establish those independently and keep physical torque isolated.
 * Deliberately excludes interpolation / retained SYNC and other alarms. */
static inline bool drive_init_sdo_watchdog_signature(uint8_t nmt,
    const DriveInitSnapshot *s,const DriveInitProfile *p,uint8_t node)
{
    return nmt==4U&&drive_init_profile_ok(p,s,node)&&drive_init_idle(s)&&
        s->cw==0U&&(s->sw==0x0414U||s->sw==0x0434U)&&s->pwm==0U&&
        s->alarm==0x0020U&&(s->mode==1U||s->mode==3U)&&
        s->sync==0U&&s->velocity_target==0U&&p->producer==1000U&&
        p->consumer==0x007F03E8U&&p->current_limit==3503U;
}
/* Candidate for a VERIFIED clean Mode7 shutdown only. Retained SYNC
 * is expected, not a clearance mechanism. Caller must independently
 * establish completed command history, pending-demand clearance and
 * continuous physical torque inhibition. Never use for interrupted
 * streaming or unknown history. */
static inline bool drive_init_mode7_clean_watchdog_signature(uint8_t nmt,
    const DriveInitSnapshot *s,const DriveInitProfile *p,uint8_t node)
{
    const int64_t gap=(int64_t)s->position-(int64_t)s->cache;
    return nmt==4U&&drive_init_profile_ok(p,s,node)&&drive_init_idle(s)&&
        s->cw==0U&&(s->sw==0x0414U||s->sw==0x0434U)&&s->pwm==0U&&
        s->alarm==0x0020U&&s->mode==7U&&s->sync==1U&&s->velocity_target==0U&&
        p->producer==100U&&p->consumer==0x007F07D0U&&p->current_limit==3503U&&
        gap>=-32LL&&gap<=32LL;
}
/* Interrupted absolute SDO position trial: admission to ONE zero
 * controlword download under independent continuous torque isolation.
 * This is not a restart signature or proof of pending-target clearance.
 * Exclude relative commands, retained SYNC, other modes and alarms. */
static inline bool drive_init_sdo_fault_disable_signature(uint8_t nmt,
    const DriveInitSnapshot *s,const DriveInitProfile *p,uint8_t node)
{
    return nmt==4U&&drive_init_profile_ok(p,s,node)&&drive_init_idle(s)&&
        s->mode==1U&&s->sync==0U&&s->alarm==0x0020U&&s->velocity_target==0U&&
        s->cw==0x002FU&&(s->sw==0x0037U||s->sw==0x0437U)&&
        p->producer==1000U&&p->consumer==0x007F03E8U&&p->current_limit==3503U;
}
static inline bool drive_init_same_sdo_restart_profile(
    const DriveInitSnapshot *a,const DriveInitSnapshot *b,
    const DriveInitProfile *p,const DriveInitProfile *q)
{
    return a->mode==b->mode&&a->sync==b->sync&&a->cache==b->cache&&
        a->velocity_target==b->velocity_target&&p->node==q->node&&
        p->producer==q->producer&&p->consumer==q->consumer&&
        p->current_limit==q->current_limit;
}
/* Register/electrical classification, with no stationary claim.
 * Full Mode7 separately qualifies its existing bounded stationary window
 * before any write; all other callers use drive_init_classify(). */
static inline DriveInitClass drive_init_classify_registers(uint8_t nmt,
    const DriveInitSnapshot *s,const DriveInitProfile *p,uint8_t expected_node)
{
    if(!drive_init_profile_ok(p,s,expected_node))
        return DRIVE_INIT_BLOCKED;
    if(drive_init_disabled(nmt,s))return DRIVE_INIT_DISABLED;
    /* Previously observed cold-start signature from DMODE1/3/7.
     * Never interpret matching registers as proof of a cold boot or
     * hidden target clearance. CW0/nonzero PWM is not a recognized entry. */
    if(nmt==5U&&s->cw==2U&&s->sw==0x0414U&&s->alarm==0U&&
       s->mode==1U&&s->sync==0U&&s->cache==0U&&s->velocity_target==0U&&
       p->producer==1000U&&p->consumer==0x007F03E8U&&p->current_limit==7003U)
        return DRIVE_INIT_COLD_NEEDS_DISABLE;
    return DRIVE_INIT_BLOCKED;
}
static inline DriveInitClass drive_init_classify(uint8_t nmt,
    const DriveInitSnapshot *s,const DriveInitProfile *p,uint8_t expected_node)
{
    if(!drive_init_idle(s))return DRIVE_INIT_BLOCKED;
    return drive_init_classify_registers(nmt,s,p,expected_node);
}
static inline const char *drive_init_class_name(DriveInitClass c)
{
    switch(c){
    case DRIVE_INIT_DISABLED:return "VERIFIED_DISABLED_REGISTERS";
    case DRIVE_INIT_COLD_NEEDS_DISABLE:return "COLD_SIGNATURE_NEEDS_DISABLE";
    default:return "BLOCKED_UNQUALIFIED_ENTRY";
    }
}
#endif
