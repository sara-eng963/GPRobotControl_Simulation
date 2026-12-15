#ifndef AVATAR_M_OBSERVED_CONTRACT_H
#define AVATAR_M_OBSERVED_CONTRACT_H

#include <stdbool.h>
#include <stdint.h>

/* J1 DCAN02-F register evidence, not a drive authorization interface.
 * No motor commands, no inference of actual mode or physical torque.
 * Only the explicitly observed cold, disabled PRE-OP context is modeled
 * by the reference observer. Do not apply these diagnostic raw limits
 * as calibrated joint motion limits or generalize to unqualified units. */
typedef struct {
    uint8_t heartbeat, requested_mode;
    uint16_t cw, sw, alarm, sync_control, pwm;
    uint32_t target, actual;
    uint16_t velocity;
} AvatarMObservedSnapshot;

static inline bool avatar_m_observed_status_pattern(uint16_t sw)
{
    return sw==0x0414U || sw==0x0434U || sw==0x0437U || sw==0x0037U;
}

static inline bool avatar_m_observed_disabled_preop(const AvatarMObservedSnapshot *s)
{
    return s && s->heartbeat==0x7FU && s->requested_mode==7U &&
           s->cw==0U && (s->sw==0x0414U || s->sw==0x0434U) &&
           s->alarm==0U && s->sync_control==0U && s->pwm==0U &&
           s->target==0U;
}

typedef enum {
    AVATAR_M_REFERENCE_INVALID=0,
    AVATAR_M_REFERENCE_SETTLING,
    AVATAR_M_REFERENCE_OBSERVED,
    AVATAR_M_REFERENCE_REJECTED
} AvatarMReferenceState;

typedef struct {
    AvatarMReferenceState state;
    uint32_t started_ms, last_sample_ms, reference_raw;
    unsigned samples, consecutive;
    int64_t minimum, maximum;
} AvatarMReferenceObservation;

static inline int64_t avatar_m_observed_signed_position(uint32_t raw)
{
    return (raw & UINT32_C(0x80000000)) ?
        (int64_t)raw-INT64_C(4294967296) : (int64_t)raw;
}

/* S01/S02: replace any previous reference, including the pre-disable
 * position. A verified register edge is NOT a stationary sample.
 * Configuration/transport confirmation supplied by caller; this pure
 * function cannot establish hardware inhibition or physical safety. */
static inline bool avatar_m_reference_begin(AvatarMReferenceObservation *o,
        const AvatarMObservedSnapshot *s, bool configuration_and_transport_ok,
        uint32_t now_ms)
{
    if (!o) return false;
    *o=(AvatarMReferenceObservation){0};
    if (!configuration_and_transport_ok || !avatar_m_observed_disabled_preop(s)) {
        o->state=AVATAR_M_REFERENCE_REJECTED;
        return false;
    }
    o->state=AVATAR_M_REFERENCE_SETTLING;
    o->started_ms=now_ms;
    return true;
}

/* S03: reproduce the observed F diagnostic window. Each pair must be a
 * fresh observation, not a cached or duplicated read; caller verifies
 * register identity and freshness. Only record a candidate reference.
 * No output is usable as a production motion permission. */
static inline AvatarMReferenceState avatar_m_reference_sample(
        AvatarMReferenceObservation *o, const AvatarMObservedSnapshot *s,
        bool configuration_and_transport_ok, uint32_t now_ms)
{
    if (!o) return AVATAR_M_REFERENCE_REJECTED;
    if (o->state!=AVATAR_M_REFERENCE_SETTLING) return o->state;
    if (!configuration_and_transport_ok || !avatar_m_observed_disabled_preop(s) ||
        (uint32_t)(now_ms-o->started_ms)>=2500U || o->samples>=25U) {
        o->state=AVATAR_M_REFERENCE_REJECTED;
        return o->state;
    }
    if (o->samples && (uint32_t)(now_ms-o->last_sample_ms)<80U)
        return o->state; /* too early: do not count duplicate samples */
    const int64_t x=avatar_m_observed_signed_position(s->actual);
    if (!o->samples) o->minimum=o->maximum=x;
    if (x<o->minimum) o->minimum=x;
    if (x>o->maximum) o->maximum=x;
    o->last_sample_ms=now_ms;
    ++o->samples;
    if (o->maximum-o->minimum>4) {
        o->state=AVATAR_M_REFERENCE_REJECTED;
        return o->state;
    }
    if (s->velocity==0U || s->velocity==1U || s->velocity==UINT16_MAX)
        ++o->consecutive;
    else
        o->consecutive=0U;
    if (o->consecutive>=5U) {
        o->reference_raw=s->actual;
        o->state=AVATAR_M_REFERENCE_OBSERVED;
    } else if (o->samples>=25U) {
        o->state=AVATAR_M_REFERENCE_REJECTED;
    }
    return o->state;
}

/* Vendor-reported 6060 contract, scoped to tested profile. These
 * are offline evidence predicates, never permission or hardware output.
 * The exact observed healthy mode-7 CW/SW pairs are not generic CiA402. */
static inline bool avatar_m_mode7_observed_step(const AvatarMObservedSnapshot *s,
        uint16_t expected_cw, uint32_t expected_cache)
{
    if (!s || s->heartbeat!=5U || s->requested_mode!=7U || s->alarm!=0U ||
        s->sync_control!=0U || s->target!=expected_cache || s->cw!=expected_cw)
        return false;
    switch (expected_cw) {
        case 0U: return (s->sw==0x0414U || s->sw==0x0434U) && s->pwm==0U;
        case 6U: return s->sw==0x0434U;
        case 7U: case 15U: return s->sw==0x0437U;
        default: return false;
    }
}

/* S04: a settled reference and independently observed exact target
 * readback are required. A candidate reference alone is never a pass.
 * This checks recorded/synthetic evidence; it does not transmit a write
 * or establish hidden pending-buffer coherence. */
static inline bool avatar_m_observed_neutral_cache(
        const AvatarMReferenceObservation *o,
        const AvatarMObservedSnapshot *s, bool fresh_configuration_transport)
{
    if (!o || !s || !fresh_configuration_transport ||
        o->state!=AVATAR_M_REFERENCE_OBSERVED || s->target!=o->reference_raw ||
        s->heartbeat!=0x7FU || s->requested_mode!=7U || s->cw!=0U ||
        (s->sw!=0x0414U && s->sw!=0x0434U) || s->alarm || s->sync_control || s->pwm ||
        (s->velocity!=0U && s->velocity!=1U && s->velocity!=UINT16_MAX))
        return false;
    const int64_t delta=avatar_m_observed_signed_position(s->actual)-
        avatar_m_observed_signed_position(o->reference_raw);
    return delta>=-1 && delta<=1;
}

/* P05/P08: evaluate sampled cache/261C transitions only. A cache value
 * alone cannot establish internal buffer invalidation or active mode. */
static inline bool avatar_m_observed_sync_marker(uint32_t old_cache,
        uint32_t new_cache, const AvatarMObservedSnapshot *withheld,
        const AvatarMObservedSnapshot *applied, uint16_t prior_sync)
{
    return withheld && applied && old_cache!=new_cache && prior_sync<=1U &&
        withheld->heartbeat==5U && applied->heartbeat==5U &&
        withheld->requested_mode==7U && applied->requested_mode==7U &&
        withheld->alarm==0U && applied->alarm==0U &&
        withheld->cw==0x000FU && applied->cw==0x000FU &&
        (withheld->sw==0x0437U || (prior_sync==1U && withheld->sw==0x0037U)) &&
        (applied->sw==0x0437U || applied->sw==0x0037U) &&
        withheld->target==old_cache && withheld->sync_control==prior_sync &&
        applied->target==new_cache && applied->sync_control==1U;
}

static inline bool avatar_m_observed_disable_and_watchdog(
        const AvatarMObservedSnapshot *op, const AvatarMObservedSnapshot *wd,
        uint32_t restored_cache)
{
    return op && wd && op->heartbeat==5U && wd->heartbeat==4U &&
        op->requested_mode==7U && wd->requested_mode==7U &&
        op->cw==0U && wd->cw==0U && op->sw==0x0434U && wd->sw==0x0434U &&
        op->alarm==0U && wd->alarm==0x0020U &&
        op->pwm==0U && wd->pwm==0U && op->sync_control==1U &&
        wd->sync_control==1U && op->target==restored_cache &&
        wd->target==restored_cache;
}
#endif
