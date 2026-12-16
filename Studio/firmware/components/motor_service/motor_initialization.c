/* Shared initialization policy derived from DMODESW and drive_init.
 * No regression application code, ESP-IDF calls, mode change, heartbeat
 * restoration, parameter save, target download or enable. */
#include "motor_initialization.h"
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

typedef enum { ENTRY_BLOCKED, ENTRY_DISABLED, ENTRY_COLD } Entry;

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

static const char *snapshot(const MotorInitIo *io, MotorInitReport *s)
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

static Entry classify(const MotorInitReport *s, uint8_t expected)
{
    bool idle = s->velocity == 0 || s->velocity == 1 || s->velocity == 0xffff;
    bool profile = s->node == expected && (s->producer == 100 || s->producer == 1000) &&
        (s->consumer == 0 || s->consumer == 0x007f03e8 || s->consumer == 0x007f07d0) &&
        (s->current_limit == 7003 || s->current_limit == 3503) &&
        s->voltage * 10U >= 324U * 327U && s->voltage * 10U <= 396U * 327U &&
        s->current <= 100;
    if (!idle || !profile || s->alarm || s->velocity_target) return ENTRY_BLOCKED;
    if ((s->nmt == 5 || s->nmt == 127) && s->cw == 0 && !s->pwm &&
        (s->sw == 0x0414 || s->sw == 0x0434) &&
        (s->mode == 1 || s->mode == 3 || s->mode == 7) && s->sync <= 1)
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

static bool unchanged(const MotorInitReport *anchor, const MotorInitReport *s)
{
    int64_t d = signed_position(s->position) - signed_position(anchor->position);
    return d >= -32 && d <= 32 && s->node == anchor->node &&
        s->mode == anchor->mode && s->sync == anchor->sync && s->cache == anchor->cache &&
        s->producer == anchor->producer && s->consumer == anchor->consumer &&
        s->current_limit == anchor->current_limit &&
        s->profile_velocity == anchor->profile_velocity &&
        s->profile_acceleration == anchor->profile_acceleration &&
        s->nmt == anchor->nmt;
}

const char *motor_initialization_run(const MotorInitIo *io, uint8_t expected,
                                     MotorInitReport *result)
{
    if (!io || !result || !io->read || !io->disable || !io->pause || !io->nmt)
        return "INTERNAL";
    *result = (MotorInitReport){0};
    MotorInitReport anchor = {0}, sample = {0};
    const char *e = snapshot(io, &anchor);
    if (e) return e;
    Entry entry = classify(&anchor, expected);
    if (entry == ENTRY_BLOCKED) return "INIT_UNQUALIFIED_ENTRY";
    sample = anchor;
    // Three complete stationary observations before any download.
    for (unsigned i = 0; i < 2; ++i) {
        if ((e = io->pause(io->context)) || (e = snapshot(io, &sample))) return e;
        if (classify(&sample, expected) != entry || !unchanged(&anchor, &sample))
            return "INIT_ENTRY_UNSTABLE";
    }
    unsigned writes = 0;
    if (entry == ENTRY_COLD) {
        result->disable_writes = 1; // Attempt, even if ACK is uncertain.
        if ((e = io->disable(io->context))) return e;
        writes = 1;
        for (unsigned i = 0; i < 3; ++i) {
            if ((i && (e = io->pause(io->context))) || (e = snapshot(io, &sample))) return e;
            if (classify(&sample, expected) != ENTRY_DISABLED || !unchanged(&anchor, &sample))
                return "INIT_DISABLE_READBACK";
        }
    }
    *result = sample;
    result->disable_writes = writes;
    return NULL;
}
