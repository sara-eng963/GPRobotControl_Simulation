#pragma once
#include "motion_scheduler.h"
#include "can_backend.h"

typedef struct {
    void *context;
    uint8_t node;
    int64_t (*now_us)(void);
    bool (*wait_until)(int64_t);
    CanBackendResult (*send)(const CanFrame *, int64_t, int64_t *);
    CanBackendResult (*receive)(CanFrame *, int64_t *);
    const char *(*guard)(void *);
    const char *(*observe)(void *, const CanFrame *, int64_t);
    const char *(*heartbeat)(void *, int64_t);
} MotionStreamIo;

typedef struct {
    int32_t reference,last_target,actual,min_position,max_position;
    uint16_t statusword;
    uint32_t cycles,rpdo_count,sync_count;
    int64_t release,last_sync,peak_error,max_release,max_slot_late,max_interval_error,max_reply;
    MotionReleaseTiming release_timing;
    int64_t max_cycle_us, max_dispatch_us;
    bool pending,seen;
    int64_t reply_us,rpdo_done;
} MotionStream;

void motion_stream_begin(MotionStream *, int32_t, int64_t);
const char *motion_stream_cycle(MotionStream *, const MotionStreamIo *, const MotionProfile *);
