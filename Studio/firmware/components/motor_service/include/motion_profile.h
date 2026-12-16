#pragma once
#include <stdint.h>
#include <stdbool.h>

#define MOTION_CYCLE_US 2000U
typedef struct {
    uint32_t amplitude, leg_ms, hold_ms, rounds;
} MotionProfile;

bool motion_profile_valid(const MotionProfile *p);
uint32_t motion_profile_block_cycles(const MotionProfile *p);
uint32_t motion_profile_total_cycles(const MotionProfile *p);
int32_t motion_profile_offset(const MotionProfile *p, uint32_t cycle);
