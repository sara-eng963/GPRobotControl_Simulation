#pragma once
#include <stdint.h>
#include <stdbool.h>

/* A stationary observation is supplied by the mode-specific guard.
 * These settings affect time and sample count, never travel/speed limits. */
typedef struct {
    uint32_t timeout_ms, samples, interval_ms;
} MotorSettling;
typedef struct {
    int64_t deadline, next_sample;
    uint32_t consecutive;
    bool active;
} MotorSettleWindow;
typedef enum { SETTLE_WAIT, SETTLE_PASS, SETTLE_TIMEOUT } MotorSettleResult;

bool motor_settling_valid(const MotorSettling *);
void motor_settling_begin(MotorSettleWindow *,const MotorSettling *,int64_t now_us);
MotorSettleResult motor_settling_observe(MotorSettleWindow *,const MotorSettling *,
    int64_t now_us,bool qualified);
