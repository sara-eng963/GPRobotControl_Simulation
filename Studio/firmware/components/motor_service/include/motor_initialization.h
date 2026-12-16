#pragma once
#include <stdint.h>

/* AVATAR entry qualification. All values are raw register values, except NMT
 * and the count of explicit disable downloads. No motion authorization. */
typedef struct {
    uint32_t node, nmt, mode, cw, sw, pwm, alarm, sync;
    uint32_t cache, velocity_target, position, velocity, current;
    uint32_t producer, consumer, current_limit, voltage;
    uint32_t profile_velocity, profile_acceleration, disable_writes;
} MotorInitReport;

/* All operations use the same single-owner correlated SDO transport. */
typedef struct {
    void *context;
    const char *(*read)(void *, uint16_t, uint8_t, uint8_t, uint32_t *);
    const char *(*disable)(void *);
    const char *(*pause)(void *);
    uint8_t (*nmt)(void *);
} MotorInitIo;

const char *motor_initialization_run(const MotorInitIo *io, uint8_t expected,
                                     MotorInitReport *result);
