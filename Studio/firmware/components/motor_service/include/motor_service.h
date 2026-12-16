#pragma once
#include <stdint.h>

typedef struct {
    uint8_t node, nmt, mode;
    uint16_t configured_node, controlword, statusword;
} MotorDetection;

void motor_service_init(void);
void motor_service_idle(void);
// Returns NULL on success, otherwise an error token. Never writes motor state.
const char *motor_service_detect(MotorDetection *result);
