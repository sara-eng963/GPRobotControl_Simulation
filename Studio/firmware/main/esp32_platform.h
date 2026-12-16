#pragma once
#include "motor_service.h"

// Create the ESP32 platform dependencies once, at application startup.
MotorServicePlatform esp32_platform_init(void);
