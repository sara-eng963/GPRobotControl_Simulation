#ifndef TIVA_PLATFORM_H
#define TIVA_PLATFORM_H

#include <stdbool.h>
#include "motor_service.h"

typedef void (*TivaUartPollFn)(void);

void tiva_set_uart_poll(TivaUartPollFn fn);
bool tiva_uart_getc(int *ch);
void tiva_uart_putc(char c);
MotorServicePlatform tiva_platform_init(void);

#endif
