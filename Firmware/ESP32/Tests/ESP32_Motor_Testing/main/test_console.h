#ifndef MOTOR_TEST_CONSOLE_H
#define MOTOR_TEST_CONSOLE_H

#include <stdbool.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Single explicit run confirmation. Blank lines are ignored; any
 * nonempty input other than exactly 'r' cancels. Safety/profile checks
 * belong to each test and are not bypassed by this helper. */
static inline bool test_confirm_run(void)
{
    unsigned count = 0;
    int first = 0;
    fflush(stdout);
    for (;;) {
        int c = getchar();
        if (c == EOF) {
            clearerr(stdin);
            vTaskDelay(1);
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (!count) continue;
            return count == 1U && first == 'r';
        }
        if (!count) first = c;
        if (count < 2U) ++count;
    }
}
#endif
