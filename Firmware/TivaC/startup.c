#include <stdint.h>
#include "inc/hw_types.h"
#include "inc/hw_nvic.h"

extern uint32_t _stack_top, _data_load, _data, _edata, _bss, _ebss;
extern int main(void);
void ResetISR(void);
static void DefaultHandler(void) { for (;;) {} }

/* Polling-only diagnostic: all exceptions/IRQs except reset are fatal. */
__attribute__((section(".isr_vector"), used))
void (*const vectors[155])(void) = {
    [0] = (void (*)(void))&_stack_top,
    [1] = ResetISR,
    [2 ... 154] = DefaultHandler
};

void ResetISR(void) {
    __asm volatile ("cpsid i" ::: "memory");
    /* Enable CP10/CP11 for hard-float ABI. */
    HWREG(NVIC_CPAC) |= 0x00f00000u;
    __asm volatile ("dsb\n\tisb" ::: "memory");
    const uint32_t *src = &_data_load;
    for (volatile uint32_t *p = &_data; p < &_edata; ++p) *p = *src++;
    for (volatile uint32_t *p = &_bss; p < &_ebss; ++p) *p = 0;
    (void)main();
    for (;;) {}
}
