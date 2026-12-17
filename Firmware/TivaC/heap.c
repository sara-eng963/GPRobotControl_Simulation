#include <stddef.h>
#include <stdint.h>
#include <errno.h>
#include <sys/types.h>
extern char _ebss, _stack_limit;
void *_sbrk(ptrdiff_t increment) {
    static uintptr_t top;
    const uintptr_t low = (uintptr_t)&_ebss;
    const uintptr_t high = (uintptr_t)&_stack_limit;
    if (!top) top = low;
    if ((increment >= 0 && (uintptr_t)increment > high-top) ||
        (increment < 0 && (uintptr_t)(-(increment+1))+1u > top-low)) {
        errno = ENOMEM;
        return (void *)-1;
    }
    uintptr_t old = top;
    if (increment >= 0) top += (uintptr_t)increment;
    else top -= (uintptr_t)(-(increment+1))+1u;
    return (void *)old;
}
