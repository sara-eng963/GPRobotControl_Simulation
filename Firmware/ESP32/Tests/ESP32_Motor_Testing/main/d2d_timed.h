#ifndef D2D_TIMED_H
#define D2D_TIMED_H
#include <stdbool.h>
#include <stdint.h>
#include "can_types.h"
typedef struct { int64_t us; CanFrame frame; } D2dRx;
typedef struct { uint32_t tec, rec, errors, drops, high_water; int state; } D2dBusInfo;
bool d2d_bus_init(void);
bool d2d_bus_quiet(void);
bool d2d_send(const CanFrame *f,int64_t deadline,int64_t *done);
bool d2d_pop(D2dRx *r);
bool d2d_wait(int64_t deadline); /* wait for RX/TX event or absolute deadline */
bool d2d_info(D2dBusInfo *out);
bool d2d_transport_ok(void);
#endif
