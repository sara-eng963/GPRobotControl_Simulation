#ifndef D2D_TIMED_H
#define D2D_TIMED_H
#include <stdbool.h>
#include <stdint.h>
#include "can_types.h"
typedef struct { int64_t us; CanFrame frame; } D2dRx;
typedef struct { uint32_t tec, rec, errors, drops, high_water; int state; } D2dBusInfo;
/* Last attempted TX, owner-task snapshot. Callback timestamp is software time. */
typedef struct {
    int64_t start_us,deadline_us,callback_us,return_us;
    uint32_t id;
    int submit_rc;
    unsigned stage;
    bool callback_seen,callback_ok;
} D2dTxDiagnostic;
D2dTxDiagnostic d2d_last_tx(void);
void d2d_print_errors(void);
bool d2d_bus_init(void);
/* Isolated single-board self-reception only; external bus must contain no actuator. */
bool d2d_bus_init_loopback(void);
bool d2d_bus_quiet(void);
bool d2d_send(const CanFrame *f,int64_t deadline,int64_t *done);
bool d2d_send_read_retry(const CanFrame *f,int64_t deadline,int64_t *done);
uint32_t d2d_arbitration_recovered(void);
void d2d_print_arbitration(void);
bool d2d_pop(D2dRx *r);
bool d2d_wait(int64_t deadline); /* wait for RX/TX event or absolute deadline */
bool d2d_info(D2dBusInfo *out);
bool d2d_transport_ok(void);
/* Cumulative diagnostic event gate; does not change existing transport policy. */
bool d2d_no_error_events(void);
#endif
