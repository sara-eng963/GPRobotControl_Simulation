#ifndef CAN_BACKEND_TWAI_H
#define CAN_BACKEND_TWAI_H

#include "can_backend.h"

void can_twai_init(CanBackend *backend);
void can_twai_print_status(void);
/* Read-only diagnostic snapshot; not a motion authorization. */
bool can_twai_diag_clean(void);
/* Native diagnostic retry is never qualified for motion. */
bool can_twai_motion_transport_qualified(void);
/* Native diagnostic idle heartbeat only; requires no outstanding SDO. */
const char *can_twai_recover_idle_heartbeat(void);
/* Opt-in read-only epoch. Does not clear diagnostics or recover uncertain TX.
 * Caller must independently exclude outstanding/uncertain SDO exchanges. */
const char *can_twai_readonly_epoch_begin(void);
bool can_twai_readonly_epoch_clean(void);
/* Task context, single owner, no uncertain SDO exchange. */
void can_twai_readonly_report(void);
const char *can_twai_readonly_recover(void);
/* Scoped initialization recovery; exact failed request; no replay. */
const char *can_twai_recover_isolated_sdo(const CanFrame *request);

/* Studio real-time candidate API. Software ISR timestamps, absolute deadline. */
CanBackendResult can_twai_receive_timed(CanFrame *frame, int64_t *rx_us);
CanBackendResult can_twai_send_deadline(const CanFrame *frame, int64_t deadline_us, int64_t *done_us);

#endif
