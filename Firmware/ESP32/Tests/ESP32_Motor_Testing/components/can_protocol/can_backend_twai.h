#ifndef CAN_BACKEND_TWAI_H
#define CAN_BACKEND_TWAI_H

#include "can_backend.h"

void can_twai_init(CanBackend *backend);
void can_twai_print_status(void);
/* Read-only diagnostic snapshot; not a motion authorization. */
bool can_twai_diag_clean(void);
/* Opt-in read-only epoch. Does not clear diagnostics or recover uncertain TX.
 * Caller must independently exclude outstanding/uncertain SDO exchanges. */
const char *can_twai_readonly_epoch_begin(void);
bool can_twai_readonly_epoch_clean(void);
/* Task context, single owner, no uncertain SDO exchange. */
void can_twai_readonly_report(void);
const char *can_twai_readonly_recover(void);

#endif