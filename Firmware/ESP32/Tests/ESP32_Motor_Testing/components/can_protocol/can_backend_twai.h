#ifndef CAN_BACKEND_TWAI_H
#define CAN_BACKEND_TWAI_H

#include "can_backend.h"

void can_twai_init(CanBackend *backend);
void can_twai_print_status(void);
/* Read-only diagnostic snapshot; not a motion authorization. */
bool can_twai_diag_clean(void);

#endif