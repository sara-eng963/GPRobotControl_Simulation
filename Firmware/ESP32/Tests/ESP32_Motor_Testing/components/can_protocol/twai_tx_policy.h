#pragma once
#include <stdbool.h>
/* Pure ownership policy. Delivery certainty belongs to the protocol layer.
 * A failed matched callback may release ownership without proving that a
 * peer did not receive the frame. No automatic retry or replay. */
typedef enum {
    TWAI_TX_NOT_SUBMITTED, TWAI_TX_OWNED, TWAI_TX_RELEASED
} TwaiTxOwnership;
static inline bool twai_recovery_allowed(TwaiTxOwnership ownership,
    bool callback_queue_empty,bool driver_queue_empty,bool driver_idle,
    bool bus_off,bool callback_loss)
{
    return ownership!=TWAI_TX_OWNED && callback_queue_empty &&
        driver_queue_empty && !callback_loss && (driver_idle || bus_off);
}
