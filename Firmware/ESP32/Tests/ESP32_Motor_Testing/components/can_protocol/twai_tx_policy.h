#pragma once
#include <stdbool.h>
/* Pure ownership policy. Delivery certainty belongs to the protocol layer.
 * A failed matched callback may release ownership without proving that a
 * peer did not receive the frame. No automatic retry or replay. */
typedef enum {
    TWAI_TX_NOT_SUBMITTED, TWAI_TX_OWNED, TWAI_TX_RELEASED
} TwaiTxOwnership;
/* Discovery can open a new epoch, but only explicit recovery may reset
 * its health baseline. Even a transient error with TEC/REC back at zero
 * is evidence of an invalid receive/transaction history. */
static inline bool twai_epoch_history_clean(unsigned errors,unsigned states,
    unsigned driver_errors,unsigned base_errors,unsigned base_states,
    unsigned base_driver_errors,bool quarantine)
{
    return !quarantine && errors==base_errors && states==base_states &&
        driver_errors==base_driver_errors;
}
static inline bool twai_recovery_allowed(TwaiTxOwnership ownership,
    bool callback_queue_empty,bool driver_queue_empty,bool driver_idle,
    bool bus_off,bool callback_loss)
{
    return ownership!=TWAI_TX_OWNED && callback_queue_empty &&
        driver_queue_empty && !callback_loss && (driver_idle || bus_off);
}
