#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Isolated SDO recovery may discard only one matching orphan, never use its value. */
static inline bool twai_sdo_request(uint32_t id, unsigned dlc, uint8_t cmd)
{
    return id>=0x601U && id<=0x67eU && dlc==8U &&
        (cmd==0x40U || cmd==0x2fU || cmd==0x2bU || cmd==0x23U);
}
static inline bool twai_sdo_discard_matches(uint32_t req_id,unsigned req_dlc,const uint8_t *req,
                                           uint32_t rx_id,unsigned rx_dlc,const uint8_t *rx)
{
    if(!req || !rx || !twai_sdo_request(req_id,req_dlc,req[0]) ||
       rx_id!=req_id-0x80U || rx_dlc!=8U ||
       rx[1]!=req[1] || rx[2]!=req[2] || rx[3]!=req[3]) return false;
    return req[0]==0x40U ? (rx[0]==0x43U || rx[0]==0x47U || rx[0]==0x4bU || rx[0]==0x4fU) : rx[0]==0x60U;
}
static inline bool twai_sdo_disposal_qualified(unsigned stale,unsigned matched)
{
    return stale==matched && stale<=1U;
}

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
