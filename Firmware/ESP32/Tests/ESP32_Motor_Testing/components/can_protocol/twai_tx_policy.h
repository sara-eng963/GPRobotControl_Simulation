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

/* Both failed single-shot and successful native retransmission may
 * leave a dirty RX epoch. Ownership and the attributed ACK history, not
 * a magic TEC of 8, determine whether isolated recovery can be tried. */
static inline bool twai_ack_recovery_eligible(bool confirmed,bool callback_success,
    bool pure_ack,unsigned events,unsigned driver_events,bool error_active,
    unsigned tec,unsigned rec)
{
    return confirmed==callback_success && pure_ack && events>0 &&
        (confirmed || events==1U) && events==driver_events &&
        error_active && tec>0 && !rec;
}

/* Only an already confirmed controller heartbeat may use the no-SDO
 * recovery route. Never use it for a motion frame or a failed completion. */
static inline bool twai_confirmed_heartbeat_recovery(bool native_retry,
    uint32_t id,unsigned dlc,const uint8_t *data,bool confirmed,bool callback_success,
    bool pure_ack,unsigned events,unsigned driver_events,bool error_active,
    unsigned tec,unsigned rec,bool no_sdo_history,bool before_deadline)
{
    return native_retry && data && id==0x77fU && dlc==1 && data[0]==5 &&
        confirmed && no_sdo_history && before_deadline &&
        twai_ack_recovery_eligible(confirmed,callback_success,pure_ack,events,
            driver_events,error_active,tec,rec);
}

/* Diagnostic-only native transport admits no enable, target, mode change,
 * RPDO/SYNC, NMT Start, address change or save. State qualification remains
 * the motor-service responsibility. */
static inline bool twai_native_isolated_frame(uint32_t id,unsigned dlc,const uint8_t *data)
{
    if(!data) return false;
    if(id==0) return dlc==2 && data[0]==0x80 && data[1]>=1 && data[1]<=126;
    if(id==0x77f) return dlc==1 && data[0]==5;
    if(!twai_sdo_request(id,dlc,data[0])) return false;
    if(data[0]==0x40) return true;
    unsigned i=(unsigned)data[1]|((unsigned)data[2]<<8), sub=data[3];
    uint32_t value=(uint32_t)data[4]|((uint32_t)data[5]<<8)|
        ((uint32_t)data[6]<<16)|((uint32_t)data[7]<<24);
    if(data[0]==0x2b && sub==0)
        return ((i==0x6040 || i==0x261c) && value==0) ||
            (i==0x261d && (value==3503 || value==7003)) ||
            (i==0x1017 && (value==100 || value==1000));
    if(data[0]==0x23)
        return (i==0x1016 && sub==1 && (value==0x007f03e8 || value==0x007f07d0)) ||
            (i==0x6081 && sub==0 && (value==0 || value==100)) ||
            (i==0x6083 && sub==0 && (value==100 || value==1000));
    return false;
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
