#ifndef CH_RETRY_POLICY_H
#define CH_RETRY_POLICY_H
#include <stdbool.h>
#include <stdint.h>

#define CH_MAX_ATTEMPTS 3U
#define CH_MAX_TEC 24U
#define CH_ACK_FLAG 0x10U
#define CH_TX_QUEUE_DEPTH 1U

typedef struct {
    uint32_t state, tec, rec, bus_errors, events, rx_drops, tx_drops, error_drops, tx_free;
} ChHealth;

static inline bool ch_healthy(ChHealth h) {
    return h.state == 0U && h.tec <= CH_MAX_TEC && h.rec == 0U &&
           !h.rx_drops && !h.tx_drops && !h.error_drops &&
           h.tx_free == CH_TX_QUEUE_DEPTH && h.bus_errors == h.events;
}

static inline bool ch_no_new_error(ChHealth a, ChHealth b) {
    return ch_healthy(a) && ch_healthy(b) && b.bus_errors == a.bus_errors &&
           b.events == a.events && b.tec <= a.tec;
}

static inline bool ch_ack_retry_allowed(ChHealth a, ChHealth b,
                                       uint32_t flags, bool matching_callback,
                                       unsigned attempt, unsigned used, unsigned budget) {
    return ch_healthy(a) && ch_healthy(b) && matching_callback &&
           flags == CH_ACK_FLAG && b.bus_errors == a.bus_errors + 1U &&
           b.events == a.events + 1U && b.tec == a.tec + 8U &&
           attempt < CH_MAX_ATTEMPTS && used < budget;
}
/* Extended diagnostics only: one pure bit-error retry per run.
 * Same strict counter/callback requirements as ACK policy. */
#define CH_BIT_FLAG 0x02U
static inline bool ch_bit_retry_allowed(ChHealth a, ChHealth b,
                                       uint32_t flags, bool matching_callback,
                                       unsigned attempt, unsigned bit_errors,
                                       unsigned total_errors, unsigned budget) {
    return ch_healthy(a) && ch_healthy(b) && matching_callback &&
           flags == CH_BIT_FLAG && a.tec == 0U && b.tec == 8U &&
           b.bus_errors == a.bus_errors + 1U && b.events == a.events + 1U &&
           attempt == 1U && bit_errors == 1U && total_errors < budget;
}
#endif
