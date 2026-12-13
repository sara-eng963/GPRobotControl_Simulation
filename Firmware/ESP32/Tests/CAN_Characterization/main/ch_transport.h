#ifndef CH_TRANSPORT_H
#define CH_TRANSPORT_H
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    unsigned attempts, tx_successes, valid_reads, first_attempt_reads, recovered_reads;
    unsigned ack_errors, other_failures;
    int64_t max_transaction_us;
} ChStats;

bool ch_init(unsigned node);
bool ch_poll_idle(void);
bool ch_read(uint16_t index, uint32_t *value, unsigned error_budget);
void ch_summary(void);
ChStats ch_stats(void);
const char *ch_stop_reason(void);
#endif
