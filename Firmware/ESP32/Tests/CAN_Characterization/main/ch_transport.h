#ifndef CH_TRANSPORT_H
#define CH_TRANSPORT_H
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    unsigned attempts, tx_successes, valid_reads, first_attempt_reads, recovered_reads;
    unsigned ack_errors, other_failures, optional_aborts;
    unsigned bit_errors, bit_recovered, expected_timeouts;
    int64_t max_transaction_us;
} ChStats;

typedef struct {uint32_t id;uint8_t len,data[8];int64_t us;} ChFrame;
typedef struct {uint32_t value,abort;uint8_t width;} ChReply;
bool ch_upload(uint16_t index,uint8_t sub,uint8_t width,bool optional,ChReply *reply,unsigned error_budget);
bool ch_wait_ms(unsigned ms);
bool ch_monitor_begin(void);
int ch_monitor_receive(ChFrame *frame);
bool ch_init(unsigned node);
void ch_enable_bit_candidate(void);
bool ch_timeout_probe(void);
bool ch_d04i(char selection);
bool ch_commission(char selection);
bool ch_watchdog(void);
bool ch_watchdog_alarm_pair(void);
bool ch_watchdog_recovery_pair(bool (*confirm)(void),bool candidate,bool phase_compare);
bool ch_watchdog_omission(bool (*confirm)(void));
bool ch_watchdog_probe_compare(bool (*confirm)(void),bool probe,unsigned slots);
bool ch_poll_idle(void);
bool ch_read(uint16_t index, uint32_t *value, unsigned error_budget);
void ch_summary(void);
ChStats ch_stats(void);
const char *ch_stop_reason(void);
#endif
