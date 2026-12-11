#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "can_backend_twai.h"
#include "canopen_sdo.h"
#include "canopen_ids.h"

/* Set to the node ID confirmed in Volume 2A before the lab build.
 * Zero deliberately prevents application transmissions. The copied TWAI
 * backend is fixed at 1 Mbit/s; verify the drive bitrate before use. */
#define D02_NODE_ID TEST_NODE
#define RESPONSE_TIMEOUT_US 50000LL
#define INTERVAL_US 100000LL
#define MAX_READS 111U
#define ALARM_BIT 0x0008U /* AVATAR statusword bit 3; verify against 2A. */

#if D02_NODE_ID > 127
#error "D02_NODE_ID must be 0 (blocked) or 1..127 (confirmed)"
#endif

typedef enum {
    READ_OK, READ_TIMEOUT, READ_ABORT, READ_WRONG, READ_MALFORMED,
    READ_BACKEND, READ_ALARM, READ_COUNT
} ReadResult;

static const char *const result_name[] = {
    "OK", "TIMEOUT", "ABORT", "WRONG_RESPONSE", "MALFORMED",
    "BACKEND_ERROR", "DRIVE_ALARM"
};

typedef struct {
    uint16_t index;
    uint8_t width;
    unsigned attempted;
    unsigned counts[READ_COUNT];
    int64_t latency[MAX_READS];
} ObjectStats;

static ObjectStats pos = {.index = 0x6064, .width = 4};
static ObjectStats status = {.index = 0x6041, .width = 2};
static unsigned seq;
static unsigned unrelated;

/* These are software-observed times, not ISR or wire timestamps. */
static void log_frame(const char *event, int64_t time_us,
                      unsigned sequence, const CanFrame *f)
{
    printf("FRAME,%u,%" PRId64 ",%s,0x%03X,%u,", sequence,
           time_us, event, (unsigned)f->id, (unsigned)f->dlc);
    for (unsigned i = 0; i < f->dlc && i < 8; ++i) {
        printf("%02X", (unsigned)f->data[i]);
    }
    putchar('\n');
}

/* Drain unrelated traffic during the idle interval. Any SDO response
 * outside a transaction is unexpected: fail closed rather than reuse it. */
static bool idle_until(CanBackend *b, int64_t deadline)
{
    do {
        CanFrame f = {0};
        CanBackendResult r = can_backend_receive(b, &f);
        if (r == CAN_BACKEND_ERROR) return false;
        if (r == CAN_BACKEND_OK) {
            if (f.id >= 0x581U && f.id <= 0x5FFU) {
                log_frame("UNEXPECTED_IDLE_SDO", esp_timer_get_time(), seq, &f);
                return false;
            }
            ++unrelated;
        } else if (esp_timer_get_time() < deadline) {
            vTaskDelay(1);
        }
    } while (esp_timer_get_time() < deadline);
    return true;
}

static bool read_one(CanBackend *b, ObjectStats *s, const char *phase)
{
    CanFrame tx = {0}, rx = {0};
    CanopenSdoResponse reply = {0};
    ReadResult result = READ_BACKEND;
    int64_t start = 0, tx_done = 0, rx_time = 0;
    bool got_frame = false;
    uint32_t value = 0, abort_code = 0;
    unsigned this_seq = ++seq;
    ++s->attempted;

    if (!canopen_sdo_build_read(D02_NODE_ID, s->index, 0, &tx)) goto finish;
    start = esp_timer_get_time();
    if (can_backend_send(b, &tx) != CAN_BACKEND_OK) goto finish;
    tx_done = esp_timer_get_time(); /* backend waits for TX-success event */

    result = READ_TIMEOUT;
    while (esp_timer_get_time() - tx_done < RESPONSE_TIMEOUT_US) {
        CanBackendResult r = can_backend_receive(b, &rx);
        if (r == CAN_BACKEND_ERROR) { result = READ_BACKEND; break; }
        if (r == CAN_BACKEND_WOULD_BLOCK) { vTaskDelay(1); continue; }
        int64_t observed = esp_timer_get_time();
        if (rx.id < 0x581U || rx.id > 0x5FFU) { ++unrelated; continue; }
        got_frame = true;
        rx_time = observed;
        if (rx.id != canopen_sdo_tx_id(D02_NODE_ID)) {
            result = READ_WRONG; break;
        }
        if (!canopen_sdo_parse_response(D02_NODE_ID, &rx, &reply)) {
            result = READ_MALFORMED; break;
        }
        if (reply.index != s->index || reply.subindex != 0) {
            result = READ_WRONG; break;
        }
        if (reply.type == CANOPEN_SDO_RESPONSE_ABORT) {
            abort_code = reply.abort_code; result = READ_ABORT; break;
        }
        if (reply.type != CANOPEN_SDO_RESPONSE_READ || reply.data_size != s->width) {
            result = READ_MALFORMED; break;
        }
        value = reply.value;
        if (rx_time - tx_done >= RESPONSE_TIMEOUT_US) { result = READ_TIMEOUT; break; }
        result = (s->index == 0x6041U && (value & ALARM_BIT)) ? READ_ALARM : READ_OK;
        break;
    }

finish:
    if (result == READ_OK) s->latency[s->counts[READ_OK]] = rx_time - tx_done;
    ++s->counts[result];
    if (start) log_frame("TX_REQUEST", start, this_seq, &tx);
    if (tx_done) log_frame("TX_DONE_OBSERVED", tx_done, this_seq, &tx);
    if (got_frame) log_frame("RX_OBSERVED", rx_time, this_seq, &rx);
    printf("READ,%u,%s,0x%04X,%s,", this_seq, phase, (unsigned)s->index, result_name[result]);
    if (result == READ_OK || result == READ_ALARM) {
        if (s->index == 0x6064U) {
            int32_t signed_pos;
            memcpy(&signed_pos, &value, sizeof(signed_pos));
            printf("%" PRId32, signed_pos);
        } else printf("0x%04" PRIX32, value);
    }
    printf(",0x%08" PRIX32 ",", abort_code);
    if (rx_time && tx_done) printf("%" PRId64, rx_time - tx_done);
    putchar('\n');
    if (result != READ_OK) return false;
    return idle_until(b, start + INTERVAL_US);
}

static int compare_i64(const void *a, const void *b)
{
    int64_t x = *(const int64_t *)a, y = *(const int64_t *)b;
    return (x > y) - (x < y);
}

static void print_summary(ObjectStats *s)
{
    unsigned n = s->counts[READ_OK];
    printf("\nOBJECT 0x%04X: %u/%u valid\n", (unsigned)s->index, n, s->attempted);
    for (unsigned i = 1; i < READ_COUNT; ++i) printf("%s: %u\n", result_name[i], s->counts[i]);
    if (!n) return;
    qsort(s->latency, n, sizeof(s->latency[0]), compare_i64);
    int64_t med = (s->latency[(n-1)/2] + s->latency[n/2]) / 2;
    unsigned p99 = (99U*n + 99U)/100U - 1U;
    printf("Observed reply latency us: min=%" PRId64 " median=%" PRId64
           " p99=%" PRId64 " max=%" PRId64 "\n",
           s->latency[0], med, s->latency[p99], s->latency[n-1]);
}

void app_main(void)
{
    CanBackend backend = {0};
    can_twai_init(&backend);
    printf("\n===== D02: READ-ONLY SDO =====\n");
    printf("Node: %u; CAN bitrate fixed at 1 Mbit/s\n", (unsigned)D02_NODE_ID);
    printf("No NMT, SDO writes, PDO commands or SYNC.\n");
    if (!canopen_node_id_valid(D02_NODE_ID) || !can_backend_valid(&backend)) {
        printf("D02 BLOCKED: configure confirmed node ID and verify backend.\n");
        return;
    }
    printf("Verify 2A results, bitrate, motion inhibition and independent stop.\n");
    printf("Enter r to run once; reset after any result.\n");
    setvbuf(stdin, NULL, _IONBF, 0);
    for (;;) {
        if (!idle_until(&backend, esp_timer_get_time() + 1000)) {
            printf("D02 BLOCKED: unexpected SDO or RX backend error.\n");
            return;
        }
        int c = getchar();
        if (c == 'r') break;
        if (c == EOF) clearerr(stdin);
        vTaskDelay(1);
    }
    printf("FRAME,seq,t_us,event,id,dlc,data_hex\n");
    printf("READ,seq,phase,index,result,value,abort_code,observed_reply_us\n");
    const unsigned stages[] = {1, 10, 100};
    const char *const names[] = {"INITIAL", "10_READS", "100_READS"};
    bool ok = true;
    for (unsigned p = 0; p < 3 && ok; ++p) {
        for (unsigned i = 0; i < stages[p]; ++i) {
            if (!read_one(&backend, &pos, names[p]) ||
                !read_one(&backend, &status, names[p])) { ok = false; break; }
        }
        printf("PHASE %s: %s\n", names[p], ok ? "PASS" : "FAIL");
        if (p == 0 && ok) {
            printf("Compare initial values with current 2A reference. Enter c to continue or any other non-newline key to stop.\n");
            for (;;) {
                if (!idle_until(&backend, esp_timer_get_time() + 1000)) { ok = false; break; }
                int c = getchar();
                if (c == 'c') break;
                if (c == EOF) clearerr(stdin);
                else if (c != '\r' && c != '\n') { ok = false; break; }
                vTaskDelay(1);
            }
        }
    }
    print_summary(&pos);
    print_summary(&status);
    printf("Unrelated frames discarded: %u\n", unrelated);
    can_twai_print_status();
    printf("D02 COMMUNICATION: %s\n", ok && pos.counts[READ_OK] == MAX_READS &&
           status.counts[READ_OK] == MAX_READS ? "PASS" : "FAIL/STOPPED");
    printf("D02 laboratory acceptance: pending operator comparison and physical observations.\n");
}
