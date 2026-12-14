/* DACK: single read-only no-ACK self-test probe, J2/node2 only.
 * Standalone diagnostic. No motion, heartbeat, NMT, writes, SYNC or retries.
 * TX success in self-test mode is NOT remote acknowledgement. */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "can_backend_twai.h"
#include "canopen_sdo.h"

#if TEST_NODE != 2 || TEST_JOINT != 2
#error "DACK currently reviewed only for J2/node2"
#endif

static unsigned prior_rx, after_rx, prior_hb, after_hb;
static bool drain_before(CanBackend *b)
{
    CanFrame f = {0};
    CanBackendResult r = can_backend_receive(b, &f);
    if (r == CAN_BACKEND_ERROR) return false;
    if (r == CAN_BACKEND_OK) {
        ++prior_rx;
        if (f.id == 0x702U && f.dlc == 1U) ++prior_hb;
        /* No stale SDO can be accepted as the probe response. */
        if (f.id >= 0x581U && f.id <= 0x5FFU) return false;
    } else {
        vTaskDelay(1);
    }
    return true;
}
void app_main(void)
{
    CanBackend b = {0};
    printf("\nDACK: one read-only SDO, self-test (ACK not required), J2/node2\n");
    printf("Confirm correct rated supply, independent continuous torque inhibition, secured unloaded fixture, sole active controller. No heartbeat, NMT, writes, SYNC, retries or motion. Enter r once to authorize.\n");
    can_twai_init(&b);
    if (!can_backend_valid(&b)) return;
    setvbuf(stdin, NULL, _IONBF, 0);
    for (;;) {
        if (!drain_before(&b)) goto blocked;
        int c = getchar();
        if (c == 'r') break;
        if (c == EOF) clearerr(stdin);
    }
    /* Drain for a fixed quiet SDO window; unrelated heartbeat traffic allowed. */
    int64_t end = esp_timer_get_time() + 500000;
    while (esp_timer_get_time() < end) {
        if (!drain_before(&b)) goto blocked;
    }
    CanFrame tx = {0}, rx = {0}, observed = {0};
    if (!canopen_sdo_build_read(2U, 0x6064U, 0U, &tx)) goto blocked;
    int64_t start = esp_timer_get_time();
    CanBackendResult sent = can_backend_send(&b, &tx);
    int64_t returned = esp_timer_get_time();
    bool got = false, rx_error = false;
    unsigned self_echo = 0;
    const char *reply_result = "NONE";
    uint32_t value = 0;
    end = returned + 50000;
    while (esp_timer_get_time() < end) {
        CanBackendResult r = can_backend_receive(&b, &rx);
        if (r == CAN_BACKEND_ERROR) { rx_error = true; break; }
        if (r == CAN_BACKEND_WOULD_BLOCK) { vTaskDelay(1); continue; }
        ++after_rx;
        if (rx.id == tx.id && rx.dlc == tx.dlc &&
            memcmp(rx.data, tx.data, tx.dlc) == 0) {
            ++self_echo;
            continue;
        }
        if (rx.id == 0x702U && rx.dlc == 1U) ++after_hb;
        if (rx.id < 0x581U || rx.id > 0x5FFU) continue;
        observed = rx;
        got = true;
        CanopenSdoResponse reply = {0};
        if (rx.id != 0x582U || !canopen_sdo_parse_response(2U, &rx, &reply)) {
            reply_result = "UNEXPECTED_OR_MALFORMED";
        } else if (reply.index != 0x6064U || reply.subindex != 0U) {
            reply_result = "WRONG_OBJECT";
        } else if (reply.type == CANOPEN_SDO_RESPONSE_ABORT) {
            reply_result = "SDO_ABORT";
            value = reply.abort_code;
        } else if (reply.type == CANOPEN_SDO_RESPONSE_READ && reply.data_size == 4U) {
            reply_result = "MATCHED_POSITION";
            value = reply.value;
        } else {
            reply_result = "WRONG_TYPE_OR_WIDTH";
        }
        break;
    }
    printf("DACK_ECHO,exact_request_matches=%u\n", self_echo);
    printf("DACK_PROBE,id=602,data=4064600000000000,submit_start_us=%" PRId64 ",return_us=%" PRId64 ",self_test_tx_success=%u\n", start, returned, sent == CAN_BACKEND_OK);
    printf("DACK_RX,prior=%u,prior_hb=%u,after=%u,after_hb=%u,rx_error=%u,reply=%s,value=0x%08" PRIX32 "\n",
           prior_rx, prior_hb, after_rx, after_hb, rx_error, reply_result, value);
    if (got) {
        printf("DACK_RESPONSE,id=%03X,dlc=%u,data=", (unsigned)observed.id, (unsigned)observed.dlc);
        for (unsigned i=0; i<observed.dlc && i<8U; ++i) printf("%02X", (unsigned)observed.data[i]);
        putchar('\n');
    }
    can_twai_print_status();
    printf("DACK COMPLETE: diagnostic evidence only; no normal-mode ACK qualification. No further TX.\n");
    return;
blocked:
    printf("DACK BLOCKED: stale SDO, RX fault or request construction failure; no probe sent.\n");
    can_twai_print_status();
}
