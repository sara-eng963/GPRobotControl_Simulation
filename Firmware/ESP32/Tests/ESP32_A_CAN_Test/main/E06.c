
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

#include "can_backend_twai.h"
#include "canopen_ids.h"
#include "canopen_sdo.h"
#include "canopen_nmt.h"
#include "avatar_m_registers.h"

#define NODE_ID          1
#define MISSING_NODE_ID  126
#define SDO_TIMEOUT_MS   500
#define TEST_COUNT       7

typedef enum {
    SDO_OK,
    SDO_TIMEOUT,
    SDO_ERROR
} SdoResult;

/* ============== FRAME PRINTING ============== */

static void print_frame(
    const char *label,
    const CanFrame *frame)
{
    printf("%s: ID=0x%03X DLC=%u Data:",
           label,
           (unsigned)frame->id,
           (unsigned)frame->dlc);

    for (unsigned i = 0; i < frame->dlc && i < 8; i++) {
        printf(" %02X", (unsigned)frame->data[i]);
    }

    printf("\n");
}

/* ============== DRAIN RX QUEUE ============== */

static bool drain_rx(CanBackend *backend)
{
    CanFrame frame;

    while (1) {

        CanBackendResult result =
            can_backend_receive(backend, &frame);

        if (result == CAN_BACKEND_WOULD_BLOCK) {
            return true;
        }

        if (result == CAN_BACKEND_ERROR) {
            printf("RX BACKEND ERROR\n");
            return false;
        }
    }
}

/* ============== SDO TRANSACTION ============== */

static SdoResult sdo_transaction(
    CanBackend *backend,
    uint8_t node_id,
    const CanFrame *request,
    CanopenSdoResponse *response)
{
    if (!drain_rx(backend)) {
        return SDO_ERROR;
    }

    print_frame("TX", request);

    uint16_t expected_index =
        (uint16_t)request->data[1] |
        ((uint16_t)request->data[2] << 8);

    uint8_t expected_subindex = request->data[3];

    int64_t start = esp_timer_get_time();

    if (can_backend_send(backend, request)
            != CAN_BACKEND_OK) {

        printf("SDO TX ERROR\n");
        return SDO_ERROR;
    }

    while (esp_timer_get_time() - start <
           SDO_TIMEOUT_MS * 1000LL) {

        CanFrame rx = {0};

        CanBackendResult result =
            can_backend_receive(backend, &rx);

        if (result == CAN_BACKEND_ERROR) {
            printf("RX BACKEND ERROR\n");
            return SDO_ERROR;
        }

        if (result == CAN_BACKEND_WOULD_BLOCK) {
            vTaskDelay(1);
            continue;
        }

        /* Ignore heartbeat and unrelated CAN frames. */

        if (rx.id != canopen_sdo_tx_id(node_id)) {
            continue;
        }

        print_frame("RX", &rx);

        if (!canopen_sdo_parse_response(
                node_id, &rx, response)) {

            printf("INVALID SDO RESPONSE\n");
            return SDO_ERROR;
        }

        if (response->index != expected_index ||
            response->subindex != expected_subindex) {

            printf("SDO OBJECT MISMATCH\n");
            return SDO_ERROR;
        }

        printf("Response time: %lld us\n",
               (long long)(esp_timer_get_time() - start));

        return SDO_OK;
    }

    printf("SDO TIMEOUT after %d ms\n",
           SDO_TIMEOUT_MS);

    return SDO_TIMEOUT;
}

/* ============== SDO READ ============== */

static bool sdo_read(
    CanBackend *backend,
    uint16_t index,
    uint8_t subindex,
    uint8_t expected_size,
    uint32_t *value)
{
    CanFrame request = {0};
    CanopenSdoResponse response = {0};

    if (!canopen_sdo_build_read(
            NODE_ID, index, subindex, &request)) {
        return false;
    }

    if (sdo_transaction(
            backend, NODE_ID,
            &request, &response) != SDO_OK) {
        return false;
    }

    if (response.type != CANOPEN_SDO_RESPONSE_READ ||
        response.data_size != expected_size) {

        printf("Unexpected SDO response type or size\n");
        return false;
    }

    *value = response.value;

    printf("Decoded value: %lu (0x%08lX)\n",
           (unsigned long)*value,
           (unsigned long)*value);

    return true;
}

/* ============== SDO WRITE ============== */

static bool sdo_write(
    CanBackend *backend,
    uint16_t index,
    uint8_t size,
    uint32_t value)
{
    CanFrame request = {0};
    CanopenSdoResponse response = {0};

    bool built = false;

    if (size == 1) {

        built = canopen_sdo_build_write_u8(
            NODE_ID, index, 0,
            (uint8_t)value, &request);

    } else if (size == 2) {

        built = canopen_sdo_build_write_u16(
            NODE_ID, index, 0,
            (uint16_t)value, &request);
    }

    if (!built) {
        return false;
    }

    if (sdo_transaction(
            backend, NODE_ID,
            &request, &response) != SDO_OK) {
        return false;
    }

    if (response.type !=
        CANOPEN_SDO_RESPONSE_WRITE_OK) {

        printf("SDO WRITE NOT ACKNOWLEDGED\n");
        return false;
    }

    printf("SDO WRITE ACKNOWLEDGED\n");

    return true;
}

/* ============== T01: IDENTITY ============== */

static bool test_identity(CanBackend *backend)
{
    uint32_t value;

    printf("\nVendor ID\n");

    if (!sdo_read(backend, 0x1018, 1, 4, &value) ||
        value != AVATAR_M_EXPECTED_VENDOR_ID) {
        return false;
    }

    printf("\nProduct code\n");

    if (!sdo_read(backend, 0x1018, 2, 4, &value) ||
        value != AVATAR_M_EXPECTED_PRODUCT_CODE) {
        return false;
    }

    printf("\nVersion\n");

    if (!sdo_read(backend, 0x1018, 3, 4, &value) ||
        value != AVATAR_M_EXPECTED_VERSION) {
        return false;
    }

    return true;
}

/* ============== T02: POSITION ============== */

static bool test_position(CanBackend *backend)
{
    uint32_t raw;

    if (!sdo_read(
            backend, 0x6064, 0, 4, &raw)) {
        return false;
    }

    int32_t position;

    memcpy(&position, &raw, sizeof(position));

    printf("Actual position: %ld raw counts\n",
           (long)position);

    return true;
}

/* ============== T03: STATUSWORD ============== */

static bool test_statusword(CanBackend *backend)
{
    uint32_t value;

    if (!sdo_read(
            backend, 0x6041, 0, 2, &value)) {
        return false;
    }

    printf("Motor statusword: 0x%04X\n",
           (unsigned)value);

    return true;
}

/* ============== T04: OPERATING MODE ============== */

static bool test_mode(CanBackend *backend)
{
    uint32_t value;

    /* Mode 7: Interpolated position */

    if (!sdo_write(backend, 0x6060, 1, 7)) {
        return false;
    }

    if (!sdo_read(
            backend, 0x6060, 0, 1, &value) ||
        value != 7) {
        return false;
    }

    if (!sdo_read(
            backend, 0x6061, 0, 1, &value) ||
        value != 7) {
        return false;
    }

    printf("Interpolated position mode verified\n");

    return true;
}

/* ============== T05: HEARTBEAT PERIOD ============== */

static bool test_heartbeat_period(CanBackend *backend)
{
    uint32_t original;
    uint32_t actual;

    if (!sdo_read(
            backend, 0x1017, 0, 2, &original)) {
        return false;
    }

    printf("Original heartbeat: %lu ms\n",
           (unsigned long)original);

    uint32_t target =
        original == 500 ? 1000 : 500;

    if (!sdo_write(
            backend, 0x1017, 2, target)) {
        return false;
    }

    if (!sdo_read(
            backend, 0x1017, 0, 2, &actual)) {
        return false;
    }

    bool matched = actual == target;

    printf("Restoring original heartbeat period\n");

    if (!sdo_write(
            backend, 0x1017, 2, original)) {
        return false;
    }

    if (!sdo_read(
            backend, 0x1017, 0, 2, &actual)) {
        return false;
    }

    return matched && actual == original;
}

/* ============== T06: EXPECTED ABORT ============== */

static bool test_abort(CanBackend *backend)
{
    CanFrame request = {0};
    CanopenSdoResponse response = {0};

    if (!canopen_sdo_build_read(
            NODE_ID, 0xFFFF, 0, &request)) {
        return false;
    }

    if (sdo_transaction(
            backend, NODE_ID,
            &request, &response) != SDO_OK) {
        return false;
    }

    printf("Abort code: 0x%08lX\n",
           (unsigned long)response.abort_code);

    return
        response.type == CANOPEN_SDO_RESPONSE_ABORT &&
        response.abort_code == 0x06020000UL;
}

/* ============== T07: EXPECTED TIMEOUT ============== */

static bool test_timeout(CanBackend *backend)
{
    CanFrame request = {0};
    CanopenSdoResponse response = {0};

    if (!canopen_sdo_build_read(
            MISSING_NODE_ID,
            0x6064, 0, &request)) {
        return false;
    }

    SdoResult result = sdo_transaction(
        backend,
        MISSING_NODE_ID,
        &request,
        &response);

    return result == SDO_TIMEOUT;
}

/* ============== E06 TEST RUNNER ============== */

static void run_e06(CanBackend *backend)
{
    unsigned passed = 0;

    printf("\n===== E06 TEST START =====\n");

    /* Keep the emulator in pre-operational state. */

    CanFrame nmt = {0};

    if (!drain_rx(backend) ||
        !canopen_nmt_build(
            CANOPEN_NMT_PRE_OPERATIONAL,
            NODE_ID, &nmt) ||
        can_backend_send(backend, &nmt)
            != CAN_BACKEND_OK) {

        printf("NMT initialization failed\n");
        goto results;
    }

    vTaskDelay(pdMS_TO_TICKS(100));

    const struct {
        const char *name;
        bool (*run)(CanBackend *);
    } tests[] = {

        {"T01: Motor identity", test_identity},
        {"T02: Actual position", test_position},
        {"T03: Statusword", test_statusword},
        {"T04: Operating mode", test_mode},
        {"T05: Heartbeat period", test_heartbeat_period},
        {"T06: Expected SDO abort", test_abort},
        {"T07: Expected SDO timeout", test_timeout}
    };

    for (unsigned i = 0; i < TEST_COUNT; i++) {

        printf("\n----------------------------\n");
        printf("%s\n", tests[i].name);
        printf("----------------------------\n");

        bool ok = tests[i].run(backend);

        printf("\nResult: %s\n",
               ok ? "PASS" : "FAIL");

        if (!ok) {
            printf("Stopping test sequence\n");
            break;
        }

        passed++;

        vTaskDelay(pdMS_TO_TICKS(50));
    }

results:

    printf("\n===== E06 RESULTS =====\n");

    printf("Passed: %u/%d\n",
           passed, TEST_COUNT);

    printf("E06 SDO RESULT: %s\n",
           passed == TEST_COUNT ? "PASS" : "FAIL");

    can_twai_print_status();

    printf("\nE06 COMPLETE\n");
}

/* ============== MAIN APPLICATION ============== */

void app_main(void)
{
    CanBackend backend = {0};

    can_twai_init(&backend);

    printf("\n============================\n");
    printf("ESP32 A - E06 SDO Test\n");
    printf("Motor node ID: %d\n", NODE_ID);
    printf("r: Run SDO test\n");
    printf("s: Show CAN status\n");
    printf("============================\n");

    setvbuf(stdin, NULL, _IONBF, 0);

    while (1) {

        if (!drain_rx(&backend)) {
            printf("Reset ESP32 A before retrying\n");
            return;
        }

        int c = getchar();

        if (c == 'r') {
            run_e06(&backend);
        }

        if (c == 's') {
            can_twai_print_status();
        }

        if (c == EOF) {
            clearerr(stdin);
        }

        vTaskDelay(1);
    }
}
