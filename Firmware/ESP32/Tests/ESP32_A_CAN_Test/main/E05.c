
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

#include "can_backend_twai.h"
#include "canopen_nmt.h"
#include "canopen_heartbeat.h"

#define NODE_ID 1
#define HEARTBEAT_TIMEOUT_MS 3000

/* ============== HEARTBEAT STATE ============== */

static const char *state_name(uint8_t state)
{
    switch (state) {

        case CANOPEN_HEARTBEAT_BOOTUP:
            return "BOOT-UP";

        case CANOPEN_HEARTBEAT_STOPPED:
            return "STOPPED";

        case CANOPEN_HEARTBEAT_OPERATIONAL:
            return "OPERATIONAL";

        case CANOPEN_HEARTBEAT_PRE_OPERATIONAL:
            return "PRE-OPERATIONAL";

        default:
            return "UNKNOWN";
    }
}

/* ============== RECEIVE QUEUE ============== */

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

/* ============== SEND NMT COMMAND ============== */

static bool send_nmt(
    CanBackend *backend,
    CanopenNmtCommand command)
{
    CanFrame frame = {0};

    if (!drain_rx(backend)) {
        return false;
    }

    if (!canopen_nmt_build(
            command, NODE_ID, &frame)) {

        printf("NMT BUILD FAIL\n");
        return false;
    }

    printf("TX: ID=0x%03X DLC=%u Data: %02X %02X\n",
           (unsigned)frame.id,
           (unsigned)frame.dlc,
           (unsigned)frame.data[0],
           (unsigned)frame.data[1]);

    if (can_backend_send(backend, &frame)
            != CAN_BACKEND_OK) {

        printf("NMT TX FAIL\n");
        return false;
    }

    return true;
}

/* ============== WAIT FOR HEARTBEAT ============== */

static bool wait_heartbeat(
    CanBackend *backend,
    uint8_t expected_state)
{
    int64_t start = esp_timer_get_time();

    while (esp_timer_get_time() - start <
           HEARTBEAT_TIMEOUT_MS * 1000LL) {

        CanFrame frame = {0};

        CanBackendResult result =
            can_backend_receive(backend, &frame);

        if (result == CAN_BACKEND_ERROR) {

            printf("RX BACKEND ERROR\n");
            return false;
        }

        if (result == CAN_BACKEND_OK) {

            CanopenHeartbeat heartbeat = {0};

            if (canopen_heartbeat_parse(
                    &frame, &heartbeat) &&
                heartbeat.node_id == NODE_ID) {

                printf(
                    "RX: ID=0x%03X Data=%02X | %s\n",
                    (unsigned)frame.id,
                    (unsigned)heartbeat.state,
                    state_name(heartbeat.state)
                );

                if (heartbeat.state == expected_state) {
                    return true;
                }
            }

        } else {
            vTaskDelay(1);
        }
    }

    printf("TIMEOUT: Expected %s\n",
           state_name(expected_state));

    return false;
}

/* ============== TEST RESULT ============== */

static unsigned report_result(bool ok)
{
    printf("Result: %s\n", ok ? "PASS" : "FAIL");

    return ok ? 1U : 0U;
}

/* ============== E05 TEST ============== */

static void run_e05(CanBackend *backend)
{
    unsigned passed = 0;

    printf("\n===== E05 TEST START =====\n");

    /* Test 1: Reset communication */

    printf("\nTest 1: NMT reset communication\n");

    bool ok =
        send_nmt(
            backend,
            CANOPEN_NMT_RESET_COMMUNICATION
        ) &&
        wait_heartbeat(
            backend,
            CANOPEN_HEARTBEAT_BOOTUP
        );

    passed += report_result(ok);

    if (!ok) {
        goto results;
    }

    /* Test 2: Pre-operational heartbeat */

    printf("\nTest 2: Pre-operational heartbeat\n");

    ok = wait_heartbeat(
        backend,
        CANOPEN_HEARTBEAT_PRE_OPERATIONAL
    );

    passed += report_result(ok);

    if (!ok) {
        goto results;
    }

    /* Test 3: Start motor node */

    printf("\nTest 3: NMT start node\n");

    ok =
        send_nmt(
            backend,
            CANOPEN_NMT_START
        ) &&
        wait_heartbeat(
            backend,
            CANOPEN_HEARTBEAT_OPERATIONAL
        );

    passed += report_result(ok);

    if (!ok) {
        goto results;
    }

    /* Test 4: Return to pre-operational */

    printf("\nTest 4: NMT pre-operational\n");

    ok =
        send_nmt(
            backend,
            CANOPEN_NMT_PRE_OPERATIONAL
        ) &&
        wait_heartbeat(
            backend,
            CANOPEN_HEARTBEAT_PRE_OPERATIONAL
        );

    passed += report_result(ok);

results:

    printf("\n===== E05 RESULTS =====\n");

    printf("Passed: %u/4\n", passed);

    printf("E05 NMT RESULT: %s\n",
           passed == 4 ? "PASS" : "FAIL");

    can_twai_print_status();

    printf("\nE05 COMPLETE\n");
}

/* ============== MAIN APPLICATION ============== */

void app_main(void)
{
    CanBackend backend = {0};

    can_twai_init(&backend);

    printf("\n============================\n");
    printf("ESP32 A - E05 CANopen Test\n");
    printf("Motor node ID: %d\n", NODE_ID);
    printf("r: Run NMT test\n");
    printf("s: Show CAN status\n");
    printf("============================\n");

    setvbuf(stdin, NULL, _IONBF, 0);

    while (1) {

        /* Prevent idle heartbeats filling RX queue. */

        if (!drain_rx(&backend)) {
            printf("Reset ESP32 A before retrying.\n");
            return;
        }

        int c = getchar();

        if (c == 'r') {
            run_e05(&backend);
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
