
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

#include "can_backend_twai.h"
#include "canopen_ids.h"
#include "canopen_nmt.h"
#include "canopen_heartbeat.h"
#include "canopen_sdo.h"
#include "avatar_m_pdo.h"
#include "avatar_m_registers.h"

#define NODE_ID 1
#define PDO_TIMEOUT_MS 500
#define HEARTBEAT_TIMEOUT_MS 3000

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

/* ============== TRANSMIT FRAME ============== */

static bool send_frame(
    CanBackend *backend,
    const CanFrame *frame)
{
    print_frame("TX", frame);

    if (can_backend_send(backend, frame)
            != CAN_BACKEND_OK) {

        printf("TX ERROR\n");
        return false;
    }

    return true;
}

/* ============== RECEIVE EXPECTED ID ============== */

static bool wait_frame(
    CanBackend *backend,
    uint16_t expected_id,
    uint32_t timeout_ms,
    CanFrame *frame)
{
    int64_t start = esp_timer_get_time();

    while (esp_timer_get_time() - start <
           timeout_ms * 1000LL) {

        CanBackendResult result =
            can_backend_receive(backend, frame);

        if (result == CAN_BACKEND_ERROR) {
            printf("RX BACKEND ERROR\n");
            return false;
        }

        if (result == CAN_BACKEND_OK) {

            if (frame->id == expected_id) {
                print_frame("RX", frame);
                return true;
            }

        } else {
            vTaskDelay(1);
        }
    }

    printf("TIMEOUT waiting for ID 0x%03X\n",
           (unsigned)expected_id);

    return false;
}

/* ============== NMT COMMAND ============== */

static bool set_nmt(
    CanBackend *backend,
    CanopenNmtCommand command,
    uint8_t expected_state)
{
    CanFrame tx = {0};
    CanFrame rx = {0};

    if (!drain_rx(backend) ||
        !canopen_nmt_build(command, NODE_ID, &tx) ||
        !send_frame(backend, &tx)) {
        return false;
    }

    int64_t start = esp_timer_get_time();

    while (esp_timer_get_time() - start <
           HEARTBEAT_TIMEOUT_MS * 1000LL) {

        CanBackendResult result =
            can_backend_receive(backend, &rx);

        if (result == CAN_BACKEND_ERROR) {
            return false;
        }

        if (result == CAN_BACKEND_OK) {

            CanopenHeartbeat heartbeat = {0};

            if (canopen_heartbeat_parse(
                    &rx, &heartbeat) &&
                heartbeat.node_id == NODE_ID &&
                heartbeat.state == expected_state) {

                print_frame("RX", &rx);
                return true;
            }

        } else {
            vTaskDelay(1);
        }
    }

    printf("NMT HEARTBEAT TIMEOUT\n");

    return false;
}

/* ============== SDO TRANSACTION ============== */

static bool sdo_exchange(
    CanBackend *backend,
    const CanFrame *request,
    CanopenSdoResponse *response)
{
    CanFrame rx = {0};

    if (!drain_rx(backend) ||
        !send_frame(backend, request) ||
        !wait_frame(
            backend,
            canopen_sdo_tx_id(NODE_ID),
            PDO_TIMEOUT_MS,
            &rx)) {
        return false;
    }

    if (!canopen_sdo_parse_response(
            NODE_ID, &rx, response)) {
        return false;
    }

    uint16_t index =
        (uint16_t)request->data[1] |
        ((uint16_t)request->data[2] << 8);

    return response->index == index &&
           response->subindex == request->data[3];
}

/* ============== SDO READ ============== */

static bool read_object(
    CanBackend *backend,
    uint16_t index,
    uint8_t size,
    uint32_t *value)
{
    CanFrame request = {0};
    CanopenSdoResponse response = {0};

    if (!canopen_sdo_build_read(
            NODE_ID, index, 0, &request) ||
        !sdo_exchange(
            backend, &request, &response)) {
        return false;
    }

    if (response.type != CANOPEN_SDO_RESPONSE_READ ||
        response.data_size != size) {
        return false;
    }

    *value = response.value;

    return true;
}

/* ============== MOTOR CONFIGURATION ============== */

static bool configure_motor(CanBackend *backend)
{
    CanFrame tx = {0};
    CanopenSdoResponse response = {0};

    printf("\nReset motor communication\n");

    if (!set_nmt(
            backend,
            CANOPEN_NMT_RESET_COMMUNICATION,
            CANOPEN_HEARTBEAT_BOOTUP)) {
        return false;
    }

    printf("\nConfigure interpolation mode 7\n");

    if (!canopen_sdo_build_write_u8(
            NODE_ID,
            AVATAR_M_OD_MODES_OF_OPERATION,
            0, 7, &tx) ||
        !sdo_exchange(backend, &tx, &response) ||
        response.type !=
            CANOPEN_SDO_RESPONSE_WRITE_OK) {
        return false;
    }

    uint32_t mode;

    if (!read_object(
            backend,
            AVATAR_M_OD_MODES_OF_OPERATION_DISPLAY,
            1, &mode) ||
        mode != 7) {
        return false;
    }

    printf("Mode 7 verified\n");

    printf("\nStart CANopen node\n");

    if (!set_nmt(
            backend,
            CANOPEN_NMT_START,
            CANOPEN_HEARTBEAT_OPERATIONAL)) {
        return false;
    }

    printf("Motor configuration: PASS\n");

    return true;
}

/* ============== PDO TEST ============== */

static bool test_pdo(
    CanBackend *backend,
    int32_t target,
    const uint8_t expected_data[4])
{
    CanFrame tx = {0};
    CanFrame rx = {0};

    AvatarMFeedback feedback = {0};

    uint32_t raw_position;
    uint32_t statusword;
    int32_t reference_position;

    /* Read reference feedback independently via SDO. */

    if (!read_object(
            backend, 0x6064, 4, &raw_position) ||
        !read_object(
            backend, 0x6041, 2, &statusword)) {
        return false;
    }

    memcpy(&reference_position,
           &raw_position,
           sizeof(reference_position));

    /* Build RPDO4 using original repository code. */

    if (!avatar_m_build_rpdo4(
            NODE_ID, target, &tx)) {
        return false;
    }

    if (tx.id != 0x501 ||
        tx.dlc != 4 ||
        memcmp(tx.data, expected_data, 4) != 0) {

        printf("RPDO4 ENCODING ERROR\n");
        return false;
    }

    printf("\nTarget position: %ld counts\n",
           (long)target);

    printf("RPDO4 encoding: PASS\n");

    if (!drain_rx(backend)) {
        return false;
    }

    /* Send target position. */

    int64_t start = esp_timer_get_time();

    if (!send_frame(backend, &tx)) {
        return false;
    }

    /* Receive TPDO4 before sending SYNC. */

    if (!wait_frame(
            backend,
            canopen_tpdo4_id(NODE_ID),
            PDO_TIMEOUT_MS,
            &rx)) {
        return false;
    }

    int64_t elapsed = esp_timer_get_time() - start;

    /* Decode using original repository parser. */

    if (rx.dlc != 6 ||
        !avatar_m_parse_tpdo4(
            NODE_ID, &rx, &feedback)) {

        printf("TPDO4 PARSING ERROR\n");
        return false;
    }

    printf("Actual position: %ld counts\n",
           (long)feedback.actual_position);

    printf("Statusword: 0x%04X\n",
           (unsigned)feedback.statusword);

    printf("Response time: %lld us\n",
           (long long)elapsed);

    if (feedback.actual_position != reference_position ||
        feedback.statusword != (uint16_t)statusword) {

        printf("TPDO4 / SDO feedback mismatch\n");
        return false;
    }

    printf("TPDO4 feedback verification: PASS\n");

    /* Release the cached target using SYNC. */

    avatar_m_build_sync(&tx);

    if (tx.id != 0x080 || tx.dlc != 0) {
        printf("SYNC ENCODING ERROR\n");
        return false;
    }

    if (!send_frame(backend, &tx)) {
        return false;
    }

    printf("SYNC transmission: PASS\n");

    vTaskDelay(pdMS_TO_TICKS(100));

    return true;
}

/* ============== E07 TEST RUNNER ============== */

static void run_e07(CanBackend *backend)
{
    unsigned passed = 0;

    printf("\n===== E07 TEST START =====\n");

    bool configured = configure_motor(backend);

    if (configured) {

        const struct {
            int32_t target;
            uint8_t expected[4];
        } tests[] = {
            { 100, {0x64, 0x00, 0x00, 0x00}},
            {-200, {0x38, 0xFF, 0xFF, 0xFF}},
            {   0, {0x00, 0x00, 0x00, 0x00}}
        };

        for (unsigned i = 0; i < 3; i++) {

            printf("\n----------------------------\n");
            printf("T%02u: PDO / SYNC cycle\n", i + 1);
            printf("----------------------------\n");

            bool ok = test_pdo(
                backend,
                tests[i].target,
                tests[i].expected);

            printf("Result: %s\n",
                   ok ? "PASS" : "FAIL");

            if (!ok) {
                break;
            }

            passed++;
        }
    }

    printf("\nReturn to pre-operational\n");

    bool stopped = set_nmt(
        backend,
        CANOPEN_NMT_PRE_OPERATIONAL,
        CANOPEN_HEARTBEAT_PRE_OPERATIONAL);

    printf("\n===== E07 RESULTS =====\n");

    printf("Motor configuration: %s\n",
           configured ? "PASS" : "FAIL");

    printf("PDO / SYNC cycles: %u/3\n", passed);

    printf("Return to pre-operational: %s\n",
           stopped ? "PASS" : "FAIL");

    printf("E07 CONTROLLER RESULT: %s\n",
           configured && passed == 3 && stopped
           ? "PASS" : "FAIL");

    can_twai_print_status();

    printf("\nE07 COMPLETE\n");
}


/* ============== MANUAL FAULT TESTING ============== */

static void print_manual_menu(void)
{
    printf("\n===== E07 SERIAL COMMANDS =====\n");

    printf("r: Run automated E07 test\n");
    printf("s: Show CAN status\n");

    printf("\n--- Manual PDO / SYNC Tests ---\n");

    printf("o: NMT Operational\n");
    printf("p: RPDO4 target +100, without SYNC\n");
    printf("n: RPDO4 target -200, without SYNC\n");
    printf("y: Send valid SYNC\n");
    printf("w: Send malformed RPDO4\n");
    printf("b: Send malformed SYNC\n");

    printf("h: Show command menu\n");

    printf("===============================\n");
}

static void manual_command(
    CanBackend *backend,
    int command)
{
    CanFrame tx = {0};
    bool built = false;

    printf("\n===== MANUAL TEST =====\n");

    switch (command) {

        case 'o':

            printf("NMT Operational\n");

            built = canopen_nmt_build(
                CANOPEN_NMT_START,
                NODE_ID,
                &tx
            );

            break;

        case 'p':

            printf("RPDO4: Target +100\n");
            printf("No automatic SYNC\n");

            built = avatar_m_build_rpdo4(
                NODE_ID,
                100,
                &tx
            );

            break;

        case 'n':

            printf("RPDO4: Target -200\n");
            printf("No automatic SYNC\n");

            built = avatar_m_build_rpdo4(
                NODE_ID,
                -200,
                &tx
            );

            break;

        case 'y':

            printf("Valid SYNC\n");

            avatar_m_build_sync(&tx);

            built = true;

            break;

        case 'w':

            printf("Malformed RPDO4\n");
            printf("Expected DLC=4, sending DLC=3\n");

            tx.id = 0x501;
            tx.dlc = 3;

            tx.data[0] = 0xFF;
            tx.data[1] = 0xFF;
            tx.data[2] = 0xFF;

            built = true;

            break;

        case 'b':

            printf("Malformed SYNC\n");
            printf("Expected DLC=0, sending DLC=1\n");

            tx.id = 0x080;
            tx.dlc = 1;
            tx.data[0] = 0x00;

            built = true;

            break;

        default:

            return;
    }

    if (!built) {

        printf("FRAME BUILD: FAIL\n");

        return;
    }

    /* Existing helper prints the transmitted frame.
       Backend waits for confirmed TX completion. */

    if (!send_frame(backend, &tx)) {

        printf("TX COMPLETION: FAIL\n");

        can_twai_print_status();

        return;
    }

    printf("TX COMPLETION: SUCCESS\n");

    printf("=======================\n");
}

/* ============== MANUAL RX MONITOR ============== */

static bool monitor_rx(CanBackend *backend)
{
    CanFrame rx = {0};

    while (1) {

        CanBackendResult result =
            can_backend_receive(backend, &rx);

        if (result == CAN_BACKEND_WOULD_BLOCK) {
            return true;
        }

        if (result == CAN_BACKEND_ERROR) {

            printf("RX BACKEND ERROR\n");

            return false;
        }

        /* Print every received frame in manual mode. */

        print_frame("RX", &rx);

        /* Decode heartbeat when applicable. */

        CanopenHeartbeat heartbeat = {0};

        if (canopen_heartbeat_parse(
                &rx, &heartbeat)) {

            printf("Heartbeat: Node=%u State=0x%02X\n",
                   (unsigned)heartbeat.node_id,
                   (unsigned)heartbeat.state);
        }

        /* Decode TPDO4 when applicable. */

        if (rx.id == canopen_tpdo4_id(NODE_ID) &&
            rx.dlc == 6) {

            AvatarMFeedback feedback = {0};

            if (avatar_m_parse_tpdo4(
                    NODE_ID, &rx, &feedback)) {

                printf("TPDO4 actual position: %ld\n",
                       (long)feedback.actual_position);

                printf("TPDO4 statusword: 0x%04X\n",
                       (unsigned)feedback.statusword);
            }
        }
    }
}


/* ============== MAIN APPLICATION ============== */

void app_main(void)
{
    CanBackend backend = {0};

    can_twai_init(&backend);

    printf("\n============================\n");
    printf("ESP32 A - E07 PDO / SYNC Test\n");
    printf("Motor node ID: %d\n", NODE_ID);
    printf("============================\n");

    print_manual_menu();

    setvbuf(stdin, NULL, _IONBF, 0);

    while (1) {

        /* Receive and display incoming frames.
           Do not silently discard them. */

        if (!monitor_rx(&backend)) {

            can_twai_print_status();

            printf("Reset ESP32 A before retrying\n");

            return;
        }

        int c = getchar();

        switch (c) {

            case 'r':
                run_e07(&backend);
                break;

            case 's':
                can_twai_print_status();
                break;

            case 'h':
                print_manual_menu();
                break;

            case 'o':
            case 'p':
            case 'n':
            case 'y':
            case 'w':
            case 'b':

                manual_command(&backend, c);

                break;

            case EOF:
                clearerr(stdin);
                break;

            default:
                break;
        }

        vTaskDelay(1);
    }
}
