
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "can_types.h"
#include "canopen_sdo.h"
#include "avatar_m_pdo.h"
#include "avatar_m_registers.h"
#include "can_backend_twai.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

static unsigned passed = 0;
static unsigned total = 0;

/* ============== FRAME PRINTING ============== */

static void print_frame(
    const char *label,
    const CanFrame *frame)
{
    printf("%s: ID=0x%03X | DLC=%u | Data:",
           label,
           (unsigned)frame->id,
           (unsigned)frame->dlc);

    for (unsigned i = 0; i < frame->dlc && i < 8; i++) {
        printf(" %02X", (unsigned)frame->data[i]);
    }

    printf("\n");
}

/* ============== LIBRARY TEST ============== */

static void check_frame(
    const char *name,
    const CanFrame *frame,
    uint16_t expected_id,
    uint8_t expected_dlc,
    const uint8_t *expected_data)
{
    total++;

    bool ok =
        frame->id == expected_id &&
        frame->dlc == expected_dlc &&
        (expected_dlc == 0 ||
         memcmp(frame->data, expected_data,
                expected_dlc) == 0);

    printf("\n%s\n", name);

    print_frame("Frame", frame);

    printf("Result: %s\n", ok ? "PASS" : "FAIL");

    if (ok) {
        passed++;
    }
}

/* ============== BACKEND TEST ============== */

static void test_backend(CanBackend *backend)
{
    static uint32_t sequence = 0;
    unsigned matched = 0;

    printf("\n===== E04 BACKEND TEST =====\n");

    for (unsigned i = 0; i < 10; i++) {

        uint32_t seq = ++sequence;

        CanFrame tx = {
            .id = 0x321,
            .dlc = 8,
            .data = {
                (uint8_t)seq,
                (uint8_t)(seq >> 8),
                (uint8_t)(seq >> 16),
                (uint8_t)(seq >> 24),
                0xA5, 0x5A, 0xC3, 0x3C
            }
        };

        printf("\nTransaction %u/10\n", i + 1);

        print_frame("TX", &tx);

        int64_t start = esp_timer_get_time();

        if (can_backend_send(backend, &tx)
                != CAN_BACKEND_OK) {

            printf("TX: FAIL\n");
            break;
        }

        printf("TX completion: SUCCESS\n");

        CanFrame rx = {0};

        bool received = false;
        bool backend_error = false;

        while (esp_timer_get_time() - start < 100000) {

            CanBackendResult result =
                can_backend_receive(backend, &rx);

            if (result == CAN_BACKEND_OK) {
                received = true;
                break;
            }

            if (result == CAN_BACKEND_ERROR) {
                backend_error = true;
                break;
            }

            vTaskDelay(1);
        }

        /* Diagnose received frame */

        if (received) {

            print_frame("RX", &rx);

            if (rx.id != 0x322) {
                printf("Error: Wrong CAN ID\n");
            }

            if (rx.dlc != 8) {
                printf("Error: Wrong DLC\n");
            }

            if (rx.dlc == 8 &&
                memcmp(rx.data, tx.data, 8) != 0) {
                printf("Error: Wrong payload\n");
            }

        } else if (backend_error) {

            printf("RX: BACKEND ERROR\n");

        } else {

            printf("RX: NO REPLY RECEIVED\n");
        }

        bool ok =
            received &&
            rx.id == 0x322 &&
            rx.dlc == 8 &&
            memcmp(rx.data, tx.data, 8) == 0;

        printf("Result: %s\n", ok ? "PASS" : "FAIL");

        if (!ok) {
            break;
        }

        matched++;

        vTaskDelay(pdMS_TO_TICKS(100));
    }

    printf("\n===== E04 BACKEND RESULTS =====\n");

    printf("Matched replies: %u/10\n", matched);

    printf("RESULT: %s\n",
           matched == 10 ? "PASS" : "FAIL");

    can_twai_print_status();
}

/* ============== MAIN APPLICATION ============== */

void app_main(void)
{
    printf("\n============================\n");
    printf("E04 - CANopen Library Test\n");
    printf("============================\n");

    CanFrame frame = {0};

    /* Test 1: Read actual position */

    const uint8_t position_request[8] = {
        0x40, 0x64, 0x60, 0x00,
        0x00, 0x00, 0x00, 0x00
    };

    if (canopen_sdo_build_read(
            1,
            AVATAR_M_OD_POSITION_ACTUAL_VALUE,
            0,
            &frame)) {

        check_frame("SDO: Read position",
                    &frame, 0x601, 8,
                    position_request);
    } else {
        total++;
        printf("SDO position builder: FAIL\n");
    }

    /* Test 2: Read statusword */

    const uint8_t status_request[8] = {
        0x40, 0x41, 0x60, 0x00,
        0x00, 0x00, 0x00, 0x00
    };

    if (canopen_sdo_build_read(
            1,
            AVATAR_M_OD_STATUSWORD,
            0,
            &frame)) {

        check_frame("SDO: Read statusword",
                    &frame, 0x601, 8,
                    status_request);
    } else {
        total++;
        printf("SDO status builder: FAIL\n");
    }

    /* Test 3: Build target position command */

    const uint8_t target_data[4] = {
        0x64, 0x00, 0x00, 0x00
    };

    if (avatar_m_build_rpdo4(1, 100, &frame)) {

        check_frame("RPDO4: Target position 100",
                    &frame, 0x501, 4,
                    target_data);
    } else {
        total++;
        printf("RPDO4 builder: FAIL\n");
    }

    /* Test 4: Build SYNC frame */

    avatar_m_build_sync(&frame);

    check_frame("SYNC",
                &frame, 0x080, 0, NULL);

    printf("\n===== E04 LIBRARY RESULTS =====\n");

    printf("Passed: %u/%u\n", passed, total);

    printf("RESULT: %s\n",
           passed == total ? "PASS" : "FAIL");

    printf("No CAN frames transmitted.\n");

    /* Initialize physical CAN backend */

    CanBackend backend = {0};

    can_twai_init(&backend);

    printf("Backend interface: %s\n",
           can_backend_valid(&backend)
           ? "PASS" : "FAIL");

    can_twai_print_status();

    /* Manual serial commands */

    printf("\nr: Run backend test\n");
    printf("s: Show CAN status\n");

    while (1) {

        int c = getchar();

        if (c == 'r') {
            test_backend(&backend);
        }

        if (c == 's') {
            can_twai_print_status();
        }

        if (c == EOF) {
            clearerr(stdin);
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
