
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "w25q512jv_flash.h"
#include "esp32_spi_bus.h"

#define FLASH_SIZE  0x1000000U
#define SECTOR_SIZE 4096U
#define PAGE_SIZE   256U
#define TEST_COUNT  6U

static const uint32_t addresses[TEST_COUNT] = {
    0x000000U,
    0x100000U,
    0x400000U,
    0x800000U,
    0xC00000U,
    0xFFF000U
};

static uint8_t expected[PAGE_SIZE];
static uint8_t readback[PAGE_SIZE];

static void generate_pattern(unsigned index)
{
    for (unsigned i = 0; i < PAGE_SIZE; i++)
    {
        expected[i] =
            (uint8_t)(index * 37U + i);
    }
}

void app_main(void)
{
    printf("\n");
    printf("=================================\n");
    printf(" M04 - FLASH ADDRESSING TEST\n");
    printf("=================================\n");

    W25Q512JVBus bus = {0};
    W25Q512JV flash = {0};

    if (!esp32_spi_bus_make(&bus) ||
        !w25q512jv_init(&flash, &bus))
    {
        printf("Flash initialization: FAIL\n");
        return;
    }

    printf("Flash initialization: PASS\n");
    printf("Flash capacity: %u bytes\n", FLASH_SIZE);

    /* Phase 1: Erase distributed sectors. */

    printf("\n--- Distributed sector erase ---\n");

    for (unsigned i = 0; i < TEST_COUNT; i++)
    {
        bool ok = w25q512jv_erase_sector(
            &flash, addresses[i]);

        printf("Erase 0x%06lX: %s\n",
               (unsigned long)addresses[i],
               ok ? "PASS" : "FAIL");

        if (!ok)
        {
            printf("M04 FINAL RESULT: FAIL\n");
            return;
        }
    }

    /* Phase 2: Write unique patterns.
       Complete ALL writes before verification
       so that address aliasing can be detected. */

    printf("\n--- Unique address patterns ---\n");

    for (unsigned i = 0; i < TEST_COUNT; i++)
    {
        generate_pattern(i);

        bool ok = w25q512jv_program_page(
            &flash,
            addresses[i],
            expected,
            PAGE_SIZE);

        printf("Write 0x%06lX: %s\n",
               (unsigned long)addresses[i],
               ok ? "PASS" : "FAIL");

        if (!ok)
        {
            printf("M04 FINAL RESULT: FAIL\n");
            return;
        }
    }

    /* Phase 3: Test the final physical page. */

    printf("\n--- Last physical page ---\n");

    memset(expected, 0x5A, PAGE_SIZE);

    bool last_page_written =
        w25q512jv_program_page(
            &flash,
            FLASH_SIZE - PAGE_SIZE,
            expected,
            PAGE_SIZE);

    printf("Write 0xFFFF00: %s\n",
           last_page_written ? "PASS" : "FAIL");

    if (!last_page_written)
    {
        printf("M04 FINAL RESULT: FAIL\n");
        return;
    }

    /* Phase 4: Verify address independence. */

    printf("\n--- Address independence ---\n");

    unsigned addresses_passed = 0;

    for (unsigned i = 0; i < TEST_COUNT; i++)
    {
        generate_pattern(i);

        bool ok = w25q512jv_read(
            &flash,
            addresses[i],
            readback,
            PAGE_SIZE);

        bool matched = ok &&
            memcmp(expected, readback, PAGE_SIZE) == 0;

        printf("Verify 0x%06lX: %s\n",
               (unsigned long)addresses[i],
               matched ? "PASS" : "FAIL");

        if (matched)
            addresses_passed++;
    }

    /* Phase 5: Verify the final page and byte. */

    memset(expected, 0x5A, PAGE_SIZE);

    bool last_page_ok =
        w25q512jv_read(
            &flash,
            FLASH_SIZE - PAGE_SIZE,
            readback,
            PAGE_SIZE) &&
        memcmp(expected, readback, PAGE_SIZE) == 0;

    uint8_t last_byte = 0;

    bool last_byte_ok =
        w25q512jv_read(
            &flash,
            FLASH_SIZE - 1,
            &last_byte,
            1) &&
        last_byte == 0x5A;

    printf("\n--- Upper address boundary ---\n");

    printf("Last page readback: %s\n",
           last_page_ok ? "PASS" : "FAIL");

    printf("Last byte 0xFFFFFF: %02X | %s\n",
           last_byte,
           last_byte_ok ? "PASS" : "FAIL");

    /* Phase 6: Reject invalid addresses. */

    printf("\n--- Invalid access protection ---\n");

    uint8_t data[2] = {0x00, 0x00};

    bool invalid_read =
        !w25q512jv_read(
            &flash, FLASH_SIZE, data, 1);

    bool invalid_write =
        !w25q512jv_program_page(
            &flash, FLASH_SIZE, data, 1);

    bool invalid_erase =
        !w25q512jv_erase_sector(
            &flash, FLASH_SIZE);

    bool crossing_read =
        !w25q512jv_read(
            &flash, FLASH_SIZE - 1, data, 2);

    bool crossing_write =
        !w25q512jv_program_page(
            &flash, FLASH_SIZE - 1, data, 2);

    bool unaligned_erase =
        !w25q512jv_erase_sector(
            &flash, addresses[5] + 1);

    printf("Out-of-range read rejected: %s\n",
           invalid_read ? "PASS" : "FAIL");

    printf("Out-of-range write rejected: %s\n",
           invalid_write ? "PASS" : "FAIL");

    printf("Out-of-range erase rejected: %s\n",
           invalid_erase ? "PASS" : "FAIL");

    printf("Capacity-crossing read rejected: %s\n",
           crossing_read ? "PASS" : "FAIL");

    printf("Capacity-crossing write rejected: %s\n",
           crossing_write ? "PASS" : "FAIL");

    printf("Unaligned erase rejected: %s\n",
           unaligned_erase ? "PASS" : "FAIL");

    /* Phase 7: Confirm invalid operations
       did not corrupt valid test data. */

    printf("\n--- Post-fault integrity ---\n");

    bool integrity_ok = true;

    for (unsigned i = 0; i < TEST_COUNT; i++)
    {
        generate_pattern(i);

        bool ok =
            w25q512jv_read(
                &flash,
                addresses[i],
                readback,
                PAGE_SIZE) &&
            memcmp(expected, readback,
                   PAGE_SIZE) == 0;

        if (!ok)
            integrity_ok = false;
    }

    memset(expected, 0x5A, PAGE_SIZE);

    if (!w25q512jv_read(
            &flash,
            FLASH_SIZE - PAGE_SIZE,
            readback,
            PAGE_SIZE) ||
        memcmp(expected, readback, PAGE_SIZE) != 0)
    {
        integrity_ok = false;
    }

    printf("Stored data preserved: %s\n",
           integrity_ok ? "PASS" : "FAIL");

    bool protection_ok =
        invalid_read &&
        invalid_write &&
        invalid_erase &&
        crossing_read &&
        crossing_write &&
        unaligned_erase;

    bool passed =
        addresses_passed == TEST_COUNT &&
        last_page_ok &&
        last_byte_ok &&
        protection_ok &&
        integrity_ok;

    printf("\n========== M04 SUMMARY ==========\n");

    printf("Independent addresses: %u/%u\n",
           addresses_passed, TEST_COUNT);

    printf("Last physical page: %s\n",
           last_page_ok ? "PASS" : "FAIL");

    printf("Last physical byte: %s\n",
           last_byte_ok ? "PASS" : "FAIL");

    printf("Boundary protection: %s\n",
           protection_ok ? "PASS" : "FAIL");

    printf("Post-fault integrity: %s\n",
           integrity_ok ? "PASS" : "FAIL");

    printf("M04 FINAL RESULT: %s\n",
           passed ? "PASS" : "FAIL");

    printf("=================================\n");
}
