
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "w25q512jv_flash.h"
#include "esp32_spi_bus.h"
#include "esp_timer.h"

#define TEST_ADDRESS 0xFFF000U
#define SECTOR_SIZE  4096U
#define PAGE_SIZE    256U
#define PAGE_COUNT   16U

static uint8_t expected[SECTOR_SIZE];
static uint8_t readback[SECTOR_SIZE];

static void generate_patterns(void)
{
    for (unsigned p = 0; p < PAGE_COUNT; p++)
    {
        for (unsigned i = 0; i < PAGE_SIZE; i++)
        {
            uint8_t value;

            switch (p)
            {
                case 0:
                    value = 0x00;
                    break;

                case 1:
                    value = 0xAA;
                    break;

                case 2:
                    value = 0x55;
                    break;

                case 3:
                    value = 0xFF;
                    break;

                default:
                    value = (uint8_t)(i + p * 17U);
                    break;
            }

            expected[p * PAGE_SIZE + i] = value;
        }
    }
}

void app_main(void)
{
    printf("\n");
    printf("=================================\n");
    printf(" M03 - PAGE PROGRAMMING TEST\n");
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
    printf("Test address: 0x%06X\n", TEST_ADDRESS);
    printf("Page size: %u bytes\n", PAGE_SIZE);
    printf("Page count: %u\n", PAGE_COUNT);

    /* Phase 1: Erase the scratch sector. */

    if (!w25q512jv_erase_sector(
            &flash, TEST_ADDRESS))
    {
        printf("Sector erase: FAIL\n");
        return;
    }

    printf("Sector erase: PASS\n");

    /* Phase 2: Generate and program data. */

    generate_patterns();

    unsigned pages_passed = 0;
    int64_t total_program_us = 0;

    printf("\n--- Full-page programming ---\n");

    for (unsigned p = 0; p < PAGE_COUNT; p++)
    {
        uint32_t address =
            TEST_ADDRESS + p * PAGE_SIZE;

        int64_t start = esp_timer_get_time();

        bool ok = w25q512jv_program_page(
            &flash,
            address,
            &expected[p * PAGE_SIZE],
            PAGE_SIZE);

        int64_t elapsed =
            esp_timer_get_time() - start;

        total_program_us += elapsed;

        printf("Page %02u | 0x%06lX | %.3f ms | %s\n",
               p,
               (unsigned long)address,
               elapsed / 1000.0,
               ok ? "PASS" : "FAIL");

        if (!ok)
        {
            printf("M03 FINAL RESULT: FAIL\n");
            return;
        }

        pages_passed++;
    }

    /* Phase 3: Reject cross-page programming. */

    printf("\n--- Page boundary protection ---\n");

    uint8_t boundary_data[2] = {0x00, 0x00};

    bool boundary_rejected =
        !w25q512jv_program_page(
            &flash,
            TEST_ADDRESS + PAGE_SIZE - 1,
            boundary_data,
            sizeof(boundary_data));

    printf("Cross-page write rejected: %s\n",
           boundary_rejected ? "PASS" : "FAIL");

    /* Phase 4: Test NOR 0-to-1 restriction. */

    printf("\n--- NOR programming constraint ---\n");

    uint8_t forbidden_value = 0xFF;

    bool overwrite_rejected =
        !w25q512jv_program_page(
            &flash,
            TEST_ADDRESS,
            &forbidden_value,
            1);

    printf("0-to-1 overwrite rejected: %s\n",
           overwrite_rejected ? "PASS" : "FAIL");

    /* Phase 5: Read and compare the entire sector. */

    printf("\n--- Complete sector readback ---\n");

    int64_t read_start = esp_timer_get_time();

    if (!w25q512jv_read(
            &flash,
            TEST_ADDRESS,
            readback,
            SECTOR_SIZE))
    {
        printf("Sector readback: FAIL\n");
        return;
    }

    int64_t read_time =
        esp_timer_get_time() - read_start;

    unsigned correct = 0;

    for (unsigned i = 0; i < SECTOR_SIZE; i++)
    {
        if (readback[i] == expected[i])
        {
            correct++;
        }
        else
        {
            printf("Mismatch at offset %u: "
                   "expected %02X, received %02X\n",
                   i, expected[i], readback[i]);
        }
    }

    bool passed =
        pages_passed == PAGE_COUNT &&
        correct == SECTOR_SIZE &&
        boundary_rejected &&
        overwrite_rejected;

    printf("\n========== M03 SUMMARY ==========\n");

    printf("Pages passed: %u/%u\n",
           pages_passed, PAGE_COUNT);

    printf("Correct bytes: %u/%u\n",
           correct, SECTOR_SIZE);

    printf("Incorrect bytes: %u\n",
           SECTOR_SIZE - correct);

    printf("Average program + verify: %.3f ms/page\n",
           total_program_us / (1000.0 * PAGE_COUNT));

    printf("Total program + verify: %.3f ms\n",
           total_program_us / 1000.0);

    printf("Sector read time: %.3f ms\n",
           read_time / 1000.0);

    printf("Cross-page protection: %s\n",
           boundary_rejected ? "PASS" : "FAIL");

    printf("NOR overwrite protection: %s\n",
           overwrite_rejected ? "PASS" : "FAIL");

    printf("M03 FINAL RESULT: %s\n",
           passed ? "PASS" : "FAIL");

    printf("=================================\n");
}
