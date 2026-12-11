
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "w25q512jv_flash.h"
#include "esp32_spi_bus.h"
#include "esp_timer.h"

#define TEST_ADDRESS 0xFFF000U
#define SECTOR_SIZE  4096U

static uint8_t readback[SECTOR_SIZE];

void app_main(void)
{
    printf("\n");
    printf("=================================\n");
    printf(" M02 - FLASH SECTOR ERASE TEST\n");
    printf("=================================\n");

    W25Q512JVBus bus = {0};
    W25Q512JV flash = {0};

    if (!esp32_spi_bus_make(&bus))
    {
        printf("SPI initialization: FAIL\n");
        return;
    }

    printf("SPI initialization: PASS\n");

    if (!w25q512jv_init(&flash, &bus))
    {
        printf("Flash identification: FAIL\n");
        return;
    }

    printf("Flash identification: PASS\n");
    printf("Test sector: 0x%06X\n", TEST_ADDRESS);
    printf("Sector size: %u bytes\n", SECTOR_SIZE);

    /* Prepare the scratch sector. */
    if (!w25q512jv_erase_sector(&flash, TEST_ADDRESS))
    {
        printf("Initial erase: FAIL\n");
        return;
    }

    printf("Initial erase: PASS\n");

    uint8_t pattern[16];
    memset(pattern, 0x00, sizeof(pattern));

    if (!w25q512jv_program_page(
            &flash, TEST_ADDRESS,
            pattern, sizeof(pattern)))
    {
        printf("Test pattern preparation: FAIL\n");
        return;
    }

    if (!w25q512jv_read(
            &flash, TEST_ADDRESS,
            readback, sizeof(pattern)) ||
        memcmp(pattern, readback, sizeof(pattern)) != 0)
    {
        printf("Test pattern readback: FAIL\n");
        return;
    }

    printf("Test pattern preparation: PASS\n");

    int64_t start = esp_timer_get_time();

    bool erased = w25q512jv_erase_sector(
        &flash, TEST_ADDRESS);

    int64_t elapsed = esp_timer_get_time() - start;

    if (!erased)
    {
        printf("Sector erase: FAIL\n");
        return;
    }

    printf("Sector erase: PASS\n");
    printf("Erase + verification time: %.3f ms\n",
           elapsed / 1000.0);

    if (!w25q512jv_read(
            &flash, TEST_ADDRESS,
            readback, SECTOR_SIZE))
    {
        printf("Sector readback: FAIL\n");
        return;
    }

    unsigned correct = 0;

    for (unsigned i = 0; i < SECTOR_SIZE; i++)
    {
        if (readback[i] == 0xFF)
            correct++;
    }

    printf("\n========== M02 SUMMARY ==========\n");
    printf("Expected value: FF\n");
    printf("Correct bytes:  %u/%u\n",
           correct, SECTOR_SIZE);

    printf("Incorrect bytes: %u\n",
           SECTOR_SIZE - correct);

    printf("M02 FINAL RESULT: %s\n",
           correct == SECTOR_SIZE ? "PASS" : "FAIL");

    printf("=================================\n");
}
