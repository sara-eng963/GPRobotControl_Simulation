
#include <stdint.h>
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PIN_MOSI 23
#define PIN_MISO 19
#define PIN_CLK  18
#define PIN_CS   25

#define SPI_FREQ_HZ 1000000
#define TEST_COUNT  10

static const char *TAG = "M01";

void app_main(void)
{
    ESP_LOGI(TAG, "=== M01: JEDEC Identification ===");

    spi_bus_config_t bus_cfg = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 64
    };

    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = SPI_FREQ_HZ,
        .mode = 0,
        .spics_io_num = PIN_CS,
        .queue_size = 1
    };

    spi_device_handle_t flash;

    ESP_ERROR_CHECK(spi_bus_initialize(
        SPI3_HOST, &bus_cfg, SPI_DMA_DISABLED));

    ESP_ERROR_CHECK(spi_bus_add_device(
        SPI3_HOST, &dev_cfg, &flash));

    ESP_LOGI(TAG, "SPI initialized at 1 MHz");

    vTaskDelay(pdMS_TO_TICKS(100));

    int passed = 0;

    for (int i = 0; i < TEST_COUNT; i++)
    {
        spi_transaction_t t = {
            .flags = SPI_TRANS_USE_TXDATA |
                     SPI_TRANS_USE_RXDATA,
            .length = 32,
            .tx_data = {0x9F, 0x00, 0x00, 0x00}
        };

        ESP_ERROR_CHECK(spi_device_transmit(flash, &t));

        uint8_t manufacturer = t.rx_data[1];
        uint8_t type = t.rx_data[2];
        uint8_t capacity = t.rx_data[3];

        bool valid = manufacturer == 0xC8 &&
                     type == 0x40 &&
                     capacity == 0x18;

        ESP_LOGI(TAG, "[%02d/%02d] JEDEC: %02X %02X %02X | %s",
                 i + 1, TEST_COUNT,
                 manufacturer, type, capacity,
                 valid ? "PASS" : "FAIL");

        if (valid)
            passed++;

        vTaskDelay(pdMS_TO_TICKS(200));
    }

    ESP_LOGI(TAG, "=== M01 SUMMARY ===");
    ESP_LOGI(TAG, "Successful reads: %d/%d", passed, TEST_COUNT);

    if (passed == TEST_COUNT)
    {
        ESP_LOGI(TAG, "Manufacturer: GigaDevice");
        ESP_LOGI(TAG, "Capacity: 16 MiB");
        ESP_LOGI(TAG, "M01 FINAL RESULT: PASS");
    }
    else
    {
        ESP_LOGE(TAG, "M01 FINAL RESULT: FAIL");
    }
}
