
#include "esp32_spi_bus.h"

#include <string.h>
#include "driver/spi_master.h"
#include "esp_timer.h"
#include "esp_attr.h"

#define PIN_MOSI 23
#define PIN_MISO 19
#define PIN_CLK  18
#define PIN_CS   25

#define SPI_FREQ_HZ 1000000
#define CHUNK_SIZE  256

static spi_device_handle_t flash_device;

/* One serialized flash owner. */
DMA_ATTR static uint8_t tx_buffer[260];
DMA_ATTR static uint8_t rx_buffer[260];

static uint64_t monotonic_us(void *ctx)
{
    (void)ctx;
    return (uint64_t)esp_timer_get_time();
}

static bool transfer(
    uint8_t opcode,
    uint32_t address,
    bool addressed,
    const uint8_t *tx,
    size_t tx_size,
    uint8_t *rx,
    size_t rx_size)
{
    size_t header = addressed ? 4 : 1;
    size_t total = header + tx_size + rx_size;

    if (total > sizeof(tx_buffer))
        return false;

    memset(tx_buffer, 0, sizeof(tx_buffer));
    memset(rx_buffer, 0, sizeof(rx_buffer));

    tx_buffer[0] = opcode;

    if (addressed)
    {
        tx_buffer[1] = (address >> 16) & 0xFF;
        tx_buffer[2] = (address >> 8) & 0xFF;
        tx_buffer[3] = address & 0xFF;
    }

    if (tx_size)
        memcpy(tx_buffer + header, tx, tx_size);

    spi_transaction_t t = {
        .length = total * 8,
        .tx_buffer = tx_buffer,
        .rx_buffer = rx_buffer
    };

    if (spi_device_transmit(flash_device, &t) != ESP_OK)
        return false;

    if (rx_size)
        memcpy(rx, rx_buffer + header + tx_size, rx_size);

    return true;
}

static bool spi_command(
    void *ctx,
    uint8_t opcode,
    uint32_t address,
    const uint8_t *tx,
    size_t tx_size,
    uint8_t *rx,
    size_t rx_size)
{
    (void)ctx;

    if (opcode == W25_CMD_READ4)
    {
        if (!rx || tx_size || !rx_size ||
            (uint64_t)address + rx_size >
                W25Q512JV_SIZE_BYTES)
            return false;

        while (rx_size)
        {
            size_t n = rx_size > CHUNK_SIZE
                       ? CHUNK_SIZE : rx_size;

            if (!transfer(opcode, address, true,
                          NULL, 0, rx, n))
                return false;

            address += n;
            rx += n;
            rx_size -= n;
        }

        return true;
    }

    switch (opcode)
    {
        case W25_CMD_JEDEC:
            return rx && rx_size == 3 && !tx_size &&
                   transfer(opcode, 0, false,
                            NULL, 0, rx, 3);

        case W25_CMD_RDSR1:
            return rx && rx_size == 1 && !tx_size &&
                   transfer(opcode, 0, false,
                            NULL, 0, rx, 1);

        case W25_CMD_WREN:
            return !tx_size && !rx_size &&
                   transfer(opcode, 0, false,
                            NULL, 0, NULL, 0);

        case W25_CMD_PROG4:
            return tx && tx_size &&
                   tx_size <= CHUNK_SIZE && !rx_size &&
                   (uint64_t)address + tx_size <=
                       W25Q512JV_SIZE_BYTES &&
                   (address % W25Q512JV_PAGE_BYTES)
                       + tx_size <= W25Q512JV_PAGE_BYTES &&
                   transfer(opcode, address, true,
                            tx, tx_size, NULL, 0);

        case W25_CMD_ERASE4K4:
            return !tx_size && !rx_size &&
                   address < W25Q512JV_SIZE_BYTES &&
                   address % W25Q512JV_SECTOR_BYTES == 0 &&
                   transfer(opcode, address, true,
                            NULL, 0, NULL, 0);

        default:
            return false;
    }
}

bool esp32_spi_bus_make(W25Q512JVBus *bus)
{
    if (!bus)
        return false;

    spi_bus_config_t bus_cfg = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 260
    };

    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = SPI_FREQ_HZ,
        .mode = 0,
        .spics_io_num = PIN_CS,
        .queue_size = 1
    };

    if (spi_bus_initialize(
            SPI3_HOST, &bus_cfg, SPI_DMA_CH_AUTO) != ESP_OK)
        return false;

    if (spi_bus_add_device(
            SPI3_HOST, &dev_cfg, &flash_device) != ESP_OK)
    {
        spi_bus_free(SPI3_HOST);
        return false;
    }

    *bus = (W25Q512JVBus){
        .command = spi_command,
        .monotonic_us = monotonic_us,
        .idle = NULL,
        .ctx = NULL
    };

    return true;
}
