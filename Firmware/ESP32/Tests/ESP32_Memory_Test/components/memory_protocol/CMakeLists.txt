idf_component_register(
    SRCS
        "w25q512jv_flash.c"
        "esp32_spi_bus.c"
        "qspi_nor_validated_storage.c"
        "trajectory_prefetch.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_spi esp_timer
)