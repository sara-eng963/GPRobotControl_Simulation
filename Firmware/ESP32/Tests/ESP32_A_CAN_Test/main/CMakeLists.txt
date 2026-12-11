idf_component_register(
    SRCS "E07.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        esp_driver_twai
        esp_timer
        can_protocol
)