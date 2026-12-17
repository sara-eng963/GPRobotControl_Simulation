# ESP-IDF extracts component requirements in an early CMake pass.
# Keep dependencies unconditional; only the selected API is referenced by main.c.
idf_component_register(SRCS "main.c" INCLUDE_DIRS "." PRIV_REQUIRES driver esp_driver_twai esp_timer)
if(DRIVER_VARIANT STREQUAL "legacy")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE COMPARE_LEGACY=1)
endif()
