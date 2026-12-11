# Select one test. D01-D06 continue to use their original sources only.
set(TEST "D01" CACHE STRING "ESP32 motor test (D01-D12)")
if("${TEST}" MATCHES "^D(07|08|09|10|11|12)$")
    set(TEST_SRCS "${TEST}.c" "d2d_stream.c" "d2d_timed.c")
elseif("${TEST}" MATCHES "^(D0[1-6]|D04B|D04C|D04D|D04E|D04F|D04G|D04H|D04I|D04J|D04K|D04L|D04M)$")
    set(TEST_SRCS "${TEST}.c")
else()
    message(FATAL_ERROR "Unknown Volume 2D test: ${TEST}")
endif()
idf_component_register(
    SRCS ${TEST_SRCS}
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_twai esp_timer can_protocol
)
