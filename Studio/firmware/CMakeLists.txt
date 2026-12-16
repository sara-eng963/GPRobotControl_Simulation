cmake_minimum_required(VERSION 3.22)

# Explicit dependency on the existing shared CAN protocol component.
set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/../../Firmware/ESP32/Tests/ESP32_Motor_Testing/components/can_protocol")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(GP_Robot_Studio)

# Use the existing TX descriptor ownership fence; no ACK bypass.
idf_component_get_property(can_protocol_lib can_protocol COMPONENT_LIB)
target_compile_definitions(${can_protocol_lib} PRIVATE TWAI_DIAG_TX_FENCE=1 STUDIO_TIMED_TRANSPORT=1)

# Experimental driver retry request; positive counts are SDK/target dependent.
set(STUDIO_TWAI_POLICY "STRICT" CACHE STRING "STRICT, NATIVE or BOUNDED")
set(STUDIO_TWAI_MAX_RETRIES "5" CACHE STRING "Requested finite driver retries")
set_property(CACHE STUDIO_TWAI_POLICY PROPERTY STRINGS STRICT NATIVE BOUNDED)
if(STUDIO_TWAI_POLICY STREQUAL "STRICT")
    set(studio_retry_count 0)
elseif(STUDIO_TWAI_POLICY STREQUAL "NATIVE")
    set(studio_retry_count -1)
elseif(STUDIO_TWAI_POLICY STREQUAL "BOUNDED")
    if(NOT STUDIO_TWAI_MAX_RETRIES MATCHES "^([1-9]|10)$")
        message(FATAL_ERROR "STUDIO_TWAI_MAX_RETRIES must be 1 through 10")
    endif()
    set(studio_retry_count ${STUDIO_TWAI_MAX_RETRIES})
    message(WARNING "Finite retries are a driver request, not a verified bound on classic ESP32")
else()
    message(FATAL_ERROR "Invalid STUDIO_TWAI_POLICY")
endif()
target_compile_definitions(${can_protocol_lib} PRIVATE STUDIO_TWAI_RETRY_COUNT=${studio_retry_count})
message(STATUS "Studio TWAI policy: ${STUDIO_TWAI_POLICY}, driver retry request: ${studio_retry_count}")
