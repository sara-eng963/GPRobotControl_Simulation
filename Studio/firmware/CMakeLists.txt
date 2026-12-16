cmake_minimum_required(VERSION 3.22)

# Explicit dependency on the existing shared CAN protocol component.
set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/../../Firmware/ESP32/Tests/ESP32_Motor_Testing/components/can_protocol")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(GP_Robot_Studio)

# Use the existing TX descriptor ownership fence; no ACK bypass.
idf_component_get_property(can_protocol_lib can_protocol COMPONENT_LIB)
target_compile_definitions(${can_protocol_lib} PRIVATE TWAI_DIAG_TX_FENCE=1 STUDIO_TIMED_TRANSPORT=1)

# Native retry is controller-wide. Only an isolated diagnostic build may
# use it; the default shared motion build remains single-shot.
option(STUDIO_NATIVE_RETRY_DIAGNOSTIC "Isolated native retry diagnostic image; no motion" OFF)
if(STUDIO_NATIVE_RETRY_DIAGNOSTIC)
    target_compile_definitions(${can_protocol_lib} PRIVATE TWAI_FAIL_RETRY_COUNT=-1)
    message(WARNING "Native TWAI retry diagnostic: mode preparation and motion disabled")
endif()
