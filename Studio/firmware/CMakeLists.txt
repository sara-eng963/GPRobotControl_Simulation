cmake_minimum_required(VERSION 3.22)

# Explicit dependency on the existing shared CAN protocol component.
set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/../../Firmware/ESP32/Tests/ESP32_Motor_Testing/components/can_protocol")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(GP_Robot_Studio)

# Use the existing TX descriptor ownership fence; no ACK bypass.
idf_component_get_property(can_protocol_lib can_protocol COMPONENT_LIB)
target_compile_definitions(${can_protocol_lib} PRIVATE TWAI_DIAG_TX_FENCE=1 STUDIO_TIMED_TRANSPORT=1)
