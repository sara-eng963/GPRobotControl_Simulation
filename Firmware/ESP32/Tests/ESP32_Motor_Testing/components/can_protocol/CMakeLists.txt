idf_component_register(
    SRCS
        "can_backend_twai.c"
        "CANComm/CANopen/canopen_sdo.c"
        "CANComm/CANopen/canopen_nmt.c"
        "CANComm/CANopen/canopen_heartbeat.c"
        "ServoDrive/AvatarM/avatar_m_pdo.c"
    INCLUDE_DIRS
        "."
        "CANComm"
        "CANComm/CANopen"
        "ServoDrive/AvatarM"
    PRIV_REQUIRES
        esp_driver_twai
        esp_timer
)

# Only standalone D02 can use experimental settings. Regression and motion
# images always retain their baseline transport configuration.
set(TWAI_DIAG_SAMPLE_PERMILL "0" CACHE STRING "D02 sample point: 0=SDK default, 750, 800, 875")
option(TWAI_DIAG_TX_FENCE "D02 nonblocking TX lifecycle guard" OFF)
if(NOT "${TWAI_DIAG_SAMPLE_PERMILL}" MATCHES "^(0|750|800|875)$")
    message(FATAL_ERROR "Invalid TWAI_DIAG_SAMPLE_PERMILL")
endif()
if(TWAI_DIAG_TX_FENCE OR NOT "${TWAI_DIAG_SAMPLE_PERMILL}" STREQUAL "0")
    if(NOT "${TEST}" STREQUAL "D02")
        message(FATAL_ERROR "Experimental TWAI options require standalone TEST=D02")
    endif()
endif()
target_compile_definitions(${COMPONENT_LIB} PRIVATE TWAI_DIAG_SAMPLE_PERMILL=${TWAI_DIAG_SAMPLE_PERMILL})
if(TWAI_DIAG_TX_FENCE)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE TWAI_DIAG_TX_FENCE=1)
endif()

# Only DACK and DACKL enable ACK bypass. Not available to normal/real-time images.
if("${TEST}" STREQUAL "DACK" OR "${TEST}" STREQUAL "DACKL")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE TWAI_DIAG_ACK_PROBE=1)
endif()
if("${TEST}" STREQUAL "DACKL")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE TWAI_DIAG_SELF_ECHO=1)
endif()
