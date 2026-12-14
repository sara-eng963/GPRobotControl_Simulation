get_filename_component(REPO "${CMAKE_CURRENT_LIST_DIR}/../../../../../.." ABSOLUTE)
set(CANOPEN "${REPO}/CANComm/CANopen")
set(AVATAR "${REPO}/ServoDrive/AvatarM")
if("${TEST}" STREQUAL "DPROD")
    set(PRODUCTION_MASTER
        "${REPO}/Firmware/STM32H745/CM7/Application/CANComm/CANopen/canopen_master.c"
        "${AVATAR}/avatar_m_drive.c"
        "${REPO}/ServoDrive/CiA402/cia402.c")
endif()
idf_component_register(
    SRCS
        "can_backend_twai.c"
        "${CANOPEN}/canopen_sdo.c"
        "${CANOPEN}/canopen_nmt.c"
        "${CANOPEN}/canopen_heartbeat.c"
        "${AVATAR}/avatar_m_pdo.c"
        ${PRODUCTION_MASTER}
    INCLUDE_DIRS
        "."
        "${REPO}/CANComm"
        "${CANOPEN}"
        "${AVATAR}"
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
if(TWAI_DIAG_TX_FENCE OR "${TEST}" STREQUAL "DREG4J")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE TWAI_DIAG_TX_FENCE=1)
endif()

# Only DACK and DACKL enable ACK bypass. Not available to normal/real-time images.
if("${TEST}" STREQUAL "DACK" OR "${TEST}" STREQUAL "DACKL")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE TWAI_DIAG_ACK_PROBE=1)
endif()
if("${TEST}" STREQUAL "DACKL")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE TWAI_DIAG_SELF_ECHO=1)
endif()
