# Select one test. D01-D06 continue to use their original sources only.
set(TEST "D01" CACHE STRING "ESP32 motor test (D01-D12)")
if("${TEST}" STREQUAL "DREG")
    set(TEST_SRCS "DREG.c" "D01.c" "D02.c" "D03.c" "D04.c" "D05.c" "D06.c")
elseif("${TEST}" STREQUAL "DREG2A")
    set(TEST_SRCS "DREG2A.c" "D05.c" "D04.c" "D04B.c" "D04C.c" "D04D.c" "D04E.c" "D04F.c" "D04G.c" "D04H.c")
elseif("${TEST}" STREQUAL "DREG2B")
    set(TEST_SRCS "DREG2B.c" "D05.c" "D03.c" "D04I.c" "D04J.c" "D04K.c" "D04L.c" "D04M.c" "D04N.c")
elseif("${TEST}" STREQUAL "DREG2C")
    set(TEST_SRCS "DREG2C.c" "D05.c")
elseif("${TEST}" STREQUAL "DACK" OR "${TEST}" STREQUAL "DACKL")
    set(TEST_SRCS "DACK.c")
elseif("${TEST}" STREQUAL "DREG3R" OR "${TEST}" STREQUAL "DREG4P" OR "${TEST}" STREQUAL "DREG4W")
    set(TEST_SRCS "D08.c" "d2d_stream.c" "d2d_timed.c")
elseif("${TEST}" MATCHES "^D(07|08|09|10|11|12)$")
    set(TEST_SRCS "${TEST}.c" "d2d_stream.c" "d2d_timed.c")
elseif("${TEST}" MATCHES "^(D0[1-6]|D04B|D04C|D04D|D04E|D04F|D04G|D04H|D04I|D04J|D04K|D04L|D04M|D04N)$")
    set(TEST_SRCS "${TEST}.c")
else()
    message(FATAL_ERROR "Unknown Volume 2D test: ${TEST}")
endif()
idf_component_register(
    SRCS ${TEST_SRCS}
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_twai esp_timer can_protocol
)

# D02, D04B-D04N and D05 use the selected confirmed CAN node.
# D03/D04 retain explicit runtime selection; use the same actual node.
# D06/D07/D08/D11/D12 require a reviewed profile matching TEST_NODE.
# D09/D10 use a reviewed group profile, not a single node. Node 127 is controller.
set(TEST_NODE "2" CACHE STRING "Confirmed actuator CANopen node (1..126)")
if(NOT "${TEST_NODE}" MATCHES "^[1-9][0-9]*$" OR TEST_NODE GREATER 126)
    message(FATAL_ERROR "TEST_NODE must be a decimal actuator node 1..126")
endif()
# Physical joint identity is not the CAN address. Zero permits discovery only
# where a reviewed joint profile is not needed.
set(TEST_JOINT "0" CACHE STRING "Physical joint assignment (0=unassigned, 1..6=J1..J6)")
if(NOT "${TEST_JOINT}" MATCHES "^[0-6]$")
    message(FATAL_ERROR "TEST_JOINT must be 0..6")
endif()
target_compile_definitions(${COMPONENT_LIB} PRIVATE TEST_NODE=${TEST_NODE} TEST_JOINT=${TEST_JOINT})
if("${TEST}" STREQUAL "DREG3R")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE DREG3R_IMAGE=1)
elseif("${TEST}" STREQUAL "DREG4P")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE DREG4P_IMAGE=1)
elseif("${TEST}" STREQUAL "DREG4W")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE DREG4W_IMAGE=1)
endif()
if("${TEST}" STREQUAL "DREG")
    # ESP-IDF evaluates this file once in script mode for dependency discovery.
    # Source properties belong only to the actual component build, after registration.
    foreach(case D01 D02 D03 D04 D05 D06)
        string(TOLOWER "${case}" lower_case)
        set_source_files_properties("${case}.c" PROPERTIES COMPILE_DEFINITIONS "app_main=reg_${lower_case}_main")
    endforeach()
    target_compile_definitions(${COMPONENT_LIB} PRIVATE MOTOR_REGRESSION_IMAGE=1)
elseif("${TEST}" STREQUAL "DREG2A")
    foreach(case D05 D04 D04B D04C D04D D04E D04F D04G D04H)
        string(TOLOWER "${case}" lower_case)
        set_source_files_properties("${case}.c" PROPERTIES COMPILE_DEFINITIONS "app_main=reg_${lower_case}_main")
    endforeach()
    target_compile_definitions(${COMPONENT_LIB} PRIVATE MOTOR_REGRESSION_IMAGE=1)
elseif("${TEST}" STREQUAL "DREG2B")
    foreach(case D05 D03 D04I D04J D04K D04L D04M D04N)
        string(TOLOWER "${case}" lower_case)
        set_source_files_properties("${case}.c" PROPERTIES COMPILE_DEFINITIONS "app_main=reg_${lower_case}_main")
    endforeach()
    target_compile_definitions(${COMPONENT_LIB} PRIVATE MOTOR_REGRESSION_IMAGE=1)
elseif("${TEST}" STREQUAL "DREG2C")
    set_source_files_properties("D05.c" PROPERTIES COMPILE_DEFINITIONS "app_main=reg_d05_main")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE MOTOR_REGRESSION_IMAGE=1 MOTOR_REGRESSION_2C=1)
endif()
message(STATUS "Motor test=${TEST}; physical joint=${TEST_JOINT}; selected CAN node=${TEST_NODE}")

# Experimental transport lifecycle guard; default OFF, no motion release.
option(D2D_TX_IDLE_FENCE "Require driver idle around timed TX buffer reuse" OFF)
if("${TEST}" STREQUAL "DREG4W" AND NOT D2D_TX_IDLE_FENCE)
    message(FATAL_ERROR "DREG4W bounded motion candidate requires D2D_TX_IDLE_FENCE=ON")
endif()
if(D2D_TX_IDLE_FENCE)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE D2D_TX_IDLE_FENCE=1)
    message(STATUS "D2D experimental TX idle fence ON")
endif()
