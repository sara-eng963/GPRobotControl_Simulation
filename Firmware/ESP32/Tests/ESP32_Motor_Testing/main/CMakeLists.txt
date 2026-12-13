# Select one test. D01-D06 continue to use their original sources only.
set(TEST "D01" CACHE STRING "ESP32 motor test (D01-D12)")
if("${TEST}" MATCHES "^D(07|08|09|10|11|12)$")
    set(TEST_SRCS "${TEST}.c" "d2d_stream.c" "d2d_timed.c")
elseif("${TEST}" MATCHES "^(D04L_J6|D04N_J6)$")
    set(TEST_SRCS "${TEST}.c")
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

# D02 and D04B-D04N address one confirmed actuator. Node 127 belongs to
# the controller; runtime-selected D03/D04 and locked D05-D12 keep their
# existing node/profile validation.
set(TEST_NODE "2" CACHE STRING "Confirmed actuator CANopen node (1..126)")
if(NOT "${TEST_NODE}" MATCHES "^[1-9][0-9]*$" OR TEST_NODE GREATER 126)
    message(FATAL_ERROR "TEST_NODE must be a decimal actuator node 1..126")
endif()
target_compile_definitions(${COMPONENT_LIB} PRIVATE TEST_NODE=${TEST_NODE})
