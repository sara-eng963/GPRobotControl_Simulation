# Real POSIX scheduler and production Supervisor / message-buffer IPC.
add_executable(supervisor_interface_test
    ${CMAKE_SOURCE_DIR}/StateMachine/Tests/test_supervisor_interfaces.c
    ${ROBOT_SM}/supervisor_task.c
    ${ROBOT_STATE_SOURCES}
    ${ROBOT_DRIVE_PORT_SOURCES}
    ${CMAKE_SOURCE_DIR}/Firmware/STM32H745/Common/Src/ipc_mailbox_freertos.c
)
target_compile_features(supervisor_interface_test PRIVATE c_std_11)
target_compile_definitions(supervisor_interface_test PRIVATE IPC_FREERTOS_BACKEND=1 IPC_POSIX_TEST=1)
target_compile_options(supervisor_interface_test PRIVATE
    -Wall -Wextra -Werror=implicit-function-declaration
    -Werror=incompatible-pointer-types
)
target_include_directories(supervisor_interface_test PRIVATE
    ${ROBOT_SM}
    ${ROBOT_SM}/States
    ${ROBOT_FW}/Common/Inc
)
target_link_libraries(supervisor_interface_test PRIVATE
    robot_freertos_kernel robot_freertos_config control_core canopen_stack pthread m
)
add_test(NAME supervisor_interface_test COMMAND supervisor_interface_test)
set_tests_properties(supervisor_interface_test PROPERTIES TIMEOUT 15)
