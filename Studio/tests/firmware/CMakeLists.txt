cmake_minimum_required(VERSION 3.22)
project(StudioMotorServiceTests C)
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
get_filename_component(REPO "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
set(MOTOR "${REPO}/Studio/firmware/components/motor_service")
add_executable(test_motor_service
    test_motor_service.c
    "${MOTOR}/motor_service.c"
    "${REPO}/CANComm/CANopen/canopen_sdo.c")
target_include_directories(test_motor_service PRIVATE
    "${MOTOR}/include"
    "${REPO}/CANComm"
    "${REPO}/CANComm/CANopen")
enable_testing()
foreach(case success missing mismatch timeout width transport invalid)
    add_test(NAME motor_${case} COMMAND test_motor_service ${case})
endforeach()
