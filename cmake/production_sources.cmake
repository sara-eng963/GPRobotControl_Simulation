# Host build inventory for the authoritative production application.
# Keep source ownership common; each consumer retains its own compile policy.
set(ROBOT_FW "${CMAKE_SOURCE_DIR}/Firmware/STM32H745")
set(ROBOT_SM "${ROBOT_FW}/CM7/Application/StateMachine")
set(ROBOT_CAN "${ROBOT_FW}/CM7/Application/CANComm/CANopen")
set(ROBOT_STATES
    ${ROBOT_SM}/States/state_approach.c
    ${ROBOT_SM}/States/state_boot.c
    ${ROBOT_SM}/States/state_emergency_stop.c
    ${ROBOT_SM}/States/state_fault.c
    ${ROBOT_SM}/States/state_homing.c
    ${ROBOT_SM}/States/state_idle.c
    ${ROBOT_SM}/States/state_path_execution.c
    ${ROBOT_SM}/States/state_path_validation.c
    ${ROBOT_SM}/States/state_paused.c
    ${ROBOT_SM}/States/state_teaching.c)
set(ROBOT_STATE_SOURCES
    ${ROBOT_SM}/state_machine.c
    ${ROBOT_SM}/supervisor_io.c
    ${ROBOT_STATES})
set(ROBOT_CAN_SOURCES
    ${ROBOT_CAN}/canopen_master.c
    ${ROBOT_CAN}/canopen_heartbeat.c
    ${ROBOT_CAN}/canopen_nmt.c
    ${ROBOT_CAN}/canopen_sdo.c)
set(ROBOT_DRIVE_PORT_SOURCES
    ${CMAKE_SOURCE_DIR}/ServoDrive/JointDrive/canopen_joint_drive_port.c
    ${CMAKE_SOURCE_DIR}/ServoDrive/JointDrive/canopen_drive_commissioning_port.c)
