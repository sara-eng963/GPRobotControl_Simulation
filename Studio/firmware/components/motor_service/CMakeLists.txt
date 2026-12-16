get_filename_component(REPO "${CMAKE_CURRENT_LIST_DIR}/../../../.." ABSOLUTE)
idf_component_register(SRCS "motor_service.c" "motor_initialization.c" "motor_lifecycle.c" "motor_settling.c" "motion_profile.c" "motion_scheduler.c" "motion_stream.c"
    INCLUDE_DIRS "include" "${REPO}/CANComm"
    PRIV_REQUIRES can_protocol)
