get_filename_component(REPO "${CMAKE_CURRENT_LIST_DIR}/../../../.." ABSOLUTE)
idf_component_register(SRCS "motor_service.c" "motor_initialization.c"
    INCLUDE_DIRS "include" "${REPO}/CANComm"
    PRIV_REQUIRES can_protocol)
