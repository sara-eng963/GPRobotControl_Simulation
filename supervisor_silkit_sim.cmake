# Include once from the end of the project's top-level CMakeLists.txt.
# Shared virtual hardware, GUI and independent tests. The sole full runtime
# is robot_simulation, defined in Simulation/Robot/robot_simulation.cmake.

if(ENABLE_SILKIT)

    # Share one virtual-node implementation between the motor bank and fixtures.
    add_library(avatar_m_silkit_node STATIC
        ${CMAKE_SOURCE_DIR}/Simulation/AvatarM_CAN/avatar_m_silkit_node.cpp)
    target_compile_features(avatar_m_silkit_node PUBLIC cxx_std_17)
    target_link_libraries(avatar_m_silkit_node PUBLIC avatar_m_node_model silkit_can_backend)

    # Keep the previously verified runtime composition; fixture libraries
    # remain shared by the independent tests below.
    add_executable(
        avatar_m_silkit_motor_bank

        ${CMAKE_SOURCE_DIR}/Simulation/AvatarM_CAN/avatar_m_silkit_motor_bank.cpp
        ${CMAKE_SOURCE_DIR}/Simulation/AvatarM_CAN/avatar_m_silkit_node.cpp

        ${CMAKE_SOURCE_DIR}/ServoDrive/AvatarM/Sim/avatar_m_node_sim.c
        ${CMAKE_SOURCE_DIR}/ServoDrive/AvatarM/avatar_m_pdo.c
        ${CMAKE_SOURCE_DIR}/ServoDrive/AvatarM/avatar_m_position.c
        ${CMAKE_SOURCE_DIR}/ServoDrive/CiA402/cia402.c
    )

    target_compile_features(
        avatar_m_silkit_motor_bank
        PRIVATE
        cxx_std_17
    )

    target_include_directories(
        avatar_m_silkit_motor_bank
        PRIVATE

        ${CMAKE_SOURCE_DIR}
        ${CMAKE_SOURCE_DIR}/CANComm
        ${CMAKE_SOURCE_DIR}/CANComm/CANopen
        ${CMAKE_SOURCE_DIR}/CANComm/SILKit
        ${CMAKE_SOURCE_DIR}/ServoDrive/AvatarM
        ${CMAKE_SOURCE_DIR}/ServoDrive/AvatarM/Sim
        ${CMAKE_SOURCE_DIR}/ServoDrive/CiA402
        ${CMAKE_SOURCE_DIR}/Simulation/AvatarM_CAN
    )

    target_link_libraries(
        avatar_m_silkit_motor_bank
        PRIVATE

        silkit_can_backend
        Threads::Threads
        m
    )

    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    function(add_silkit_registry_test target)
        add_test(NAME ${target}
            COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_SOURCE_DIR}/Simulation/Tests/run_silkit_registry_test.py
                ${SILKIT_ROOT}/bin/sil-kit-registry $<TARGET_FILE:${target}>)
        set_tests_properties(${target} PROPERTIES TIMEOUT 100 RUN_SERIAL TRUE)
    endfunction()

    add_executable(avatar_m_silkit_integration_test
        ${CMAKE_SOURCE_DIR}/Simulation/AvatarM_CAN/test_avatar_m_silkit_node.cpp)
    target_link_libraries(avatar_m_silkit_integration_test PRIVATE avatar_m_silkit_node)
    add_silkit_registry_test(avatar_m_silkit_integration_test)

    add_executable(avatar_m_silkit_six_node_test
        ${CMAKE_SOURCE_DIR}/Simulation/AvatarM_CAN/test_avatar_m_silkit_six_nodes.cpp)
    target_link_libraries(avatar_m_silkit_six_node_test PRIVATE avatar_m_silkit_node)
    add_silkit_registry_test(avatar_m_silkit_six_node_test)

    # Production master and SI adapter against six real SIL Kit participants.
    add_executable(canopen_silkit_velocity_test
        ${CMAKE_SOURCE_DIR}/Simulation/AvatarM_CAN/test_canopen_silkit_velocity.cpp
        ${CMAKE_SOURCE_DIR}/ServoDrive/JointDrive/canopen_joint_drive_port.c)
    target_compile_features(canopen_silkit_velocity_test PRIVATE c_std_11 cxx_std_17)
    target_link_libraries(canopen_silkit_velocity_test PRIVATE
        avatar_m_silkit_node canopen_stack)
    add_silkit_registry_test(canopen_silkit_velocity_test)

    if(TARGET raylib)

        add_executable(
            can_live_monitor

            ${CMAKE_SOURCE_DIR}/Simulation/AvatarM_CAN/can_live_monitor.cpp
        )

        target_compile_features(
            can_live_monitor
            PRIVATE
            cxx_std_17
        )

        target_include_directories(
            can_live_monitor
            PRIVATE

            ${CMAKE_SOURCE_DIR}
            ${CMAKE_SOURCE_DIR}/CANComm
            ${CMAKE_SOURCE_DIR}/CANComm/CANopen
            ${CMAKE_SOURCE_DIR}/CANComm/SILKit
        )

        target_link_libraries(
            can_live_monitor
            PRIVATE

            silkit_can_backend
            raylib
            Threads::Threads
            m
        )

    endif()


    # 4F2A: pure-protocol and rigid-wrench host unit tests.
    add_executable(test_virtual_ft_protocol
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_virtual_ft_protocol.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_protocol.c)
    target_compile_features(test_virtual_ft_protocol PRIVATE c_std_11)
    target_link_libraries(test_virtual_ft_protocol PRIVATE m)
    add_executable(test_virtual_ft_sensor
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_virtual_ft_sensor.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_sensor.c)
    target_compile_features(test_virtual_ft_sensor PRIVATE c_std_11)
    target_link_libraries(test_virtual_ft_sensor PRIVATE hand_guiding control_core m)
    enable_testing()
    add_test(NAME virtual_ft_protocol COMMAND test_virtual_ft_protocol)
    add_test(NAME virtual_ft_sensor_frame COMMAND test_virtual_ft_sensor)

    find_package(
        Python3
        COMPONENTS Interpreter
        QUIET
    )

    if(Python3_Interpreter_FOUND)

        enable_testing()

        add_test(
            NAME guidance_4f1_analyzer_fixture
            COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_guidance_4f1_analyzer.py
        )
        set_tests_properties(guidance_4f1_analyzer_fixture PROPERTIES TIMEOUT 10)


    endif()

endif()


# Operational panel is transport-agnostic and can be built independently.
if(TARGET raylib)

    add_executable(
        supervisor_panel

        ${CMAKE_SOURCE_DIR}/hmi.c
        ${CMAKE_SOURCE_DIR}/HMI/supervisor_panel_app.c
        ${CMAKE_SOURCE_DIR}/HMI/hmi_protocol.c
        ${CMAKE_SOURCE_DIR}/HMI/hmi_theme.c
    )

    target_compile_definitions(
        supervisor_panel
        PRIVATE
        _POSIX_C_SOURCE=200809L
    )

    target_include_directories(
        supervisor_panel
        PRIVATE
        ${CMAKE_SOURCE_DIR}/HMI
    )

    target_link_libraries(
        supervisor_panel
        PRIVATE
        raylib
        m
    )

    add_executable(
        virtual_ft_gui
        ${CMAKE_SOURCE_DIR}/HMI/virtual_ft_gui_app.c
        ${CMAKE_SOURCE_DIR}/HMI/hmi_protocol.c
        ${CMAKE_SOURCE_DIR}/HMI/hmi_theme.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_protocol.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_client.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_sender.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_controls.c
    )
    target_compile_features(virtual_ft_gui PRIVATE c_std_11)
    target_compile_definitions(virtual_ft_gui PRIVATE _POSIX_C_SOURCE=200809L)
    target_include_directories(virtual_ft_gui PRIVATE
        ${CMAKE_SOURCE_DIR}/HMI)
    target_link_libraries(virtual_ft_gui PRIVATE raylib pthread m)

    # Actual GUI main with deterministic fake rendering/input; real sender/UDP.
    add_executable(p06_gui_timing
        ${CMAKE_SOURCE_DIR}/HMI/virtual_ft_gui_app.c
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/p06_gui_backend.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_sender.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_client.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_controls.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_protocol.c)
    target_include_directories(p06_gui_timing PRIVATE ${CMAKE_SOURCE_DIR}/external/raylib/src)
    target_compile_definitions(p06_gui_timing PRIVATE _POSIX_C_SOURCE=200809L)
    target_link_libraries(p06_gui_timing PRIVATE pthread m)
    add_test(NAME p06_gui_render_stall COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_p06_gui_timing.py $<TARGET_FILE:p06_gui_timing>)
    set_tests_properties(p06_gui_render_stall PROPERTIES TIMEOUT 15 RUN_SERIAL TRUE)

    # GUI's pure control mapping and real loopback UDP sender are testable
    # without a graphical display or simulated CAN network.
    add_executable(test_virtual_ft_controls
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_virtual_ft_controls.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_controls.c)
    target_link_libraries(test_virtual_ft_controls PRIVATE m)
    add_executable(test_virtual_ft_client
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_virtual_ft_client.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_client.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_protocol.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_controls.c)
    target_link_libraries(test_virtual_ft_client PRIVATE m)
    enable_testing()
    add_test(NAME virtual_ft_controls COMMAND test_virtual_ft_controls)
    add_test(NAME virtual_ft_client_udp COMMAND test_virtual_ft_client)
    set_tests_properties(virtual_ft_client_udp PROPERTIES RUN_SERIAL TRUE)

endif()
