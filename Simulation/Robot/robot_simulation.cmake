# Process/CLI contracts run without SIL Kit, Windows or a display.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
foreach(pair IN ITEMS
        "launcher_contracts|test_robot_launchers.py"
        "windows_matlab_contracts|test_windows_matlab.py"
        "verification_contracts|test_robot_verification.py"
        "installer_contracts|test_robot_installer.py")
    string(REPLACE "|" ";" parts "${pair}")
    list(GET parts 0 name)
    list(GET parts 1 script)
    add_test(NAME robot_${name} COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/${script})
    set_tests_properties(robot_${name} PROPERTIES TIMEOUT 90 RUN_SERIAL TRUE)
endforeach()

# Live host composition; neither target links this code into ARM firmware.
if(ENABLE_SILKIT)
    # Separate host kernel configuration: legacy SIL Kit executables retain
    # their original allocation policy. Both use the existing POSIX port.
    get_target_property(ROBOT_KERNEL_ROOT freertos_kernel SOURCE_DIR)
    add_library(robot_freertos_config INTERFACE)
    target_link_libraries(robot_freertos_config INTERFACE freertos_config)
    target_compile_definitions(robot_freertos_config INTERFACE ROBOT_FREERTOS_STATIC=1)
    add_library(robot_freertos_kernel STATIC
        ${ROBOT_KERNEL_ROOT}/croutine.c ${ROBOT_KERNEL_ROOT}/event_groups.c
        ${ROBOT_KERNEL_ROOT}/list.c ${ROBOT_KERNEL_ROOT}/queue.c
        ${ROBOT_KERNEL_ROOT}/stream_buffer.c ${ROBOT_KERNEL_ROOT}/tasks.c
        ${ROBOT_KERNEL_ROOT}/timers.c ${ROBOT_KERNEL_ROOT}/portable/MemMang/heap_4.c
        ${CMAKE_SOURCE_DIR}/Simulation/Robot/host_static_memory.c)
    target_link_libraries(robot_freertos_kernel PUBLIC robot_freertos_config
        freertos_kernel_include freertos_kernel_port)
    set(ROBOT_FW ${CMAKE_SOURCE_DIR}/Firmware/STM32H745)
    set(ROBOT_SM ${ROBOT_FW}/CM7/Application/StateMachine)
    file(GLOB ROBOT_STATES CONFIGURE_DEPENDS ${ROBOT_SM}/States/*.c)
    add_executable(robot_simulation
        ${CMAKE_SOURCE_DIR}/Simulation/Robot/robot_runtime.c
        ${CMAKE_SOURCE_DIR}/Simulation/Robot/robot_guidance_audit.c
        ${CMAKE_SOURCE_DIR}/Simulation/Robot/host_supervisor_release.c
        ${ROBOT_SM}/supervisor_task.c ${ROBOT_SM}/supervisor_io.c
        ${ROBOT_SM}/state_machine.c ${ROBOT_STATES}
        ${ROBOT_FW}/CM7/Application/CANComm/CANopen/canopen_master.c
        ${ROBOT_FW}/CM7/Application/CANComm/CANopen/canopen_heartbeat.c
        ${ROBOT_FW}/CM7/Application/CANComm/CANopen/canopen_nmt.c
        ${ROBOT_FW}/CM7/Application/CANComm/CANopen/canopen_sdo.c
        ${ROBOT_FW}/Common/Src/ipc_mailbox_freertos.c
        ${ROBOT_FW}/Common/Src/trajectory_stream.c
        ${ROBOT_FW}/CM7/Application/Intercore/validation_storage_bridge.c
        ${ROBOT_FW}/CM7/Application/Intercore/trajectory_storage_service.c
        ${CMAKE_SOURCE_DIR}/ServoDrive/JointDrive/canopen_joint_drive_port.c
        ${CMAKE_SOURCE_DIR}/ServoDrive/JointDrive/canopen_drive_commissioning_port.c
        ${CMAKE_SOURCE_DIR}/HMI/hmi_task.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/host_guidance_demo.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_protocol.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_receiver.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_sensor.c
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/w25q_nor_model.c
        ${CMAKE_SOURCE_DIR}/Simulation/Renode/Storage/w25q512jv_flash.c
        ${CMAKE_SOURCE_DIR}/Simulation/Renode/Storage/qspi_nor_validated_storage.c)
    target_include_directories(robot_simulation PRIVATE
        ${CMAKE_SOURCE_DIR}/Simulation/Robot
        ${ROBOT_SM} ${ROBOT_SM}/States ${ROBOT_FW}/Common/Inc
        ${ROBOT_FW}/CM7/Application/Intercore)
    target_compile_definitions(robot_simulation PRIVATE
        ROBOT_PRODUCTION_SIMULATION=1 IPC_FREERTOS_BACKEND=1 IPC_POSIX_TEST=1
        HAND_GUIDING_ENABLE_LEGACY_SILKIT=1 HOST_TIMING_TRACE_ENABLED=1)
    target_compile_options(robot_simulation PRIVATE -Wall -Wextra
        -Werror=implicit-function-declaration -Werror=incompatible-pointer-types
        -include ${ROBOT_FW}/CM7/Application/CANComm/CANopen/canopen_master.h)
    target_link_libraries(robot_simulation PRIVATE silkit_can_backend robot_freertos_kernel
        robot_freertos_config hand_guiding control_core avatar_drives host_timing_trace pthread m)
    set_target_properties(robot_simulation PROPERTIES LINKER_LANGUAGE CXX)
    add_test(NAME robot_production_silkit_sequence COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_robot_simulation.py
        ${SILKIT_ROOT}/bin/sil-kit-registry $<TARGET_FILE:avatar_m_silkit_motor_bank>
        $<TARGET_FILE:robot_simulation>)
    set_tests_properties(robot_production_silkit_sequence PROPERTIES TIMEOUT 150 RUN_SERIAL TRUE)
    add_test(NAME robot_production_external_fault COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_robot_simulation.py
        ${SILKIT_ROOT}/bin/sil-kit-registry $<TARGET_FILE:avatar_m_silkit_motor_bank>
        $<TARGET_FILE:robot_simulation> external_fault)
    set_tests_properties(robot_production_external_fault PROPERTIES TIMEOUT 150 RUN_SERIAL TRUE)
    add_test(NAME robot_production_virtual_ft COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_supervisor_silkit_virtual_ft.py
        ${SILKIT_ROOT}/bin/sil-kit-registry $<TARGET_FILE:avatar_m_silkit_motor_bank>
        $<TARGET_FILE:robot_simulation>)
    set_tests_properties(robot_production_virtual_ft PROPERTIES TIMEOUT 100 RUN_SERIAL TRUE)

    # Preserve the original Stage 3B fixture and limits against production sources.
    foreach(stage3b_case IN ITEMS
            matrix mixed sustained duplicate out_of_order nonfinite
            truncated disabled range dropout)
        set(stage3b_fixture ${stage3b_case})
        if(stage3b_case STREQUAL "sustained")
            set(stage3b_fixture sustained_dispatch)
        endif()
        add_test(NAME robot_production_virtual_ft_3b_${stage3b_case}
            COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_supervisor_silkit_virtual_ft_3b.py
                ${SILKIT_ROOT}/bin/sil-kit-registry $<TARGET_FILE:avatar_m_silkit_motor_bank>
                $<TARGET_FILE:robot_simulation> ${stage3b_fixture})
        set_tests_properties(robot_production_virtual_ft_3b_${stage3b_case}
            PROPERTIES TIMEOUT 190 RUN_SERIAL TRUE)
    endforeach()

    # Real observer rejects stale samples and bad drive feedback while UDP
    # remains healthy; distinct from the Stage 3B transport fault cases.
    foreach(observer_case IN ITEMS stale_ft bad_feedback)
        add_test(NAME robot_production_observer_${observer_case}
            COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_supervisor_silkit_virtual_ft_3b.py
                ${SILKIT_ROOT}/bin/sil-kit-registry $<TARGET_FILE:avatar_m_silkit_motor_bank>
                $<TARGET_FILE:robot_simulation> observer_${observer_case})
        set_tests_properties(robot_production_observer_${observer_case}
            PROPERTIES TIMEOUT 70 RUN_SERIAL TRUE)
    endforeach()

    add_executable(test_robot_guidance_audit
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_robot_guidance_audit.c
        ${CMAKE_SOURCE_DIR}/Simulation/Robot/robot_guidance_audit.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/host_guidance_demo.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_protocol.c
        ${ROBOT_FW}/CM7/Application/CANComm/CANopen/canopen_master.c
        ${ROBOT_FW}/CM7/Application/CANComm/CANopen/canopen_heartbeat.c
        ${ROBOT_FW}/CM7/Application/CANComm/CANopen/canopen_nmt.c
        ${ROBOT_FW}/CM7/Application/CANComm/CANopen/canopen_sdo.c)
    target_include_directories(test_robot_guidance_audit PRIVATE
        ${ROBOT_SM} ${ROBOT_FW}/Common/Inc)
    target_compile_options(test_robot_guidance_audit PRIVATE -Wall -Wextra -Werror
        -ffunction-sections -fdata-sections)
    target_compile_definitions(test_robot_guidance_audit PRIVATE
        ROBOT_FREERTOS_STATIC=1 IPC_POSIX_TEST=1)
    target_link_options(test_robot_guidance_audit PRIVATE -Wl,--gc-sections)
    target_link_libraries(test_robot_guidance_audit PRIVATE freertos_config
        freertos_kernel_include freertos_kernel_port hand_guiding control_core avatar_drives m)
    add_test(NAME robot_guidance_first_failure COMMAND test_robot_guidance_audit)
    add_test(NAME robot_guidance_zero_runtime COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_robot_guidance_diagnostics.py
        ${SILKIT_ROOT}/bin/sil-kit-registry $<TARGET_FILE:avatar_m_silkit_motor_bank>
        $<TARGET_FILE:robot_simulation>)
    set_tests_properties(robot_guidance_zero_runtime PROPERTIES TIMEOUT 70 RUN_SERIAL TRUE)
    add_executable(test_host_supervisor_release
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_host_supervisor_release.c
        ${CMAKE_SOURCE_DIR}/Simulation/Robot/host_supervisor_release.c)
    target_link_libraries(test_host_supervisor_release PRIVATE robot_freertos_kernel
        robot_freertos_config hand_guiding control_core avatar_drives host_timing_trace m)
    add_test(NAME host_supervisor_release COMMAND test_host_supervisor_release)
    set_tests_properties(host_supervisor_release PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
    add_test(NAME host_supervisor_legacy_catchup COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_host_release_legacy.py
        $<TARGET_FILE:test_host_supervisor_release>)
    set_tests_properties(host_supervisor_legacy_catchup PROPERTIES TIMEOUT 15 RUN_SERIAL TRUE)
    add_executable(test_robot_peer_service ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_robot_peer_service.c)
    target_include_directories(test_robot_peer_service PRIVATE ${ROBOT_FW}/Common/Inc)
    add_test(NAME robot_peer_service_protocol COMMAND test_robot_peer_service)
    add_executable(test_virtual_ft_receiver_clock
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_virtual_ft_receiver_clock.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_receiver.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_protocol.c
        ${CMAKE_SOURCE_DIR}/Simulation/Guidance/virtual_ft_client.c)
    target_compile_definitions(test_virtual_ft_receiver_clock PRIVATE _POSIX_C_SOURCE=200809L)
    target_include_directories(test_virtual_ft_receiver_clock PRIVATE
        ${CMAKE_SOURCE_DIR}/Firmware/Tests/p03_cm4_mocks)
    target_link_options(test_virtual_ft_receiver_clock PRIVATE -Wl,--wrap=clock_gettime)
    target_link_libraries(test_virtual_ft_receiver_clock PRIVATE m)
    add_test(NAME virtual_ft_receiver_monotonic COMMAND test_virtual_ft_receiver_clock)
    set_tests_properties(virtual_ft_receiver_monotonic PROPERTIES RUN_SERIAL TRUE TIMEOUT 10)
    add_test(NAME robot_slow_checkpoint_sequence COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_robot_simulation.py
        ${SILKIT_ROOT}/bin/sil-kit-registry $<TARGET_FILE:avatar_m_silkit_motor_bank>
        $<TARGET_FILE:robot_simulation>)
    set_tests_properties(robot_slow_checkpoint_sequence PROPERTIES
        ENVIRONMENT "SIM_FLASH_TEST_MODE=checkpoint_delay" TIMEOUT 150 RUN_SERIAL TRUE)
    foreach(mode IN ITEMS cancel program_fail)
        add_test(NAME robot_flash_${mode} COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_SOURCE_DIR}/Simulation/Tests/test_supervisor_silkit_flash_worker_faults.py
            ${SILKIT_ROOT}/bin/sil-kit-registry $<TARGET_FILE:avatar_m_silkit_motor_bank>
            $<TARGET_FILE:robot_simulation> ${mode})
        set_tests_properties(robot_flash_${mode} PROPERTIES TIMEOUT 100 RUN_SERIAL TRUE)
    endforeach()
endif()
