# Historical firmware records

These documents preserve engineering decisions and milestone evidence. They
are not current build, pin-assignment or hardware commissioning instructions.
For current instructions, use the [firmware README](../README.md) and
[unified simulation guide](../../docs/UNIFIED_ROBOT_SIMULATION.md).

## Migration and acceptance records

- [ZIT6 migration result](../MIGRATION_STATUS.md)
- [P02 fault containment](../P02_FAULT_CONTAINMENT_REPORT.md)
- [P03 runtime safety and liveness](../P03_RUNTIME_SAFETY_LIVENESS_REPORT.md)
- [P04 integrated timing and fault injection](../P04_INTEGRATED_TIMING_FAULT_INJECTION_REPORT.md)
- [P05 final software integration](../P05_FINAL_SOFTWARE_INTEGRATION_REPORT.md)
- [State-machine alignment record](../STATE_MACHINE_ALIGNMENT.md)

## Earlier stages — pinned Git history

The 26 superseded documents were retired in C09.2, not rewritten or discarded.
Their complete contents and original relative links are preserved at revision
`67ea00ba63b3f61019062986df96f9db399dcc2a`.

- [Historical firmware directory](https://github.com/sara-eng963/GPRobotControl_Simulation/tree/67ea00ba63b3f61019062986df96f9db399dcc2a/Firmware) — all Stage 1–3 reports, acceptance transcripts and handoff notes.
- [Dual-core foundation](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/67ea00ba63b3f61019062986df96f9db399dcc2a/Firmware/STAGE1_DUAL_CORE_FOUNDATION.md)
- [Shared SRAM4 and MPU](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/67ea00ba63b3f61019062986df96f9db399dcc2a/Firmware/STAGE2_SHARED_SRAM4_MPU.md)
- [Application integration](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/67ea00ba63b3f61019062986df96f9db399dcc2a/Firmware/STAGE3_APPLICATION_INTEGRATION.md)
- [Final Stage 3 acceptance](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/67ea00ba63b3f61019062986df96f9db399dcc2a/Firmware/STAGE3_C3_ACCEPTANCE.md)
- [Historical hardware handoff](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/67ea00ba63b3f61019062986df96f9db399dcc2a/Firmware/STAGE3_C3_HARDWARE_HANDOFF.md)
- [FDCAN configuration record](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/67ea00ba63b3f61019062986df96f9db399dcc2a/Firmware/FDCAN1_CUBEMX_CONFIGURATION.md)
- [TIM2/TIM3 configuration record](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/67ea00ba63b3f61019062986df96f9db399dcc2a/Firmware/TIM2_TIM3_CUBEMX_CONFIGURATION.md)
- [Previous migration README](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/67ea00ba63b3f61019062986df96f9db399dcc2a/Firmware/History/README_migration_v4.md)
- [Previous W25Q FIFO notes](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/67ea00ba63b3f61019062986df96f9db399dcc2a/Firmware/History/README_w25q_fifo_fix.md)

These records are evidence for their own revisions. Their II-package clocks,
pin assignments, staging tools and build instructions are not current.

## Other historical evidence

- [Retired staging and release scripts](https://github.com/sara-eng963/GPRobotControl_Simulation/tree/a70d69c573547b122943e0f652654fe019f38c9d/Firmware/Tests/historical)
- [Earlier HMI/simulator change record](../../docs/HMI_SIMULATOR_CHANGES.md)
- [Legacy SIL Kit integration guide](../../Simulation/Simulation_Integration_Guide.md)
- [Regression migration and cleanup evidence](../../docs/REGRESSION_MIGRATION.md)

Historical review ZIPs and patches remain at `e7f134c`; the original
ZIP-based unified simulation instructions remain at `44476c1`.
