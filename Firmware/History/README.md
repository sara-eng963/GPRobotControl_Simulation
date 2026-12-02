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

## Earlier stages

The `STAGE*.md` documents in [Firmware](../) record the dual-core
foundation, shared SRAM4, application integration and acceptance milestones.
The earlier [FDCAN configuration](../FDCAN1_CUBEMX_CONFIGURATION.md) and
[timer configuration](../TIM2_TIM3_CUBEMX_CONFIGURATION.md) notes describe
their original configuration context; check the actual ZIT6 .ioc and
current board before applying any settings.

## Superseded tools and migration notes

- [Retired staging and release scripts](https://github.com/sara-eng963/GPRobotControl_Simulation/tree/a70d69c573547b122943e0f652654fe019f38c9d/Firmware/Tests/historical) (Git history; do not run on the current tree)
- [Previous migration README](README_migration_v4.md)
- [Previous W25Q FIFO notes](README_w25q_fifo_fix.md)
- [Earlier HMI/simulator change record](../../docs/HMI_SIMULATOR_CHANGES.md)
- [Legacy SIL Kit integration guide](../../Simulation/Simulation_Integration_Guide.md)

Historical review ZIPs and patches removed in C01 remain in Git history at
`e7f134c`. The original ZIP-based unified simulation instructions remain at
`44476c1`. Historical documents remain at their existing paths so internal
links, provenance and verification references are preserved.
