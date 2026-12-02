# Robot simulation

Use the [unified simulation guide](../docs/UNIFIED_ROBOT_SIMULATION.md) for
dependency setup, launch options, MATLAB telemetry, logs and full verification.

## Architecture

The sole full-controller host runtime is
[robot_runtime.c](Robot/robot_runtime.c). It uses the production CM7
Supervisor, CANopen coordinator and state machine, target IPC/storage
services and host adapters. The virtual motor bank hosts six independent
SIL Kit CANopen participants on CAN1 at 1 Mbit/s. NMT, SDO, RPDO4, SYNC,
TPDO4 and heartbeat traffic crosses SIL Kit rather than a direct state
assignment between the Supervisor and motor bank.

The simulated NOR storage and virtual F/T sender exercise trajectory
persistence, playback and hand-guiding. The passive CAN monitor observes
traffic; it does not command the robot. Its bus-load and timing estimates
are not physical CAN arbitration measurements. The simple virtual motor
position follower is not a physical motor dynamics model.

## Run and test

From the repository root, after installing the dependencies in the unified
guide:

~~~bash
./scripts/run_robot_simulation.sh
~~~

For the complete regression and P05 acceptance gate:

~~~bash
./scripts/run_robot_simulation.sh --verify
~~~

For targeted tests in an already configured SIL Kit build:

~~~bash
ctest --test-dir build/robot-simulation \
  -R '^(canopen_management_test|avatar_m_drive_test|avatar_m_node_sim_test|avatar_m_silkit_integration_test|avatar_m_silkit_six_node_test|silkit_can_backend_test|silkit_smoke_test)$' \
  --output-on-failure
~~~

The independent SIL Kit transport/node tests manage their own temporary
registry. The production sequence exercises teaching, validation, preview,
production, pause/resume, abort and emergency-stop restart inhibition.
External-fault, virtual F/T, storage-fault and timing-related regressions
are also registered in root CTest. Same-session fault recovery is not
demonstrated. Close interactive simulation instances before regression runs.

## Scope and limitations

This is software integration, not physical commissioning. Host scheduling
can produce intermittent cyclic-feedback faults; a passing sequence does not
prove deterministic 500 Hz operation. See the [regression evidence](../docs/REGRESSION_MIGRATION.md)
and [firmware status](../Firmware/README.md). Native Windows MATLAB rendering
and real actuator, sensor and safety hardware remain unverified.

Earlier simulation instructions are preserved at
[the pre-C09 revision](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/153695b7f520a476d0cb7caffe76a6d754d2a4f0/Simulation/README.md), not required for current operation.
