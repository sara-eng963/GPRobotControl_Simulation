# Source ownership

Edit the authoritative source, not its forwarding header or compatibility
translation unit. Compile each canonical implementation or its forwarding
translation unit, never both in the same image.

## Current ownership

| Responsibility | Source to inspect or edit |
| --- | --- |
| Portable kinematics, configuration and trajectories | `ControlCore/`; CM7 links selected root C files |
| AVATAR M / CiA-402 and joint-drive adapters | `ServoDrive/`; CM7 links selected root C files |
| Admittance, F/T processing and guidance | `HandGuiding/`; CM7 links selected root C files |
| Shared CAN transport and protocol helpers | Root `CANComm/`; target paths forward to these definitions |
| Shared StateMachine logic and declarations | Root `StateMachine/`; target paths forward to these definitions |
| Production master, Boot, PathExecution and Supervisor | `Firmware/STM32H745/CM7/Application/CANComm/` and `StateMachine/` under that Application directory |
| Legacy host master, Boot, PathExecution and Supervisor | Retired; historical source at `aea2a80`, root headers forward to production |
| Shared IPC, HMI lifecycle, validation and playback storage | Root `Intercore/`; target Common and Application entry paths forward to these definitions |
| PathExecution-dependent stream adapter | `Firmware/STM32H745/CM7/Application/Intercore/trajectory_stream_path_port.c/.h`; root header forwards |
| Target-specific IPC startup and safety contracts | `Firmware/STM32H745/Common/` |
| Physical target integration | CM4/CM7 `Core/`, CM7 `Board/`, target Common and CubeIDE metadata |
| Unified host integration | `Simulation/Robot/` |
| Legacy full-runtime integration (retired) | Git history at `ca0af1a`; no active executable |
| NOR flash protocol and simulation storage | `Simulation/Renode/Storage/` and `Simulation/Storage/`; ownership cleanup deferred |
| SIL Kit transport and virtual hardware | `CANComm/SILKit/`, `Simulation/AvatarM_CAN/`, `Simulation/Guidance/` |

## Build consumers

- The [production source inventory](../cmake/production_sources.cmake) is
  shared by the root host controller, scheduler test and P05 build. Each
  target retains its own compilation and link policy.
- Root [CMake](../CMakeLists.txt) builds portable libraries, root host
  CANopen/StateMachine/Intercore tests (production master and controller) and additional simulation targets.
- [Shared SIL Kit build](../supervisor_silkit_sim.cmake) builds the virtual
  motor bank, GUI and independent protocol tests; the legacy runtime target
  and its integration registrations have been retired.
- [Unified runtime build](../Simulation/Robot/robot_simulation.cmake) compiles
  the target CM7 Supervisor, states, CANopen implementation, target Common IPC
  and trajectory stream, and target validation/playback services; it links
  portable libraries and host adapters.
- [CM7 CubeIDE resources](../Firmware/STM32H745/CM7/.project) link 34 root
  application C files: 18 ControlCore, 6 ServoDrive and 10 HandGuiding.
  The [CM7 build configuration](../Firmware/STM32H745/CM7/.cproject) also
  compiles the local Application, Common, Core and board source graph.
- [CM4 CubeIDE resources](../Firmware/STM32H745/CM4/.project) link the CM7
  validation storage bridge and trajectory storage service. CM4 owns physical
  storage callbacks; this link is not a second editable implementation.
- [ARM build tool](../Firmware/Tests/build_stm32.py) resolves the CubeIDE
  resource and include graphs. Do not change one build graph in isolation.

## Historical evidence

The complete C03 source inventory, consolidation decisions and verification
records remain available in [the original audit](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/153695b7f520a476d0cb7caffe76a6d754d2a4f0/docs/SOURCE_OWNERSHIP.md).
See [regression migration](REGRESSION_MIGRATION.md) for later verification
and known limitations.
