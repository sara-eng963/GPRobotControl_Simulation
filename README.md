# Robot control firmware and simulation

Six-axis robot control software with CANopen / CiA-402 AVATAR M drives,
kinematics and trajectory planning, F/T-based hand-guiding, trajectory
storage and an operator HMI. The repository contains STM32H745 dual-core
firmware and a PC simulation using FreeRTOS POSIX and SIL Kit.

**Status:** software integration and simulation are not physical commissioning
or authorization for robot motion. See [firmware status](Firmware/README.md).

## Start here

Run the current unified simulation from the repository root:

~~~bash
./scripts/run_robot_simulation.sh
~~~

This launches the host-only production-source CM7 Supervisor and CM4
storage/playback services, six virtual CANopen drives, operator panel,
virtual F/T GUI and passive CAN monitor. Open
[can_robot_visualizer.m](MATLAB/can_robot_visualizer.m) manually in Windows
MATLAB for UDP visualization. The unified launcher does not start or close
MATLAB; `--matlab` is disabled.

For setup, smoke tests, verification, logs and troubleshooting, see the
[unified simulation guide](docs/UNIFIED_ROBOT_SIMULATION.md).

## Source ownership

| Directory | Responsibility |
| --- | --- |
| [ControlCore](ControlCore) | Robot configuration, kinematics, math, trajectory generation and execution buffers |
| [CANComm](CANComm) | Canonical CAN transport/protocol helpers and SIL Kit backend |
| [ServoDrive](ServoDrive) | AVATAR M / CiA-402 protocol and joint-drive adapters |
| [StateMachine](StateMachine) | Canonical shared state logic and production interface forwarding headers |
| [HandGuiding](HandGuiding) | F/T transport and processing, admittance and command gating |
| [Intercore](Intercore) | Canonical IPC, validation, HMI lifecycle and trajectory storage/streaming services |
| [Firmware/STM32H745](Firmware/STM32H745) | Authoritative STM32 target: CM7 application, CM4 services, shared target IPC, board and vendor code |
| [Simulation](Simulation) | Production-source host runtime, virtual drives, F/T and storage models, Renode |
| [HMI](HMI) / [MATLAB](MATLAB) | Operator applications and visualization |
| [scripts](scripts) / [Firmware/Tests](Firmware/Tests) | Launchers, analysis, builds and regression tools |

The unified `robot_simulation` target builds production CM7 Supervisor,
CANopen and state sources together with target IPC/storage services and
host-specific adapters. The older full-runtime target and duplicate master,
Boot, PathExecution, Supervisor and stream adapter implementations have been
retired. All controller regressions use the authoritative production sources.
Root compatibility headers forward to the production declarations. Shared CAN, StateMachine
and Intercore definitions are edited at repository root. Target forwarding
headers and compatibility translation units preserve existing build paths.
Portable math, drive and guidance sources are linked via CubeIDE resources.
See [firmware source ownership](Firmware/README.md).

## Build and test

Host prerequisites: CMake 3.28+, C/C++ compilers, raylib Linux development
dependencies, initialized Git submodules and the POSIX FreeRTOS kernel
at `../FreeRTOS-Kernel`, pinned for reproducibility to upstream commit
`8be86d4a24fd4091f8f4192018423ab590f408db`. Use SIL Kit 5.0.7 for network
simulation. See the [dependency setup](docs/UNIFIED_ROBOT_SIMULATION.md#1-dependencies).
The STM32 firmware separately vendors FreeRTOS 10.6.2.

~~~bash
git submodule update --init --recursive
cmake -S . -B build/host -DENABLE_SILKIT=ON -DSILKIT_ROOT=/path/to/SilKit
cmake --build build/host -j8
ctest --test-dir build/host --output-on-failure -j4
~~~

Use `ENABLE_SILKIT=OFF` for host tests that do not require SIL Kit. Renode
QSPI regressions register when Renode and the ARM toolchain are available.

STM32 builds and integration checks (ARM GNU GCC/newlib required):

~~~bash
python3 Firmware/Tests/build_stm32.py --core CM7
python3 Firmware/Tests/build_stm32.py --core CM4
python3 Firmware/Tests/check_firmware_integration.py
~~~

See [firmware build instructions](Firmware/README.md) before using CubeIDE
or regenerating CubeMX files.

## Configuration and generated outputs

- `HAND_GUIDING_*`: hand-guiding settings.
- `SIM_STORAGE_BACKEND`, `SIM_FLASH_TEST_MODE`: simulation storage/fault selection.
- `HOST_TIMING_CSV`: host timing recording.
- `BUILD_DIR`, `SIMULATION_LOG_DIR`, `TIMING_RESULTS_DIR`: build, log and benchmark locations.

Use ignored build directories or out-of-tree builds. Run standalone tests
from a build or temporary directory. Keep generated storage images, logs,
CSV files and review bundles out of tracked source. Current builds use the
checked-in tree, not historical patch installers.

## Documentation and evidence

- [Unified simulation](docs/UNIFIED_ROBOT_SIMULATION.md)
- [Firmware build, ownership and safety boundary](Firmware/README.md)
- [Source ownership audit and consolidation rules](docs/SOURCE_OWNERSHIP.md)
- [Simulation and regression paths](Simulation/README.md)
- [Memory benchmarking](docs/MEMORY_BENCHMARK.md)
- [Trajectory prefetch](Simulation/Storage/PREFETCH_README.md)
- [W25Q512JV storage](Simulation/Renode/Storage/W25Q512JV_README.md)
- [Historical milestone reports and tools](Firmware/History/README.md)

Historical review ZIPs and patches removed during cleanup remain recoverable
from Git history; they are not required for current builds.
