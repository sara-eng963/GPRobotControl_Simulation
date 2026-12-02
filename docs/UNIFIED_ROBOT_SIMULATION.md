# Unified robot simulation

Current entry point: `./scripts/run_robot_simulation.sh`.
Use the checked-in repository directly. No delivery ZIP, patch installer or
separate installation checkout is required.

This is a **host-only** simulation. It compiles production CM7 application
sources and target IPC/storage services into the FreeRTOS POSIX runtime, with
virtual board inputs, six SIL Kit CANopen drives and simulated NOR flash.
It does not establish hardware commissioning, physical safety, real motor
dynamics or physical timing.

## 1. Dependencies

Use a Linux filesystem checkout under WSL (Ubuntu 24.04/WSLg) for the
Linux runtime. MATLAB runs independently on Windows. From the repository root:

~~~bash
sudo apt-get update
sudo apt-get install -y build-essential cmake python3 curl unzip pkg-config \
  libgl1-mesa-dev libx11-dev libxrandr-dev libxi-dev libxcursor-dev \
  libxinerama-dev gcc-arm-none-eabi libnewlib-arm-none-eabi
git submodule update --init --recursive
cmake --version
~~~

CMake 3.28 or newer is required. Reuse existing dependencies. The host build
expects `../FreeRTOS-Kernel`. The verified local host checkout is the
[upstream commit 8be86d4a24](https://github.com/FreeRTOS/FreeRTOS-Kernel/commit/8be86d4a24fd4091f8f4192018423ab590f408db),
not a tagged release. CI uses the same exact revision. If the sibling checkout
is absent, install it as follows:

~~~bash
if [ ! -e ../FreeRTOS-Kernel ]; then
  git init ../FreeRTOS-Kernel &&
  git -C ../FreeRTOS-Kernel fetch --depth 1 \
    https://github.com/FreeRTOS/FreeRTOS-Kernel.git 8be86d4a24fd4091f8f4192018423ab590f408db &&
  git -C ../FreeRTOS-Kernel checkout --detach FETCH_HEAD
fi
git -C ../FreeRTOS-Kernel rev-parse HEAD
git -C ../FreeRTOS-Kernel status --short
~~~

Expected HEAD: `8be86d4a24fd4091f8f4192018423ab590f408db`, clean status.
Do not automatically replace an existing dependency checkout. Other host
kernel revisions require separate verification. The target firmware vendors
FreeRTOS 10.6.2 independently.

Recorded WSL tools: Ubuntu GCC 13.3.0, ARM GNU GCC 13.2.1, CMake 3.28.3,
Renode 1.17.0. These are observed versions, not exact pins for all CI packages.

Install or reuse SIL Kit 5.0.7 for Ubuntu 24.04 x86_64 and point
`SILKIT_ROOT` to the SDK directory containing `bin/sil-kit-registry`.
For the full verification gate, install Renode 1.17.0 and make `renode`
available on PATH, along with ARM GNU GCC/newlib. Obtain release packages from
[SIL Kit releases](https://github.com/vectorgrp/sil-kit/releases/tag/v5.0.7)
and [Renode releases](https://github.com/renode/renode/releases/tag/v1.17.0).

~~~bash
export SILKIT_ROOT="$HOME/silkit_test/SilKit-5.0.7-ubuntu-24.04-x86_64-gcc/SilKit"
test -x "$SILKIT_ROOT/bin/sil-kit-registry"
~~~

Adjust the path for your existing SDK. Do not overwrite a working dependency
checkout.

## 2. Interactive simulation

Open Windows MATLAB manually and run your own visualizer or
[can_robot_visualizer.m](../MATLAB/can_robot_visualizer.m). Then run:

~~~bash
./scripts/run_robot_simulation.sh
~~~

The launcher selects `robot_simulation`, starts the SIL Kit registry, six
virtual drives, production-source Supervisor runtime, operator panel, virtual
F/T GUI and passive CAN monitor. MATLAB receives UDP telemetry on port 5005.
If the detected Windows host IP is unsuitable, override `MATLAB_IP` with
the actual Windows destination IP; allow UDP 5005 through Windows Firewall.
For mirrored networking, localhost may be appropriate.

The launcher never launches or closes MATLAB. `--no-matlab` explicitly
selects the default behavior; `--matlab` is rejected.

In the virtual operator panel, wait for IDLE, select LINE, apply/release
virtual force, record distinct settled points, validate/preview and replay.
Pause/resume and fault behavior can be exercised in simulation. E-stop remains
latched; restart the simulation for a new simulated authorization session.
Ctrl-C stops owned simulation participants, not your independent MATLAB session.

Use `--no-build` only when the existing binaries match the source you intend
to test. The default build directory is `build/robot-simulation`; the default
interactive logs are under `build/robot-simulation/logs/virtual-ft/`.
`BUILD_DIR` and `SIMULATION_LOG_DIR` override those base locations.

## 3. Startup smoke test

~~~bash
./scripts/run_robot_simulation.sh --headless --duration 15
~~~

This checks zero-wrench startup and participant liveness only, without GUI or
MATLAB rendering. It does not verify teaching, trajectory replay, timing or
end-to-end acceptance.

## 4. Full software verification

Close other simulation instances and virtual F/T senders first. Choose a new
output directory outside the repository:

~~~bash
./scripts/run_robot_simulation.sh --verify \
  --output "$HOME/robot-verification-$(date +%Y%m%d-%H%M%S)"
~~~

The verifier configures/builds all targets, checks the required CTest
registrations, runs the complete registered suite, and runs the independent
P05 acceptance runner (including mutation checks, ARM builds and evidence
gates). Missing dependencies, missing tests, failed checks and NOT RUN
conditions must not be reported as PASS. The output directory must not
already exist and must be outside the source checkout.

Inspect `summary.json` and the retained logs. Do not suppress failing tests
or retry until a pass to conceal intermittent failures. The gate exercises UDP telemetry and MATLAB
helper contracts, not native Windows MATLAB rendering. `--verify` and
`--headless` are mutually exclusive.

## 5. Source and historical boundaries

The unified composition is defined in
[robot_simulation.cmake](../Simulation/Robot/robot_simulation.cmake).
The older `supervisor_silkit_sim` executable is retired. The retained
behavioral coverage runs against the production-source runtime; native
protocol and independent SIL Kit fixtures are registered in root CTest.
See [Simulation README](../Simulation/README.md) for the test entrypoints.

The original ZIP-based installation guide is preserved in Git history at
commit `44476c1`. Its optional MATLAB autostart instructions no longer apply
to the unified launcher. Do not rerun historical installers against this
checkout. For STM32 builds and physical commissioning limitations, see
[Firmware README](../Firmware/README.md).
