# GP Robot Studio

Independent subproject of the graduation project: Python desktop application in src/, MCU companion firmware in firmware/, desktop tests in tests/.

## Documentation

- [Product specification](docs/PRODUCT_SPEC.md): objectives, stack and features.
- [Architecture](docs/ARCHITECTURE.md): component responsibilities and MCU portability.
- [Communication protocol](docs/COMMUNICATION_PROTOCOL.md): serial handshake, commands, CANopen transactions and AVATAR manual references.

## Run the desktop application

From Studio/ in PowerShell:

```powershell
uv sync
uv run pytest
uv run robot-studio
```

The initial uv sync generates uv.lock; commit it after dependency resolution. Close other serial monitors and select the actual COM port. Desktop and firmware must both use protocol v3.

## Build the ESP32 companion firmware

From an ESP-IDF terminal in Studio/firmware/:

```powershell
idf.py set-target esp32
idf.py build
```

Review the low-level source and build output before flashing. Current scope is motor detection and explicit address commissioning. Apply and Save are separate; safely repower the same motor after confirmed saving and verify its new address. Do not use the GUI with a different firmware image. Use a single actuator/controller, rated supply, secured unloaded fixture and independent physical torque isolation with logic powered. No motion is authorized.

Motor detection is to be validated using the physical AVATAR motor and real MCU/CAN connection only. The remaining desktop tests check message formatting and parsing, not hardware behavior. Physical v1 detection succeeded on node 1; serial overflow was also observed. Protocol v2 detection succeeded on physical node 1. Physical node 3 and node 1 detection succeeded across a motor change; transceiver removal exposed CAN_STATE. Explicit CAN requalification was observed successfully; actual bus-off recovery remains untested. Node commissioning was observed working 1→7→1. The new Mode Testing tab implements isolated initialization and profile preview; build and physical validation pending. Common temporary operating parameters are written only during isolated initialization and verified. Controller heartbeat lifecycle and mode executors are pending. The motor-service platform boundary is implemented in source; STM32 integration has not been implemented or validated.

Mode 1/3 execution candidates require compilation and supervised hardware validation; Mode 7 remains unavailable until the 2 ms scheduler is qualified.
