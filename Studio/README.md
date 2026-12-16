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

The initial uv sync generates uv.lock; commit it after dependency resolution. Close other serial monitors and select the actual COM port.

## Test the portable motor service

With CMake and a host C compiler installed, from Studio/:

```powershell
cmake -S tests/firmware -B tests/firmware/build
cmake --build tests/firmware/build --config Debug
ctest --test-dir tests/firmware/build -C Debug --output-on-failure
```

These tests use the real CANopen SDO codec, a fake CAN backend and a simulated clock. They do not require ESP-IDF or hardware.

## Build the ESP32 companion firmware

From an ESP-IDF terminal in Studio/firmware/:

```powershell
idf.py set-target esp32
idf.py build
```

Review the low-level source and build output before flashing. The current first milestone is read-only motor detection. Do not use the GUI with a different firmware image. Use a single actuator/controller, rated supply, secured unloaded fixture and independent physical torque isolation with logic powered. No motion is authorized.

Desktop tests, ESP-IDF build and physical verification have not been confirmed here. The motor-service platform boundary is implemented in source; STM32 integration has not been implemented or validated.
