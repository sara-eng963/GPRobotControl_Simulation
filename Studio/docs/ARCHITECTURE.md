# GP Robot Studio — Architecture

## 1. Design principles

Modular, simple and independently buildable. MCU portability is required from day one; motor-manufacturer portability is not. AVATAR-specific register definitions are acceptable. Avoid duplicating shared libraries and adding abstractions without a concrete purpose.

## 2. Project structure

```text
Studio/
├── README.md
├── docs/
│   ├── PRODUCT_SPEC.md
│   ├── ARCHITECTURE.md
│   └── COMMUNICATION_PROTOCOL.md
├── pyproject.toml
├── src/robot_studio/
│   ├── __main__.py
│   ├── main_window.py
│   ├── communication/
│   │   ├── serial_transport.py
│   │   ├── protocol.py
│   │   └── worker.py
│   └── modules/motor_testing/
│       ├── view.py
│       └── service.py
├── firmware/
│   ├── CMakeLists.txt
│   ├── sdkconfig.defaults
│   ├── main/main.c
│   └── components/
│       ├── studio_protocol/
│       └── motor_service/
└── tests/
```

uv generates the dependency lockfile and virtual environment.

## 3. Desktop application

| File | Responsibility |
| --- | --- |
| __main__.py | Start Qt application |
| main_window.py | Window, connection controls and operation state |
| motor_testing/view.py | Motor Testing page |
| motor_testing/service.py | Handshake and motor detection workflow |
| communication/protocol.py | Encode commands and validate responses |
| communication/serial_transport.py | Open serial port, send and receive lines |
| communication/worker.py | Run serial operations on a background Qt thread |

GUI actions delegate to the worker, which invokes the motor service. The service uses the protocol and transport. One operation is outstanding at a time. Protocol and transport are independent of Qt. The current worker knows MotorService; generalize dispatch only when a second module requires it.

## 4. Firmware

| Component | Responsibility |
| --- | --- |
| main/main.c | Initialization, serial reception and readiness announcement |
| studio_protocol | Command parsing, dispatch and response formatting |
| motor_service | Node detection and validated AVATAR SDO reads |
| Shared CANopen library | SDO encoding and decoding |
| CAN backend | CAN send, receive and transport health |

```text
Desktop: GUI -> Worker -> Motor service -> Protocol / Serial transport
                                                   |
                                              USB serial
                                                   |
MCU: Entry point -> Studio protocol -> Motor service -> CAN interface
                                                             |
                                                        CAN backend
                                                             |
                                                        AVATAR motor
```

Current firmware initializes TWAI once per boot. The main loop drains CAN traffic while idle, announces READY and dispatches line-delimited commands. DETECT runs synchronously. No configuration writes, enable, motion or automatic motor recovery are implemented.

## 5. Current platform: ESP32

| Parameter | Value |
| --- | --- |
| MCU | ESP32-WROOM-32 |
| Build | ESP-IDF (project target 6.1) |
| Serial | UART0, 115200 baud |
| CAN backend | TWAI, classical CAN, 1 Mbit/s |
| Pins | TX GPIO21, RX GPIO22 |
| TX lifecycle | Existing descriptor ownership fence enabled; no ACK bypass |
| Initialization | Once per boot |

Existing shared dependencies (not copied):
- [Generic CAN backend interface](../../CANComm/can_backend.h)
- [CANopen codecs](../../CANComm/CANopen/)
- [ESP32 CAN protocol component](../../Firmware/ESP32/Tests/ESP32_Motor_Testing/components/can_protocol/)
- [Motor regression runbook](../../Firmware/ESP32/Tests/ESP32_Motor_Testing/REGRESSION_RUNBOOK.md)

## 6. MCU independence: required architecture, not yet achieved

```text
Portable Studio protocol + AVATAR motor operations
                       |
       CAN transport / health / timing interfaces
                       |
        ESP32 TWAI or future STM32 FDCAN adapter
```

The current motor service calls can_twai_init(), can_twai_diag_clean(), esp_timer_get_time() and vTaskDelay() directly. These are platform dependencies that must be removed from portable motor-service logic.

Required boundary: MCU entry point owns platform initialization; motor service receives a CAN interface, transport health access and timing/wait operations. Preserve backend failure handling and the existing TX ownership guard. Platform adapters implement these operations. STM32 is not implemented or tested; no generic motor-vendor plugin framework is required.

The existing protocol dispatcher and AVATAR register definitions can remain common. Do not duplicate CANopen codecs or copy regression application entry points.

## 7. Verification status

Initial source implementation only. ESP-IDF build, desktop tests, backend portability and hardware behavior have not been verified here. Review low-level code before flashing. See [Communication Protocol](COMMUNICATION_PROTOCOL.md) for exact transactions and [README](../README.md) for build steps.
