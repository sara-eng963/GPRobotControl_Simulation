# GP Robot Studio — Architecture

## 1. Design principles

Modular, simple and independently buildable. Motor functionality is validated using the physical AVATAR motor and real MCU/CAN connection only; no mock hardware backends. MCU portability is required from day one; motor-manufacturer portability is not. AVATAR-specific register definitions are acceptable. Avoid duplicating shared libraries and adding abstractions without a concrete purpose.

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
│   ├── worker.py
│   ├── communication/
│   │   ├── serial_transport.py
│   │   ├── protocol.py
│   │   └── connection.py
│   └── modules/
│       ├── mode_testing/       # Initialization and profile preview
│       └── motor_testing/
│       ├── view.py
│       ├── service.py
│       ├── decoder.py
│       └── avatar_object_dictionary.json
├── firmware/
│   ├── CMakeLists.txt
│   ├── sdkconfig.defaults
│   ├── main/                 # Entry point and ESP32 adapter
│   └── components/
│       ├── studio_protocol/
│       └── motor_service/   # Portable C motor logic
└── tests/
```

uv generates the dependency lockfile and virtual environment.

## 3. Desktop application

| File | Responsibility |
| --- | --- |
| __main__.py | Start Qt application |
| main_window.py | Window, connection controls and operation state |
| motor_testing/view.py | Motor Testing page |
| mode_testing/view.py | Mode Testing page: common configuration, initialization snapshot and profile preview |
| mode_testing/service.py | Initialization command through shared Connection |
| motor_testing/service.py | Motor detection command and response interpretation |
| motor_testing/decoder.py | Presentation-only interpretation of raw values |
| motor_testing/avatar_object_dictionary.json | Current AVATAR register definitions and manual references |
| communication/protocol.py | Encode commands and validate responses |
| communication/serial_transport.py | Open serial port, send and receive lines |
| communication/connection.py | Own serial session, handshake, request lifecycle and passive supervision |
| worker.py | Application coordinator; execute operations on one background Qt thread |

GUI actions delegate to the application worker. It owns one shared Connection and invokes MotorService for motor operations. MotorService uses Connection.request(); it does not open ports or perform handshakes. Connection uses protocol and serial transport. One ordinary request is outstanding at a time. The serial worker owns pySerial, starts the request and returns immediately to its Qt event loop. A worker-owned 10 ms timer performs bounded receive/parse work; port presence is checked every 500 ms. No blocking response loop or competing port readers. The existing request IDs and deadlines are retained. The communication layer has no Qt or motor-service dependency. Passive supervision detects reported port removal and observed serial faults, not every silent MCU failure.

## 4. Firmware

| Component | Responsibility |
| --- | --- |
| main/main.c | Composition root, serial reception and one-time boot marker |
| main/esp32_platform.c | TWAI initialization, transport health, ESP timer and FreeRTOS wait |
| studio_protocol | Command parsing, dispatch and response formatting |
| motor_service | Node detection, address configuration and correlated SDO owner |
| motor_initialization.c | MCU-independent shared isolated initialization policy |
| Shared CANopen library | SDO encoding and decoding |
| CAN backend | CAN send, receive and transport health |

```text
Desktop: GUI -> Worker -> Motor service -> Connection -> Serial transport
                                                   |
                                              USB serial
                                                   |
MCU: Entry point -> Studio protocol -> Motor service -> CAN interface
                                                             |
                                                        CAN backend
                                                             |
                                                        AVATAR motor
```

Current firmware initializes TWAI once per boot. A dedicated FreeRTOS UART RX task frames commands into a bounded copy queue. The original main task owns CAN and stdout, drains CAN traffic while idle, and dispatches line-delimited HELLO, DETECT, CAN_RECOVER, APPLY_NODE, SAVE_NODE and MOTOR_INIT commands; no periodic READY announcements. Existing diagnostic commands still execute synchronously on the MCU CAN owner, but no longer block UART reception or the desktop worker event loop. Queue overflow latches a link fault and discards pending commands. Future long-running tests must use a short START acknowledgment and a cooperative MCU state machine; a Stop mailbox and independent heartbeat scheduling are not implemented by this change. Explicit AVATAR address/save and common initialization downloads are allowed under isolated disabled-state checks. Producer changes use targeted PRE-OP if needed. No enable, motion or automatic motor recovery. CAN_RECOVER is an explicit transport-only command; the motor service gates it on absence of a latched SDO fault and delegates to the platform.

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

## 6. MCU independence: platform boundary

```text
Portable Studio protocol + AVATAR motor operations
                       |
       CAN transport / health / timing interfaces
                       |
        ESP32 TWAI or future STM32 FDCAN adapter
```

The motor service now accepts a MotorServicePlatform structure at initialization. It contains the existing CanBackend interface and platform callbacks for detection qualification, health, status reporting, explicit recovery, monotonic time and wait. The ESP32 adapter implements them using the existing TWAI backend, ESP timer and one FreeRTOS tick. main.c constructs the adapter and injects it once. Reinitialization is rejected so it cannot clear a latched fault. The motor service source has no ESP-IDF or FreeRTOS includes.

The adapter must supply bounded CAN send/receive operations, honest transport health, a monotonic microsecond clock and a short bounded wait that allows time and receive processing to advance. The current service is single-owner and synchronous. The TX ownership fence remains enabled. Each explicit DETECT starts a fresh passive observation and a read-only transport diagnostic epoch. Historical idle bus errors can be baselined only with an error-active controller, zero TEC/REC, no lost RX, no uncertain TX and an empty completed TX path. Counters and the strict regression diagnostic remain unchanged. Passive discovery failures can be retried manually; uncertain exchanges preserve their original lock reason. Motor swaps are supported without restarting the MCU when these conditions hold. The current interface supports diagnostics and isolated configuration, not real-time motion control. STM32 support would require an adapter, target build configuration and serial I/O integration. The ESP-IDF build still links the shared CAN protocol component; an alternate platform must link the same generic CANopen codec. No generic motor-vendor framework is needed.

The existing protocol dispatcher and AVATAR register definitions can remain common. Do not duplicate CANopen codecs or copy regression application entry points.

## 7. Verification status

The motor-service source boundary is implemented. Motor functionality will be validated on physical hardware only. The remaining desktop tests check serial message encoding and dictionary interpretation without emulating a device. Physical v1 and v2 detection on node 1 succeeded. v2 reconnect attempts also produced stale READY replies and binary overflow; the connection refactor succeeded in a subsequent handshake and detection; motor replacement produced a generic session lock. Read-only motor replacement was observed (node 3 then node 1); missing-motor testing encountered serial corruption and accidental transceiver removal produced CAN_STATE. Operator-requested CAN requalification and node changes 1→7→1 have been observed on hardware. Actual bus-off recovery remains untested. Mode Testing phase 1 adds the initialization policy; hardware retest is pending. Common configuration is independent of mode; the controller heartbeat service and mode executors are not implemented. STM32 integration remains pending. Review low-level code before flashing. See [Communication Protocol](COMMUNICATION_PROTOCOL.md) for exact transactions and [README](../README.md) for build steps.


## Concurrency decision

Retain a single serial owner and a single CAN owner. Qt queued signals are the cross-thread boundary; the existing pySerial byte transport uses non-blocking receive, with a bounded write timeout. FreeRTOS copies UART commands across a queue; the portable motor service has no RTOS dependency. No extra serial reader, generic thread pool, shared CAN descriptor, or new dependency. A timer callback must not perform a blocking CAN exchange. Future Mode 7 work requires a measured 2 ms deadline scheduler on the CAN owner, not a Qt timer or the 100 Hz RTOS tick. Existing firmware command execution is unchanged; asynchronous movement and session heartbeat are still separate implementation work.

References: [Qt thread affinity and queued signals](https://doc.qt.io/qt-6/threads-qobject.html), [Qt timers](https://doc.qt.io/qtforpython-6/overviews/qtcore-timers.html), [pySerial API](https://pyserial.readthedocs.io/en/stable/pyserial_api.html), [ESP-IDF queues](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/system/freertos_idf.html), [ESP Timer constraints](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/system/esp_timer.html).

### Executable bench modes

The single CAN owner services a nominal 100 ms controller heartbeat after successful common initialization, advances Mode 1/3 test state between UART commands, and returns START acknowledgment before enable. The desktop polls correlated MODE_STATUS at 250 ms while initialized. A 3 s session lease requests stopping if the host disappears. Mode 1 uses the regression SDO absolute/relative sequence; Mode 3 uses its signed demand sequence. Shared settings are verified, not silently overwritten. Stop is a controlled request, not an independent safety function. Transport uncertainty latches a fault and terminates heartbeat; no automatic recovery. The initial Mode 1/3 implementation did not execute Mode 7: its 2 ms RPDO/SYNC scheduling cannot use the existing 100 Hz task tick. The subsequent candidate is described below.

UART Stop ingress sets a portable atomic notification in addition to the queued request. The CAN owner checks it before a subsequent motion download; the current SDO remains correlated to its response. Stop timing remains subject to the current bounded CAN transaction and physical motor response. Mode 7 uses the separate real-time stream path described below.

### Shared motion execution foundation

`motion_profile.c/h` owns reusable trajectory math and the fixed `MOTION_REGRESSION_MODE7` test profile (16384 counts, 2000 ms legs, 500 ms holds, one round). Profile configuration is not exposed to the desktop or wire protocol. `motion_scheduler.c/h` owns absolute 2 ms release/phase measurement via an injected monotonic clock. `esp32_platform.c` owns the ESP timer wake mechanism; the shared CAN backend has a Studio-only timestamped receive queue and deadline-aware send API, with existing SDO send behavior preserved. `motor_service.c` remains the single CAN owner and session coordinator. No duplicate Mode 7 application or second CAN owner. Mode 7 Prepare invokes the internal timing preflight while the drive remains disabled, servicing heartbeat and receive traffic. Preflight alone is not a live PDO test. The subsequent live candidate is described below; actual physical bus timing, stream stop and retained-SYNC exit have not yet been qualified. Candidate profile ranges are inherited/restricted from DMODE7; not manufacturer limits. No production release.

### Mode 7 live regression candidate

The fixed one-round profile uses the same Prepare/Start/Stop and single CAN owner. Prepare includes disabled timing preflight, mapping verification, PRE-OP synchronous RPDO4 type selection and neutral target. Common settings are not overwritten; the regression requires current limit 3503 and profile speed 100. Start uses CW6/7/15, bounded stationary checks, then `motion_stream.c/h` runs absolute 2 ms cycles through the deadline-aware backend. No SDO or synchronous UART output during streaming; correlated status responses use a bounded serial output queue. The same owner dispatches Stop and lease expiry between cycles, with atomic Stop ingress checked before RPDO and SYNC. TPDO4 must follow confirmed RPDO completion and precede SYNC. A stop/fault with an unconfirmed staged target locks out rather than flushing with SYNC. Completion or a clean boundary Stop disables, checks stationary readbacks, and attempts temporary SYNC/type restoration while disabled; failed or ambiguous restoration locks out. No new automatic recovery. Callback timestamps are software timestamps; physical bus timing, stop reserve, retained-target behavior, actual tracking and mode exit remain to be validated on the isolated fixture. No production qualification.

### Real-time owner and early release

Studio uses a pinned CAN owner on core 1, priority 18, stack 8192 bytes, and UART RX/TX on core 0, priority 5, matching the original DMODE7 core/priority allocation. The owner initializes TWAI and the ESP timer itself. All CAN work remains single-owner. Both disabled preflight and live interpolation use the shared absolute release helper: sleep with esp_timer until 350 us before release, then wait on the monotonic clock with interrupts enabled. No RPDO before release, no catch-up, no change to the 2000 us period, 250 us release limit, 1400 us SYNC phase or 100 us SYNC lateness limit. The 350 us lead is an engineering candidate, not a verified timing guarantee. No change to trajectory, stop or fault-recovery policy. Post-run diagnostics separate early timer wake lateness, entry lateness, missed early-wake windows, completed-cycle duration and command-dispatch duration. Build and hardware requalification pending.

### Unified motor lifecycle and recovery

`motor_lifecycle.c/h` owns common register snapshots, disabled/stationary classification, watchdog qualification, retained-SYNC normalization, and fault disposition. `motor_initialization.c` owns common parameter configuration and invokes lifecycle recovery through its existing single-owner I/O adapter. A qualified retained Mode 7 watchdog stop requires explicit independent pending-demand clearance attestation in the existing Initialize confirmation; the firmware accepts the attestation only as operator input, not proof from readbacks. Under continuous physical torque isolation, watchdog heartbeat restoration is followed by three disabled snapshots, then PRE-OP and temporary SYNC-off readback if required. No SYNC, RPDO, target write, NMT reset or enable is issued. The original PDO type is not inferred or overwritten after reboot. Initialization remains separate from Prepare and Start. In the same session, a local release/cycle deadline fault with matched completed PDO counts, no pending target and a healthy route attempts the existing verified Mode 7 disable and configuration restoration; it remains a failed test with explicit reinitialization required. Other faults preserve the existing lockout. Existing Modes 1/3 motion profiles and their transport lockouts are unchanged. This is an implementation candidate, not validated hidden-target clearance or production qualification.

### Observed settings versus requested settings

Entry qualification is node-independent and no longer treats factory heartbeat interval, timeout, or current limit as identity signatures. Observe and validate existing register values, require stable stationary/disabled or qualified CW2 startup observations, then apply and verify selected common settings. The vendor v1.6 manual describes heartbeat intervals in milliseconds, consumer encoding and the 0..10009 current-limit register including its duration digit. A nonzero retained position cache in the CW2 startup path requires explicit independent pending-demand qualification; it is not cleared by initialization. Only the known CW2 Mode 1 startup state permits the initial disable write. Watchdog recovery requires the consumed heartbeat to be Studio's node 127. Current magnitude/duration increases are refused. Existing 36 V bench electrical envelope, receive freshness, motion regression limits and supported modes remain unchanged. Nonstandard observed heartbeat values are accepted only if actual discovery/freshness checks pass; heartbeat-disabled or excessively slow producers are not supported by this discovery path. J4–J6 model compatibility, supply ratings, electrical limits and hardware qualification remain to be established. No claim of arbitrary CANopen drive support.

### Shared configurable settling

`motor_settling.c/h` provides a bounded consecutive-sample window shared by Mode 1 position settling and Mode 1/3 post-disable settling. Modes 1 and 3 capture timeout, count and minimum sample interval at Prepare. Mode 1 waits for the existing position and stationary predicates after each move, then requalifies on fresh samples before issuing the next demand; a transient velocity excursion resets the streak rather than triggering a one-sample POSITION_NOT_SETTLED fault. Each window is bounded, the original target travel and acquisition deadline remain, and the existing relative staging checks remain immediate containment guards. Mode 1 Stop retains its 4 s overall pre-disable deadline. Mode 3 retains its movement and pre-disable Stop behavior. Mode 7's qualified fixed interpolation and stationary policy are unchanged. Firmware and host update together.

### Desktop session authorization audit

Mode Testing now derives Prepare availability from a verified common-settings readback, actual firmware state, detected node and connection/operation availability rather than a sticky dirty flag. A successful Prepare captures the exact submitted arguments; polling alone cannot authorize Start. Changes to settling require Prepare, not Initialize. Changes to common settings require Initialize unless the values again match the verified readback. Fault/off invalidates both authorizations. MainWindow ignores prior-session polling while a non-mode operation is pending and tracks submitted arguments. The worker returns an explicit error for a rejected concurrent operation instead of silently leaving the GUI busy. The view explains any Prepare blocker. No firmware motion behavior, safety limits, serial wire format or new confirmation controls are changed in this desktop audit.
