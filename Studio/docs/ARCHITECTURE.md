# GP Robot Studio — Architecture

## Design

One serial owner, one CAN owner, portable C control logic, AVATAR-specific register semantics. Reuse existing CANopen codecs and regression evidence; no copied regression application entry points or mock motor backend.

```text
Desktop UI ── Qt signals ── Worker ── Connection ── pySerial
                                                        │ USB serial
MCU UART RX/TX ── queues ── Studio protocol ── motor service
                                               │
                                  MotorServicePlatform
                                               │
                                  TWAI or CAN0 / CANopen ── AVATAR
```

## Desktop

| Component under src/robot_studio/ | Responsibility |
| --- | --- |
| main_window.py | Application coordination, tabs, operation state |
| worker.py | Single Qt serial-owner thread; bounded receive polling (10 ms) |
| communication/serial_transport.py | Nonblocking line transport, port lifecycle |
| communication/connection.py | Handshake, one outstanding request, correlation/deadlines, passive port monitoring (500 ms) |
| communication/protocol.py | Encode commands and validate exact response fields |
| modules/motor_testing/ | Detection, address commissioning, manual-backed decoder |
| modules/mode_testing/service.py | Initialize and mode commands on shared connection |
| modules/mode_testing/session.py | Verified settings and submitted preparation authorization |
| modules/mode_testing/view.py | Common settings, fixed profiles, settling controls, live status |
| modules/activity_log/model.py | Bounded capture and validated event/milestone aggregation |
| modules/activity_log/view.py | Searchable event/raw table, copy/export and scroll following |

The desktop requests MODE_STATUS nominally every 250 ms in a live initialized session. The activity log is presentation-only: raw polling is retained but not shown as repeated events. SDO progress is logged per step; Mode 7 progress is grouped in 10% buckets. Events retain 1000 rows; raw capture retains 20000 lines, with eviction counts shown. Raw export includes timestamps and captured line text, not a binary CAN trace. Copy uses selected rows or the filtered view. Export is manual; there is no persistent log database.

## Firmware

| Component under firmware/ | Responsibility |
| --- | --- |
| main/main.c | Pinned tasks, bounded command/reply queues, atomic Stop ingress |
| main/esp32_platform.c | TWAI, transport health, monotonic clock, esp_timer wait |
| components/studio_protocol/ | Parse commands, dispatch, format responses |
| components/motor_service/motor_service.c | Single-owner detection, commissioning, SDO transactions, session and mode executors |
| motor_initialization.c/h | Apply and verify common configuration |
| motor_lifecycle.c/h | Entry classification, shared readbacks, watchdog/SYNC recovery and fault policy |
| motor_settling.c/h | Bounded consecutive-sample qualification |
| motion_profile.c/h | Fixed regression profile and integer trajectory calculation |
| motion_scheduler.c/h | Absolute release timing and preflight |
| motion_stream.c/h | Deadline-aware RPDO/TPDO/SYNC cycle |

Shared dependencies: [CAN backend interface](../../CANComm/can_backend.h), [CANopen codecs](../../CANComm/CANopen/), [ESP32 CAN protocol component](../../Firmware/ESP32/Tests/ESP32_Motor_Testing/components/can_protocol/). The motor service receives MotorServicePlatform once; its portable logic has no ESP-IDF/FreeRTOS includes. STM32 requires an alternative platform adapter and build, not a new desktop protocol.

### Tiva C platform adapter

| Component under Firmware/TivaC/ | Responsibility |
| --- | --- |
| studio_main.c | Single-owner UART command loop, bounded command queue, realtime reply callback |
| tiva_platform.c/.h | TM4C123GH6PM CAN0 register-level backend, Timer0 monotonic clock, UART0 transport, MotorServicePlatform callbacks |
| studio_syscalls.c | Minimal newlib syscall stubs for the UART-only Studio image |
| build.ps1 | Separate V5 (`j6_can.bin`) and Studio (`-Studio`, `studio_j6.bin`) build targets |
| flash.ps1 | ICDI backup/program/verify with `-Studio` image selection |

The Tiva adapter preserves the V5 CAN0 setup: 80 MHz, 1 Mbit/s, BRP=4 (50 ns/tq), TSEG1=15, TSEG2=4 (80% sample point), SJW=4, DAR=0. Receive uses objects 1-16 as a standard-data FIFO for node discovery; transmit uses object 32. The shared motor service and serial protocol are unchanged. Tiva C leaves optional `recover_isolated_sdo` and `recover_idle_heartbeat` unset; `CAN_RECOVER` targets transport reconfiguration only. A command-queue overflow stops/ends active work, reports `STUDIO_LINK_FAULT,COMMAND_QUEUE_OVERFLOW`, discards queued commands and then resumes accepting a fresh host handshake. Studio-on-Tiva implementation is build-verified only; J6 hardware validation remains pending.

## Lifecycle

```text
Detect → qualify entry → Initialize (disabled)
       → Prepare → Start → Running → Complete / Stopped
                                  ↘ Fault
Fault → explicit requalification / Initialize, if allowed
```

Initialization reads 18 objects in stable snapshots, accepts supported observed settings rather than factory defaults, establishes disable where required, then writes changed common values and verifies readbacks. It does not save parameters or enable motion.

Qualified heartbeat loss: restore node 127 heartbeat, verify disabled state, normalize retained Mode 7 SYNC in PRE-OP if required. Independent pending-demand qualification is mandatory; register readback does not prove hidden buffer clearance. Unknown prior PDO type is not inferred after reboot.

Start acknowledges before enable; Stop uses a queued command plus atomic ingress notification. The owner completes any outstanding correlated SDO and prevents further motion downloads. The session lease is 3 s; host loss requests stopping. Heartbeat is nominally 100 ms. Software Stop is not a certified or independently guaranteed stop mechanism.

Mode 1 and 3 use cooperative SDO steps. Mode 1 requalifies a stationary sample streak before issuing the next target; both use bounded final disabled-state settling. Mode 3 retains its existing velocity/travel checks and dwell.

## ESP32 real-time execution

| Parameter | Value |
| --- | --- |
| CAN | TWAI classical CAN, 1 Mbit/s, TX GPIO21, RX GPIO22 |
| UART | 115200 baud, 8N1 |
| CAN owner | Core 1, priority 18, 8192-byte stack |
| UART RX/TX | Core 0, priority 5 |
| FreeRTOS tick | 100 Hz |
| Mode 7 cycle | 2000 µs absolute, esp_timer, 350 µs early wake |
| SYNC phase | 1400 µs after cycle release |
| Deadline checks | Release ≤250 µs late, SYNC slot ≤100 µs late, finish before next release |

Mode 7 Prepare runs a disabled timing preflight with no RPDO/SYNC/enable, checks PDO mappings and selects synchronous RPDO4 in PRE-OP. Start uses verified enable stages and then stages one target per cycle. A confirmed RPDO4, one correlated TPDO4 and confirmed SYNC are required. No catch-up or automatic resend. No SDO or blocking UART log output in the active stream; UART replies use a bounded queue. The backend maintains its descriptor ownership fence and records software callback timestamps. These are not physical wire timestamps.

Normal completion or clean-boundary Stop verifies disable/stationary state and restores temporary SYNC/PDO type. An explicitly qualified local timing failure with a healthy route and matched completed counts can use the same cleanup, but remains a failed test. Uncertain PDO, transport or protocol failures lock out. Recover CAN does not clear these locks. An ESP32 queue fault terminates command dispatch and requests session termination; the Tiva C queue fault also stops/ends active work and reports the link fault, then clears the queue so a fresh handshake can reconnect without an MCU reset. See [Validation](VALIDATION.md) for remaining recovery and timing limitations.

### Shared backend hardening candidate

Ordinary and deadline TX share the same owned descriptor and completion engine; all builds use driver idle fences. The callback sequence records active ownership, not a unique wire transaction ID. A 128-frame timestamped RX queue, separate loss counters and quarantine sink avoid permanent queue growth after an invalid epoch. First fault and newest 32 error events are retained with lifetime counters and coherent ISR/task snapshots. Recovery is explicit, quiescence-gated and independent of motor authorization. No SDK patch, raw register access, new retry policy or motor-profile change.

The installed SDK remains unmodified. The historical fence-OFF configuration is superseded by the always-fenced shared backend. A retained motor/protocol lock is intentionally not cleared by controller-only recovery. First-per-epoch failure reports supplement the lifetime first fault; quarantined SDO traffic blocks requalification. The previous Qt widget method rename and GUI regression test are preserved.
