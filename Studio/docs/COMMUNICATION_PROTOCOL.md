# GP Robot Studio — Communication Protocol

**Version:** 3. **Scope:** Motor detection, explicit transport recovery and node configuration. **Status:** Physical node 1 detection succeeded with v1 and v2. Reconnection produced stale READY replies and binary overflow; the host connection refactor requires retesting.

## 1. PC ↔ MCU: serial communication

| Parameter | Setting |
| --- | --- |
| Interface | USB serial (current ESP32 UART0) |
| COM port | User-selected |
| Baud / format | 115200, 8N1 |
| Flow control | None; DTR and RTS requested inactive before open |
| Encoding / framing | ASCII commands, comma-separated fields, LF terminator; firmware also accepts CR |
| Read / write timeout | 50 ms per host read; 1 s write |
| Line limit | 63 command characters; 4096 received bytes before LF |

All numeric serial fields are decimal. Hexadecimal below is for CAN/register reference.

### Connection handshake

The PC sends an explicit, read-only handshake after opening the port:

```text
PC:  HELLO,42
MCU: STUDIO,3,42,READY
```

The nonzero request ID must match. Studio waits up to 5 seconds. During HELLO only, well-formed v3 READY responses with an older/different request ID are logged and ignored within the same deadline. Version mismatch, malformed response or timeout fails connection. Detection responses still require an exact request ID. No periodic READY messages. MCU emits STUDIO_BOOT,3 once at startup; a boot/reset/fault marker seen during detection fails the operation. HELLO does not access CAN or clear a motor-service lock. No automatic retry or reset. USB drivers may toggle modem-control lines.

At port open, old receive bytes are cleared once. During operations the host reads bounded 256-byte chunks, accumulates complete lines and rejects lines over 4096 bytes with a diagnostic prefix and buffer size. No runtime flush or silent overflow recovery. The original overflow cause has not been established. While connected and idle, the worker checks port presence and reads available input every 500 ms; removal, observed reset/fault or unsolicited protocol response closes the session and clears displayed results. A fresh HELLO is required to reconnect. No active polling of MCU health or automatic reconnect.

### Detect Motor

Request (PC → MCU):

```text
DETECT,<request_id>
```

Success (MCU → PC):

```text
STUDIO,3,<request_id>,OK,<node>,<nmt>,<configured_node>,<cw>,<sw>,<mode>,<save_flag>,<phase>
```

Error (MCU → PC):

```text
STUDIO,3,<request_id>,ERR,<reason>
```

Illustrative exchange:

```text
PC:  HELLO,41
MCU: STUDIO,3,41,READY
PC:  DETECT,42
MCU: STUDIO,3,42,OK,3,5,3,2,1044,1,2,0
```

| Field | Meaning |
| --- | --- |
| 3 | Protocol version |
| request_id | Nonzero unsigned 32-bit identifier, echoed by MCU |
| node | Observed CAN node, 1–126 |
| nmt | Observed state: 4 stopped, 5 operational, 127 pre-operational |
| configured_node | Value read from 0x2615:00; can differ during commissioning |
| cw | Raw unsigned 16-bit controlword |
| sw | Raw unsigned 16-bit statusword |
| mode | Raw 8-bit requested operating mode; GUI interprets as signed |
| save_flag | 0 unsaved, 1 save requested/in progress, 2 storage complete |
| phase | 0 ordinary detection, 1 applied, 2 saved/repower pending, 3 verified event |

Example values: node 3, operational, controlword 0x0002, statusword 0x0414 and mode 1. These are illustrative, not a new bench measurement.

Host validates the response version, request ID, field count, ranges and node match. Detection response deadline is 8 seconds. Malformed or unsupported commands are ignored. One operation at a time; failed results clear the GUI values.

### Explicit CAN recovery

After wiring is restored and independent torque isolation is maintained, the operator may press Recover CAN.

```text
PC:  CAN_RECOVER,43
MCU: CAN_STATUS,state=BUS_OFF,tec=...,rec=...,...
MCU: CAN_STATUS,state=ERROR_ACTIVE,tec=0,rec=0,...
MCU: STUDIO,3,43,RECOVERED
```

The status lines are illustrative diagnostic output, not measured values. Firmware reports current state, TEC/REC, cumulative bus errors, RX drops and TX history before/after recovery; failed DETECT also reports status. The ESP32 backend invokes [twai_node_recover()](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/twai.html#error-handling) only for BUS_OFF. For warning/passive states it waits for natural improvement. The controller must qualify within 2 seconds; the host waits up to 5 seconds. Recovery is refused if SDO lock, RX loss, uncertain TX, failed ownership fence or pending TX is present. No counters are cleared, no driver disable/enable, no CAN command frames or automatic retries. RECOVERED means transport qualified, not motor detected or safe to move. Run DETECT separately. Protocol v3 adds node commissioning and extends detection results; update both desktop and firmware.

### Error codes

| Reason | Meaning |
| --- | --- |
| HEARTBEAT_MISSING / HEARTBEAT_STALE | Insufficient or stale heartbeat |
| HEARTBEAT_STATE / HEARTBEAT_CHANGED | Invalid or changing NMT state |
| MULTIPLE_NODES / NODE_MISMATCH | Conflicting node identities |
| SDO_TIMEOUT / SDO_ABORT | Register read failed |
| SDO_CORRELATION / SDO_WIDTH_OR_TYPE | Response does not match requested object or format |
| SDO_BUILD / SDO_TX / SDO_RX | Request construction or transport failed |
| TRANSPORT / RX_BACKEND / RX_BACKLOG / UNEXPECTED_FRAME | CAN transport or receive-policy failure |
| CAN_INFO / CAN_STATE / CAN_ERROR_COUNTERS | Controller status unavailable or not error-active with zero TEC/REC |
| CAN_TX_UNCERTAIN / CAN_TX_FENCE / CAN_RX_DROPS | Unsafe transport history; no new SDO request |
| CAN_ERRORS_DURING_QUALIFICATION | Bus errors changed during qualification |
| UNSOLICITED_SDO / LOCKED_<reason> | Unsolicited SDO or prior latched failure; original reason retained |
| CAN_RECOVERY_REJECTED / CAN_RECOVERY_TIMEOUT | Driver refused recovery or bus-off persisted |
| CAN_TX_FENCE_REQUIRED | Recovery requires the TX ownership fence |
| NOT_INITIALIZED | Motor service unavailable |
| INTERNAL | Invalid internal result destination |

No automatic SDO retry or motor recovery. Each explicit DETECT starts a new passive discovery after checking transport health. Idle historical bus-error counters are baselined only when the controller is error-active with zero TEC/REC, no RX loss, no uncertain TX and no pending TX; new errors during discovery reject the attempt. Passive observation failures are retryable; unsolicited SDO, RX loss and failures during an SDO exchange retain a lock and original reason. Reconnecting the desktop does not clear those faults.

## 2. MCU ↔ motor: CANopen

### Reference manual

AVATAR M series Robot Joint Module CANOPEN Manual v1.6, supplied file `AVATAR M series Robot Joint Module_CANOPEN Mannual_v1_6(20261211-191643).pdf`. Page numbers below are the printed PDF page numbers (32-page edition). The PDF is not copied into this repository by this update.

### Node detection and readback

| Transaction | CAN identifier | Manual reference |
| --- | --- | --- |
| Motor heartbeat | 0x700 + node | VIII §8.1, pp. 19–20; §11.1, p. 29 |
| SDO upload request | 0x600 + node | VIII §5, p. 16; §8.1, p. 20 |
| SDO upload response | 0x580 + node | VIII §8.1, p. 20; §7, p. 18 |
| Unsolicited TPDO observation | 0x180 / 0x280 / 0x380 / 0x480 + node | VIII §8.1, pp. 19–20; §8.3, pp. 22–24 |

After manual motor replacement with independent torque isolation and a safely disconnected bus, the next DETECT can qualify a different node without an MCU restart, if transport checks pass. The current firmware observes CAN traffic for 3.5 seconds and requires at least three consistent heartbeats from one node. It checks a maximum observed heartbeat age of 1.5 seconds. It then sends five sequential SDO uploads (no retries), validates replies and requires the read-back node ID to match the observed address.

The manual describes a default heartbeat period of 1000 ms (0x1017:00, §11.1, p. 29). The 3.5 s observation window, 1.5 s freshness limit and restriction to nodes 1–126 are Studio implementation choices, not vendor specifications. CANopen permits node IDs 1–127 (§8.1, p. 19); Studio reserves 127 for the controller convention used in regression.

### Objects read by DETECT

| Order | Object | Subindex | Width | Meaning | Manual reference |
| --- | --- | --- | --- | --- | --- |
| 1 | 0x2615 | 00 | 2 bytes | AVATAR device address | VIII §4, control-class parameter list, p. 14 |
| 2 | 0x6040 | 00 | 2 bytes | Controlword | VIII §4, p. 15 |
| 3 | 0x6041 | 00 | 2 bytes | Statusword | VIII §4, p. 15 |
| 4 | 0x6060 | 00 | 1 byte | Requested work mode | VIII §4, p. 15 |
| 5 | 0x2614 | 00 | 2 bytes | Data save flag | VIII §4, p. 14 |

The object-address notation and width suffixes are explained in VIII §4, pp. 11–12. Modes listed on p. 15: 1 position, 3 velocity, 6 homing, 7 interpolation. Studio reads the mode request, not independent confirmation of actual operating mode.

### SDO frame format

Classical CAN, standard identifier, DLC 8. An upload request uses command byte 0x40; response command byte is 0x4B for two bytes or 0x4F for one byte. Index and data use little-endian order; subindex is byte 3 (zero-based). Reference: VIII §5, p. 16.

Illustrative read-only node 3 transaction (hexadecimal):

| Direction | CAN ID | Data bytes |
| --- | --- | --- |
| MCU → motor | 603 | 40 15 26 00 00 00 00 00 |
| Motor → MCU | 583 | 4B 15 26 00 03 00 00 00 |

Interpretation: read 0x2615:00, receive two-byte value 3. Reply must match the request's node, index, subindex, response type and expected data width. SDO response wait is 250 ms after successful backend send. Only full successful detection returns OK.

### Manual discrepancies and implementation limits

- Page 16 (§5) prints 0x600 + node for slave replies. Page 20 (§8.1) and page 18 (§7) instead show the server reply range 0x581–0x5FF and example 0x581. Studio follows 0x580 + node, consistent with the shared CANopen codec and regression evidence.
- Page 14 (§4) lists the vendor address parameter range as 0–255, but page 19 (§8.1) gives CANopen node IDs 1–127. The current Studio subset is 1–126.
- Page 31 (§12) says SDO is unavailable in the stopped state; p. 29 (§11.1) associates heartbeat 04 with an alarm. Studio can observe state 04 but returns an error if its SDO requests fail. It does not recover automatically.
- TPDO3 permits 6 or 8 bytes in current receive policy; this is an implementation compatibility choice based on regression, not a claim that both are specified by the manual.

### Node configuration

AVATAR manual v1.6 page 14 specifies 0x2615:00 u16 device address, 0x2614:00 u16 save flag (write 1, read 2 for storage complete), and motor repowering after saving. Page 9 corroborates the storage-complete value. The address range used by Studio remains 1–126.

- APPLY_NODE,<request_id>,<expected_active_node>,<target>: fresh single-node discovery and readback, one address download, bounded old/new identifier transition observation and correlated readback. No save. The existing DADDR regression code allows live heartbeat/PDO changes and legacy SDO routing; Studio learns the route with read-only probes (distinct indexes on fallback) and never retries a download.
- SAVE_NODE,<request_id>,<target>: requires the same pending applied configuration and continuous observed heartbeat, fresh readback, explicit operator confirmation of all parameters, one save download and polling for flag 2 (5 s deadline).
- DETECT: after the save-success repower prompt, use the existing Detect Motor button. Require observed heartbeat interruption or boot-up and fresh standard-route detection of the target with matching configured address. This verifies the observed address, not the physical power history.

Apply/Save require NMT 05, controlword 0 or 2, no reported servo alarm, save flag 0 or 2, independently maintained physical torque isolation, a single secured unloaded motor, a rated supply and sole controller. These checks do not prove safe torque state or unique physical motor identity. Do not swap motors between Apply and Save. A heartbeat gap, observed boot or unexpected node invalidates pending Save. On uncertain exchange do not retry a write; inspect the actual motor state. Pending commissioning state is MCU RAM, not motor persistence. A lost serial result requires inspection, not an assumption of failure.

No NMT, SYNC, RPDO, controlword writes, enable, automatic repower or motor reset. A live address observed before repower is not a verified persistent address. Only after storage-complete, observed interruption and fresh matching detection does the GUI report new-address verification. The operator must repower the same motor. See DADDR regression source for the transition rationale. Hardware validation of this generalized Studio commissioning path is pending.

### Display interpretation

The [AVATAR object dictionary](../src/robot_studio/modules/motor_testing/avatar_object_dictionary.json) contains only the currently read objects and the manual's node/heartbeat definitions, with page and section citations. The [decoder](../src/robot_studio/modules/motor_testing/decoder.py) converts these raw definitions into GUI text. Page 15 defines the controlword and statusword bits and work-mode values; page 14 defines device address. Undefined set bits are reported instead of assigned invented meanings. Bit 10 is interpreted in the context of the requested mode; no actual drive-state confirmation is implied. Page 29 calls heartbeat 04 an alarm and 05 normal operation; the GUI distinguishes these vendor descriptions from NMT state labels.

## 3. Source references

| Source | Responsibility |
| --- | --- |
| [serial_transport.py](../src/robot_studio/communication/serial_transport.py) | Serial settings and framing |
| [protocol.py](../src/robot_studio/communication/protocol.py) | Command encoding and response validation |
| [connection.py](../src/robot_studio/communication/connection.py) | Shared handshake, serial session and request lifecycle |
| [service.py](../src/robot_studio/modules/motor_testing/service.py) | Motor detection workflow |
| [main.c](../firmware/main/main.c) | Firmware readiness and serial reception |
| [studio_protocol.c](../firmware/components/studio_protocol/studio_protocol.c) | Command dispatcher and response formatting |
| [motor_service.c](../firmware/components/motor_service/motor_service.c) | CAN detection and SDO uploads |

Update this document when the implemented protocol changes. See [Architecture](ARCHITECTURE.md) for backend settings and portability.


### Mode Testing: isolated initialization (phase 1)

`MOTOR_INIT,<request_id>,<expected_node>,<producer_ms>,<consumer_timeout_ms>,<current_limit>,<profile_velocity>,<profile_acceleration>` is an additive protocol v3 command. Both updated desktop and firmware are required. Existing HELLO, DETECT, CAN_RECOVER, APPLY_NODE and SAVE_NODE wire formats are unchanged.

`STUDIO,3,<request_id>,INITIALIZED,<node>,<nmt>,<mode>,<cw>,<sw>,<pwm>,<alarm>,<sync>,<cache>,<velocity_target>,<position>,<velocity>,<current>,<producer>,<consumer>,<current_limit>,<voltage>,<profile_velocity>,<profile_acceleration>,<disable_writes>`

All values are decimal raw register values. The 16-object boot audit from regression drive_init is extended with 0x6081 and 0x6083 for display. 0x1016:01 is a four-byte consumer configuration. Three complete observations qualify a stable cold or disabled signature; only the cold signature admits one 0x6040:00 u16 zero download, followed by three disabled readbacks. All SDO exchanges use the existing correlated single-owner transport. Entry bounds follow drive_init.h at regression commit 8839bff; no new physical qualification is implied. Independent physical torque isolation, known clean entry and pending-demand clearance are required. After verified disable, changed common values are downloaded once and read back: 0x261D u16 current limit, 0x6081/0x6083 u32 profile velocity/acceleration, 0x1016:01 u32 consumer (node 127), 0x1017 u16 producer. Candidate choices: producer 100/1000 ms, timeout 1000/2000 ms, current 3503/7003 (increase refused), velocity 0/100, acceleration 100/1000. Producer changes require PRE-OP; a targeted PRE-OP transition is allowed only after verified disable; no NMT Start. No parameter save. Three final snapshots verify the selected values and disabled state. Voltage is read-only. No mode selection, target download, enable, heartbeat restoration or reset. Controller heartbeat ownership/lifetime must be implemented before persistent readiness or mode execution can be claimed. GUI timeout 85 s; no automatic retry. A failed configuration can leave partial temporary writes; any failure after a configuration/disable/PRE-OP attempt latches the first fault reason. Inspect actual motor state before any further attempt. No motion execution is implemented.


### Serial concurrency

Existing protocol v3 command and response formats, request correlation and operation deadlines are unchanged. The desktop starts a request and polls for its response on the single serial worker's event loop. No response is retried. Firmware UART reception now runs in a separate task and copies complete commands to a bounded queue. The CAN owner still executes the existing commands sequentially. A queue overrun emits `STUDIO_LINK_FAULT,COMMAND_QUEUE_OVERFLOW`, stops dispatch and discards queued commands; Studio closes the serial session. This is not a motion stop mechanism. No asynchronous motion, heartbeat session or new motion command is admitted in this revision.

### Mode execution (v3 additive)

MOTOR_INIT success establishes a live disabled session. MODE_PREPARE,id,mode selects 1 or 3, verifies common parameters, stages neutral demands and selects the mode. MODE_START,id starts the cooperative executor. MODE_STOP,id requests stop, MODE_STATUS,id refreshes the lease and reports status, MODE_END,id ends a disabled session or requests stop if running. Response: STUDIO,3,id,MODE_STATE,state,mode,step,total,position,velocity,statusword,reason. State 0 off, 1 initialized, 2 prepared, 3 running, 4 stopping, 5 complete, 6 fault, 7 stopped. Raw position and velocity are unsigned wire encodings. Start/Stop acknowledgments report requested state, not verified movement or stopping. State 5/7 indicates verified disable. No extra common configuration downloads on mode change. Mode 7 unavailable. Existing mode regression SDO method retained for first executable modes rather than assuming PDO mapping. Requires independent physical cutoff and secured unloaded motor with qualified travel. Integrated motion and stop latency not yet verified on hardware.

UART ingress also signals Stop through a single atomic flag; an in-flight SDO is completed, but further motion downloads are suppressed. The CAN owner carries out the actual stop and reports status. No guaranteed stop latency is claimed. Leaving the mode session for legacy commands/disconnect stops the controller heartbeat; the vendor watchdog can then report a communication alarm. No automatic restart is attempted.

### Mode 3 final settling parameters

Mode 3 preparation now uses `MODE_PREPARE,id,3,timeout_ms,samples,interval_ms`. The GUI defaults are 1200 ms, 3 samples, 20 ms. Accepted ranges are 1200–2400 ms, 3–8 samples and 20–100 ms minimum sample spacing. These are application-selected candidate bounds, not manufacturer specifications or a guarantee of settling. Settings are captured at Prepare, not downloaded to motor registers; changing them requires Prepare again, not common initialization. The stationary velocity predicate (±1 raw), disabled-register verification, travel bounds, motion profile, and all other mode stages are unchanged. Mode 1 retains its existing request format. Update desktop and firmware together. Hardware validation pending.

### Explicit initialization after heartbeat loss

AVATAR manual v1.6 section VIII.11.2 (p.30) describes recovery when heartbeat reception resumes. Initialize Motor may restore heartbeat after a verified clean SDO-only shutdown and watchdog expiry, under the existing operator confirmation. The stopped signature uses NMT 04, alarm 0020, CW0/PWM0, disabled statusword, stationary velocity, zero velocity demand, mode 1/3, SYNC off, 1000 ms producer, current limit 3503 and node 127 consumer timeout 1000 or 2000 ms. Three stable entry snapshots precede restoration. Heartbeat alone is sent until a healthy 05/7F transition; three disabled readbacks then precede normal common configuration. No NMT reset, automatic restart of motion, alarm clearing write or target replay. Other signatures remain rejected, and failed initialization reports the entry register snapshot. This extends the original regression signature to Studio's 2000 ms setting; physical validation is pending. Register evidence is not proof of hidden demand clearance or prior command history. Existing fault locks are not cleared.

### Mode 7 timing foundation

`MODE_PREPARE,id,7` invokes the internal timing preflight with the drive verified disabled, via the same Prepare command as Modes 1 and 3. There is no separate timing-test command. No target, RPDO, SYNC or enable is sent. Heartbeat continues. The timing result appears in the internal diagnostic; the enclosing Prepare now continues with PDO configuration and only reports Prepared after the remaining checks pass. Timing details appear in MOTION_PREFLIGHT diagnostics. The fixed firmware regression profile is one 9-second round (4500 cycles); the desktop allows 35 seconds for the full preparation. No host trajectory parameters are accepted. The test validates release/phase timing only, not CAN transfer timing or motion. A timing pass is not a full preparation result. See the live execution candidate below. Update firmware and desktop together.

### Mode 7 execution candidate

`MODE_PREPARE,id,7` runs the internal timing preflight and disabled PDO preparation, then returns Prepared (state 2, mode 7, total 4500) on success. Existing START/STOP/STATUS commands are used. Status step is completed interpolation cycles; velocity during stream is the latest accepted TPDO3 sample. The GUI allows 35 seconds for preparation. A complete result requires 4500 correlated RPDO4/SYNC cycles, trajectory evidence, verified disable and temporary configuration restoration. Fault diagnostics retain staged-demand uncertainty. Stop during an incomplete pair results in fault lockout, not automatic rearm. Firmware and desktop must be updated together. Hardware validation pending.

### Mode 7 timing diagnostics

Boot prints STUDIO_RT_CORES. Prepare prints MOTION_PREFLIGHT_RELEASE; live terminal output includes MODE7_RELEASE_DETAIL. lead_us is the 350 us early wake window; entry_late_max_us measures arrival at the release helper after the absolute release; wake_late_max_us measures timer-wait return after the early-wake timestamp only when a timer wait was requested; missed_lead counts entries at or after the early-wake timestamp; cycle_max_us is maximum completed-cycle time from scheduled release; dispatch_max_us is maximum command dispatch wall time while streaming. These values are measured in RAM and printed outside the live loop. No serial protocol fields or acceptance limits change.

### Lifecycle recovery extension

MOTOR_INIT accepts an optional trailing 1 only for an explicit operator attestation of independently qualified pending-demand clearance. The existing initialization dialog supplies it; older commands without the field retain Mode 1/3 behavior. A retained Mode 7 entry without it returns INIT_PENDING_CLEARANCE_REQUIRED before any state change. A qualified Mode 7 watchdog recovery restores heartbeat and, if sync=1, verifies disabled PRE-OP and writes only 261C=0 with three readbacks before common configuration. INITIALIZED must report sync=0. Retained PDO configuration is not assumed to be factory default. Local timing misses may report MODE_STATE fault 6, reason RECOVERABLE_TIMING_FAULT, when verified same-session quiescence succeeds; host polling maintains heartbeat until explicit Initialize or disconnect/lease expiry. RECOVERABLE_TIMING_OFFLINE indicates the heartbeat is no longer active. The failed regression is not marked Complete. MODE_PREPARE is rejected in a fault state. Transport errors and pending-target uncertainty remain locked. No automatic resume. Firmware/desktop update together; hardware validation pending.

### Node-independent initialization qualification

MOTOR_INIT wire format and requested settings remain unchanged. The existing producer, consumer and current-limit values need not match the requested values. The entry classifier checks observed register ranges separately from supported configuration writes. INIT_ENTRY now reports node, complete observed motion state, producer/consumer, current limit, current, voltage, cache and profile settings. Specific errors include INIT_NODE_MISMATCH, INIT_ENTRY_MOVING, INIT_NONZERO_VELOCITY_DEMAND, INIT_ELECTRICAL_GUARD, INIT_OBSERVED_CONFIG_RANGE, INIT_UNSUPPORTED_MODE, INIT_SYNC_STATE, INIT_MOTOR_ALARM, INIT_WATCHDOG_STATE and INIT_CURRENT_DURATION_INCREASE. A heartbeat-disabled producer is still outside the passive discovery contract. No automatic motion or arbitrary register writes.

### Shared Mode 1/3 settling settings

MODE_PREPARE,id,1,timeout_ms,samples,interval_ms now requires the same fields as Mode 3. Timeout 1200–2400 ms, samples 3–8, interval 20–100 ms; settings are captured per Prepare. Mode 1 uses these settings for position target settling, fresh inter-move qualification and final disabled-state settling; Mode 3 keeps its existing final-settling semantics. Stationary velocity remains ±1 raw; position, statusword and travel criteria unchanged. A legacy Mode 1 Prepare without fields returns SETTLING_SETTINGS_REQUIRED. Mode 7 request unchanged.
