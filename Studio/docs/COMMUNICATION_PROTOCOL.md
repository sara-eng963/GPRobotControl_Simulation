# GP Robot Studio — Communication protocol

**Version 3 (current additive contract).** Update firmware and desktop together for command changes. Source of truth: [desktop codec](../src/robot_studio/communication/protocol.py), [firmware dispatcher](../firmware/components/studio_protocol/studio_protocol.c), [motor service](../firmware/components/motor_service/motor_service.c).

## 1. PC ↔ ESP32: USB serial

115200 baud, 8N1, no hardware flow control. ASCII commands, comma-separated fields, LF terminator (firmware also accepts CR). Max 63 command characters; received lines bounded to 4096 bytes. All numeric fields on the wire are decimal, including raw registers.

Every ordinary command includes a nonzero u32 request ID. A response echoes it. One request outstanding; no automatic retries. Unsolicited non-STUDIO diagnostics are logged, not command replies. A malformed, mismatched or timed-out response fails the session; a valid ERR is a device rejection. The handshake tolerates stale READY IDs only while connecting. MCU reset or link-fault markers close the serial session.

### Commands and replies

| Request | Successful reply payload | Host timeout |
| --- | --- | --- |
| HELLO,id | READY | 5 s |
| DETECT,id | OK,... | 8 s |
| CAN_RECOVER,id | RECOVERED | 10 s |
| APPLY_NODE,id,expected,target | OK,... | 15 s |
| SAVE_NODE,id,target | OK,... | 15 s |
| MOTOR_INIT,id,node,producer,consumer_timeout,current_limit,profile_velocity,profile_acceleration[,clearance] | INITIALIZED,... | 85 s |
| MODE_PREPARE,id,1,timeout_ms,samples,interval_ms | MODE_STATE,... | 15 s |
| MODE_PREPARE,id,3,timeout_ms,samples,interval_ms | MODE_STATE,... | 15 s |
| MODE_PREPARE,id,7 | MODE_STATE,... | 35 s |
| MODE_START,id | MODE_STATE,... | 5 s |
| MODE_STOP,id | MODE_STATE,... | 5 s |
| MODE_STATUS,id | MODE_STATE,... | 5 s |
| MODE_END,id | MODE_STATE,... | 5 s |

Success prefix: `STUDIO,3,id,`. Failure: `STUDIO,3,id,ERR,reason`. Optional clearance is 0/1, with 1 indicating explicit operator attestation of independently established pending-demand clearance. It is not firmware proof. Older Mode 1 Prepare without settling fields is rejected. Mode 7 has no trajectory arguments.

### Exact response fields

```text
STUDIO,3,id,READY
STUDIO,3,id,RECOVERED
STUDIO,3,id,OK,node,nmt,configured_node,cw,sw,mode,save_flag,phase
STUDIO,3,id,INITIALIZED,node,nmt,mode,cw,sw,pwm,alarm,sync,cache,velocity_target,position,velocity,current,producer,consumer,current_limit,voltage,profile_velocity,profile_acceleration,disable_writes
STUDIO,3,id,MODE_STATE,state,mode,step,total,position,velocity,statusword,reason
STUDIO,3,id,ERR,reason
```

| Field | Meaning |
| --- | --- |
| node / configured_node | Observed CAN node / address register (1–126) |
| nmt | 4 stopped, 5 operational, 127 pre-operational |
| cw / sw / statusword | Raw u16 controlword/statusword |
| mode | Requested operating mode; 1 position, 3 velocity, 7 interpolation; 0 for no prepared mode in MODE_STATE |
| save_flag | 0 not saved, 1 request/in progress, 2 storage complete |
| phase | 0 ordinary, 1 applied, 2 saved/repower pending, 3 address verified |
| pwm / alarm / sync | AVATAR PWM, alarm, synchronization registers |
| cache / velocity_target / position | Raw u32 position demand, velocity demand, feedback; signed interpretation where appropriate |
| velocity / current / voltage | Raw feedback; velocity is signed 16-bit represented as unsigned; voltage display divides raw by 327 |
| producer / consumer | Motor heartbeat ms; packed consumer node in bits 16–23, timeout ms in bits 0–15 |
| current_limit / profile_velocity / profile_acceleration | Verified raw common settings |
| disable_writes | 0 or 1 explicit initial disable download |
| step / total | Completed moves/steps or interpolation cycles; totals 10, 16, 4500 |
| reason | NONE or uppercase fault token |

MODE_STATE state codes: 0 Off, 1 Initialized, 2 Prepared, 3 Running, 4 Stopping, 5 Complete, 6 Fault, 7 Stopped. Start/Stop acknowledgements are requests, not physical completion. Complete/Stopped are terminal verified-disable results. STATUS refreshes the 3 s lease when eligible. END ends a disabled session or requests stopping if active.

### Example exchange (illustrative)

```text
> HELLO,42
STUDIO,3,42,READY
> DETECT,43
STUDIO,3,43,OK,2,5,2,2,1044,1,0,0
> MOTOR_INIT,44,2,1000,2000,3503,100,1000,1
> MODE_PREPARE,45,1,2400,7,20
> MODE_START,46
> MODE_STATUS,47
STUDIO,3,47,MODE_STATE,5,1,10,10,183630150,0,1076,NONE
```

Intermediate replies omitted for readability; the host waits for each matching reply before sending the next command. The final sample is illustrative, not a measured J2 result.

### Diagnostics and fault handling

| Diagnostic prefix | Meaning |
| --- | --- |
| STUDIO_BOOT / STUDIO_RT_CORES | Boot and task placement |
| INIT_ENTRY | Rejected entry snapshot and reason |
| INIT_WATCHDOG_HEARTBEAT | Heartbeat restored; no enable |
| CAN_STATUS | State, TEC/REC, cumulative bus errors, RX drops, TX counters/failure and trace drops |
| MOTION_PREFLIGHT / MOTION_PREFLIGHT_RELEASE | Disabled timing check and early-wake metrics |
| MODE7_STREAM / MODE7_RELEASE_DETAIL | Completed cycles, RPDO/SYNC counts, pending flag, tracking and timing maxima |
| MODE_FAULT_DISABLE / MOTOR_LIFECYCLE | Fault disable readback and cleanup disposition |
| STUDIO_LINK_FAULT / STUDIO_INIT_ERROR | Link or MCU initialization failure |

Common reasons: HEARTBEAT_MISSING/STALE, MULTIPLE_NODES, NODE_MISMATCH, SDO_TIMEOUT/ABORT/CORRELATION, RX_BACKEND, CONTROLLER_HEARTBEAT_TX, INIT_UNQUALIFIED_ENTRY, INIT_ENTRY_MOVING, INIT_ELECTRICAL_GUARD, INIT_PENDING_CLEARANCE_REQUIRED, INIT_CURRENT_INCREASE, INIT_CURRENT_DURATION_INCREASE, POSITION_SETTLE_TIMEOUT, FINAL_SETTLE_TIMEOUT, MOTION_RELEASE_DEADLINE, MOTION_TRACKING_LIMIT and MODE7_PENDING_STOP. Exact tokens are retained in raw capture. LOCKED_ prefixes a latched failure; CAN_RECOVER cannot clear uncertain SDO/TX/RX or motor-state locks. RECOVERABLE_TIMING_FAULT / RECOVERABLE_TIMING_OFFLINE mean verified clean timing-fault cleanup succeeded, not a passing test.

## 2. ESP32 ↔ AVATAR: CANopen

Classical CAN, 11-bit identifiers, 1 Mbit/s. Node 127 reserved for Studio controller heartbeat; motor nodes 1–126. One actuator and controller on the bench.

| Frame | COB-ID | Payload |
| --- | --- | --- |
| NMT | 0x000 | command + target node |
| SYNC | 0x080 | DLC 0 |
| Heartbeat | 0x700 + node | NMT byte |
| SDO request | 0x600 + node | DLC 8 |
| SDO response | 0x580 + node | DLC 8 |
| TPDO1/2/3/4 | 0x180/280/380/480 + node | Observed feedback |
| RPDO4 | 0x500 + node | 4-byte little-endian position target |
| Controller heartbeat | 0x77F | 0x05, nominal 100 ms |

SDO upload: byte 0 = 0x40, index little-endian at bytes 1–2, subindex byte 3. Expedited responses 0x4F/4B/43 for 1/2/4 bytes; download commands 0x2F/2B/23, confirmation 0x60, abort 0x80. Example read 0x2615:00 on node 3: request ID 0x603, data `40 15 26 00 00 00 00 00`; reply ID 0x583, data `4B 15 26 00 03 00 00 00`. Response must match node, object, type and width; 250 ms reply window, no blind retry.

Detection observes 3.5 s and requires at least three consistent heartbeats, age ≤1.5 s, then reads the five detection objects. A disabled or very slow producer is outside the current discovery contract.

### Object dictionary (used by Studio)

| Object | Width | Purpose |
| --- | --- | --- |
| 0x2615:00 | u16 | Device address |
| 0x2614:00 | u16 | Save flag |
| 0x6040 / 0x6041:00 | u16 | Controlword / statusword |
| 0x6060:00 | u8 | Requested mode |
| 0x2613 / 0x260E / 0x261C:00 | u16 | PWM / alarm / SYNC control |
| 0x607A / 0x60FF / 0x6064:00 | u32 | Position demand / velocity demand / position feedback |
| 0x606C / 0x6078 / 0x6079:00 | u16 | Velocity / current / voltage feedback |
| 0x1017:00 | u16 | Heartbeat producer interval |
| 0x1016:01 | u32 | Heartbeat consumer configuration |
| 0x261D:00 | u16 | Current limit including duration encoding |
| 0x6081 / 0x6083:00 | u32 | Profile velocity / acceleration |

Detect reads address, CW, SW, mode, save flag. Apply writes address only, verifies observed old/new routing; Save writes flag 1 then polls for 2 (5 s deadline). Save may persist all parameters. Repower same motor then Detect verifies new address; pending commissioning state is MCU RAM. No motion or reset for commissioning.

Initialize reads 18-object snapshots, qualifies cold/disabled/watchdog state, verifies disable, writes changed common settings and checks three final snapshots. Producer changes use PRE-OP; retained Mode 7 SYNC-off normalization requires qualified clearance. No automatic enable, parameter save or target replay. Common settings and settling ranges: [Product specification](PRODUCT_SPEC.md).

### Mode 7 PDO contract

Prepare verifies the existing mapping; it temporarily selects synchronous RPDO4 type 1 in PRE-OP (original type 1 or 255). Checks include SYNC COB-ID 0x1005:00 = 0x80, RPDO4 0x1403 / 0x1603, TPDO4 0x1803 / 0x1A03 and TPDO1/3 mappings.

| PDO | Mapping |
| --- | --- |
| RPDO4 | 0x607A:00 32-bit position target |
| TPDO4 | 0x6064:00 32-bit position + 0x6041:00 16-bit statusword; DLC 6, type 255 |
| TPDO1 | 0x6064:00 position + 0x6041:00 statusword |
| TPDO3 | 0x6064:00 position + 0x606C:00 32-bit mapped velocity; live stream requires DLC 8 |

Each absolute 2 ms cycle: stage RPDO4 → verify confirmed TX and one subsequent TPDO4 → check status/tracking → SYNC at 1400 µs phase → confirm before cycle end. Mode 7 reports software timestamps. Normal completion restores temporary SYNC and previous PDO type while disabled. Uncertain staged demand is not flushed by sending SYNC.

### Vendor reference and limitations

AVATAR M series Robot Joint Module CANOPEN Manual v1.6 (supplied PDF, 32-page edition): register dictionary pp. 11–15, SDO pp. 16–20, PDO pp. 19–24, heartbeat pp. 29–30, NMT p. 31. Manual p. 16 lists an inconsistent SDO reply ID; Studio uses 0x580 + node, consistent with pp. 18–20 and regression. The manual describes stopped-state SDO restrictions; Studio accepts only successfully correlated observed replies. The decoder dictionary retains register-level references. The PDF is not copied into the repository.

See [Architecture](ARCHITECTURE.md) for task timing and [Validation](VALIDATION.md) for evidence. This is a bench contract, not a universal CANopen or safety-rated implementation.

### TWAI backend diagnostics and recovery candidate

CAN_STATUS retains existing fields; error_trace_drops now counts evictions from bounded recent history. TWAI_RX_DETAIL distinguishes driver loss, queue overflow, rejected frame format, quarantine discard, stale SDO, high-water and first loss time. TWAI_ERROR_SUMMARY reports category counts, state transitions, callback loss, ownership and epoch. TWAI_LAST_TX and TWAI_FIRST_TX_FAULT record requested frame, submit/confirmed/owner-released flags, exact reason, callback/fence status and timestamps. TWAI_FIRST_BUS_ERROR and TWAI_BUS_ERROR preserve first and recent events. Callback error classification is conditional on unambiguous public error flags correlated to the active request, not raw ECC. CAN_RECOVER may requalify quiescent controller transport without clearing a motor/protocol lock. Uncertain ownership requires explicit controller reset; no old command is replayed by recovery policy. After successful idle-only recovery, Detect and Initialize are required again. No wire format changes.

TWAI_EPOCH_TX_FAULT preserves the first failed request in the current recovery epoch; TWAI_STATE_DETAIL reports the last observed error-state transition. Quarantined SDO traffic is a recovery blocker. Host recovery timeout increased to 10 s for controller qualification and diagnostic output.

### Explicit terminal motor fault disable

`FAULT_DISABLE,id,node` (45 s host timeout) returns `STUDIO,3,id,FAULT_DISABLED` only after correlated watchdog-state register verification. The shared lifecycle admits the observed absolute Mode 1 CW002F and Mode 7 CW000F/CW002F signatures, with NMT4/alarm0020 and stationary electrical/configuration observations, independent of node ID and selected initialization settings. Already-disabled watchdog entry is read-only/idempotent. The only permitted download is one CW0; no heartbeat restoration, NMT, target, SYNC or parameter changes. No retry of an ambiguous write. Continuous independent torque isolation is required. Mode 3 retained-enable entry is not yet qualified.

`MOTOR_LIFECYCLE,FAULT_DISABLED` reports verified registers and explicitly unverified pending-demand clearance. No mode is prepared or authorized. After a motion lock, CAN_RECOVER can report controller-only success and permit diagnostics on the same observed node when no SDO transaction is uncertain; the original motor/protocol lock is retained. Commissioning and normal initialization still reject that lock. This is not a hidden-target clearance or general automatic restart procedure.

### Rated supply profile extension

`MOTOR_INIT,id,node,producer,consumer_timeout,current_limit,profile_velocity,profile_acceleration[,clearance[,nominal_voltage]]` accepts 24 or 36 for the explicit nominal voltage, with omitted voltage retaining legacy 36 V behavior. The reply layout is unchanged; host and firmware verify measured voltage against the selected profile. `INIT_SUPPLY_PROFILE_MISMATCH` rejects an incorrect profile before a download. `MOTOR_PROFILE_MOTION_UNQUALIFIED` remains enforced by the shared service when a supply profile is not motion-qualified. On 18 December 2026 the 24 V profile was enabled for supervised J6 bench validation, matching the GUI supply profile; this is a bench admission, not a vendor electrical rating or universal 24 V motor envelope. No node-to-voltage mapping or automatic model identification.

### Tiva C CAN0 transport

The Tiva C Studio image (`Firmware/TivaC/studio_j6.bin`) uses the same serial framing, commands, replies and shared motor service as the ESP32 Studio image; on COM5 at 115200 it boots with `STUDIO_BOOT,3`. `TIVA_CAN_STATUS,...` reports CAN0 state, error counters, TX/RX counts and fault reason. `CAN_RECOVER` reconfigures CAN0 transport only and retains motor/protocol locks. Hardware auto-retransmission (`DAR=0`) handles transient ACK/BIT errors while healthy; optional isolated-SDO and idle-heartbeat recovery callbacks are not implemented on Tiva C. A command-queue overflow reports `STUDIO_LINK_FAULT,COMMAND_QUEUE_OVERFLOW`, stops/ends active work and discards queued commands; because the Tiva loop recovers its queue state, a fresh handshake can reconnect without an MCU reset. The V5 characterization image stays on a separate build/flash target and retains its `READY,V=5,CAN_DISABLED` interface.
