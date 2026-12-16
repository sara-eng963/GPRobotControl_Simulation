# Shared ESP32 TWAI backend: investigation and design
Date: 2026-12-16. Status: design/audit, not a production-qualified fix.
Studio baseline: 454c831040b8eded84dec6f63db138acc01aee8f. Teammate evidence: testing/j4 at 6a67759cdc757ce942845b0a4ef113c7a0d77ba4. No changes to that branch, motion firmware, installed SDK or drive settings.

## 1. Evidence and limits

| Observation | What it establishes |
| --- | --- |
| Studio J2 latest: Modes 1 and 3 complete in same session, Mode 7 fails after 1751/4500 confirmed RPDO/SYNC pairs, pending=1 | One timed send was not qualified; exact backend subreason absent. Does not establish ACK failure. |
| J2 live timing: release 1 us, slot 29 us, completed cycle 1641 us, peak error 389 | Recorded maxima within existing limits. Failed cycle may not be represented in completed-cycle maxima. Do not relax scheduler or tracking. |
| Earlier Studio heartbeat failure: TEC8, REC0, 141 cumulative bus errors, 109 error-trace drops, TX_CALLBACK_FAILED | A callback failure and poor trace retention; exact error class not established. |
| Earlier ESP32 RX loss then ever-growing drop count | Current backend refuses dequeue after first drop; later queue overflow is an effect as well as a possible cause. First loss not localized. |
| J4 D02 7/8 valid; replacement hardware D03 stopped on bit error | Read-only failures do not require Mode 7, high-rate streaming or a motion target. |
| J5 D03 7 valid then ACK on 1016:01; D02 later ACK, TEC8 REC0 | Confirmed TX callback failure; no software RX loss in these excerpts. |
| J6 TR00-RX 10 s clean; extended 120 s form error without application TX | Incoming traffic can expose errors independently of application transmit. |
| J6 TR02 descriptor fence: 19/20 reads, matched failed callback and ACK, fence fail 0 | Descriptor ownership guard alone did not fix ACK path. |
| J6 DECC-X no-peer negative control: ECC D9, TX/ACK_SLOT, TEC8 | Diagnostic classification validated in one known no-ACK scenario. |
| J6 DECC-R connected: 41/42 valid, same ECC D9, reset_requested=0, no matched response after failed TX | Sender missed dominant ACK; no evidence of peripheral reset for this event. Cannot distinguish no ACK at motor from return-path/sample fault. |
| J6 sample-point sweep default/750/800/875 failed; actual timing not all distinct | No validated new bit timing. No basis for more blind sweeps. |
| J6 v9 after reported wiring rebuild: 3 valid reads, fourth ACK error | Clean passive baseline is insufficient; root cause remains open. |

J2 and J3 previously passed complete Mode 7 runs; intermittent faults are not disproved by a clean run. Exact J4/J5/J6 firmware/binary provenance is incomplete for some historical trials. Roaa's branch includes an older copied backend, while some experiments used Sara's detached regression checkout; do not assume the copied backend was flashed for all trials.

Pinned project sources:
- [J4 audit](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/6a67759cdc757ce942845b0a4ef113c7a0d77ba4/Firmware/ESP32/Tests/ESP32_Motor_Testing/CAN_HARDWARE_AUDIT_J4.md)
- [J5 audit](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/6a67759cdc757ce942845b0a4ef113c7a0d77ba4/Firmware/ESP32/Tests/ESP32_Motor_Testing/CAN_HARDWARE_AUDIT_J5.md)
- [J6 transport experiments](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/6a67759cdc757ce942845b0a4ef113c7a0d77ba4/Firmware/ESP32/Tests/CAN_Characterization/J6_TRANSPORT_INVESTIGATION_2026-12-15.md)
- [J6 connected ECC evidence](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/6a67759cdc757ce942845b0a4ef113c7a0d77ba4/Firmware/ESP32/Tests/CAN_Characterization/J6_DECC_R_CONNECTED_RESULT_2026-12-15.md)
- [J6 v9 entry failure](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/6a67759cdc757ce942845b0a4ef113c7a0d77ba4/Firmware/ESP32/Tests/CAN_Characterization/J6_CLOSEOUT_V9_CONFIG_PREOP_ACK_STOP_2026-12-15.md)
- [Roaa's root-cause matrix](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/6a67759cdc757ce942845b0a4ef113c7a0d77ba4/Firmware/ESP32/Tests/CAN_Characterization/investigation_2026-12-15/hypotheses_and_next_steps.md)

## 2. ESP-IDF and silicon research

The on-chip API accepts pointers asynchronously; submission ESP_OK is not wire success. A frame and its payload must remain immutable until the driver has released them. Bus-off recovery and disable/enable can resume retained queue entries. Neither operation is a queue flush. See [ESP32 TWAI API](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/twai.html).

Reviewed [v6.1.1 driver](https://github.com/espressif/esp-idf/blob/v6.1.1/components/esp_driver_twai/esp_twai_onchip.c) and v6.1 tag:
- _node_queue_tx atomically claims hw_busy then assigns p_curr_tx and starts HAL transmission in distinct operations; the task/ISR handoff is not serialized as one transition.
- ISR processes errors/state and RX before TX done when events coalesce. Callback timestamps describe software observation, not strict wire order. A valid reply may be observed by RX before the TX callback. Do not weaken correlation until an isolated capture establishes a correct timestamp/order contract.
- TX done callback runs before current pointer clear and idle publication. On the current pinned same-core design the task resumes after ISR return, but callback receipt alone is not a general ownership fence; cross-core execution and deferred idle publication require care.
- _node_wait_tx_all_done reads hw_busy and queue count, and may wait on an event group whose ISR update is deferred to the timer task. A task-level mutex alone does not protect the SDK's task/ISR critical region.
- v6.1.1 includes _node_flush_pended_set_bits before freeing the event group; v6.1 tag inspected did not. Deletion still needs a bounded owner lifecycle and no stale callbacks. Do not call delete as a periodic workaround.
- Recovery ISR can restart pending transfers. Re-enable must never replay an old RPDO, SDO download or SYNC.

Upstream issue [#19068](https://github.com/espressif/esp-idf/issues/19068) (open when checked) describes a permanent TX stall on ESP32 rev3 with healthy error counters and concurrent incoming traffic. [PR #19375](https://github.com/espressif/esp-idf/pull/19375) (open, not merged) proposes a per-node spinlock for ISR/HAL/queue ownership transitions; its author had not completed hardware verification. This is a credible lead for timeout/stall, NOT an explanation proven for ECC D9 ACK failures. Compare exact installed SDK sources and binary hashes before selecting an SDK candidate. Related issues: [#18081](https://github.com/espressif/esp-idf/issues/18081) queue assertion (closed); [#18891](https://github.com/espressif/esp-idf/issues/18891) arbitration loss discard (closed); [#18892](https://github.com/espressif/esp-idf/issues/18892) missing arbitration flag (closed); [#18803](https://github.com/espressif/esp-idf/issues/18803) delete UAF (closed). Closed issue is not proof a particular installed binary includes the fix. Earlier project ISR assertion differs in location from #18081; compare actual backtrace and SDK lines, do not equate them.

[ESP32 errata](https://docs.espressif.com/projects/esp-chip-errata/en/latest/esp32/03-errata-description/index.html), including rev3.1:
- TWAI-3.13.4: TX interrupt may be lost during interrupt register read; driver/HAL workaround must remain.
- TWAI-3.13.5: RX bit/stuff error may corrupt following received frame. Driver resets peripheral under certain errata conditions, causing a receive gap.
- TWAI-3.13.10: sufficiently early edge beyond SJW may shift transmitted bits; Espressif lists no workaround.
- TWAI-3.13.11: RX FIFO overrun at 64 or more messages can make FIFO unrecoverable; SDK workaround resets controller. This hardware FIFO is not the 32-entry application queue.
- ECC is read-to-rearm/side-effecting; retain decoded direction and segment at the existing HAL read only if a separately versioned diagnostic overlay is required. No independent application register reads of interrupt or ECC registers.

## 3. Current repository audit

Studio compiles the backend from Firmware/ESP32/Tests/ESP32_Motor_Testing/components/can_protocol, with TWAI_DIAG_TX_FENCE and STUDIO_TIMED_TRANSPORT. Other test apps include copies; do not merge old branches over this code. The generic CANComm interface currently exposes only OK/WOULD_BLOCK/ERROR and optional confirmed-cycle contract. Studio has separate timed hooks; the generic confirmed-cycle pointer is NULL. Consolidate only after timestamp and cancellation semantics are met.

| Finding | Consequence | Design correction |
| --- | --- | --- |
| Ordinary and timed send duplicate descriptor preparation and completion logic | Divergent fault semantics | One shared single-in-flight TX engine; ordinary/timed differ only in deadline/wait policy |
| Same static TX pointer for all sends | Pointer equality alone cannot identify generations | Immutable owned descriptor, session generation, strict no reuse until ownership released; bounded completion accounting |
| Early timed rejection returns generic ERROR without setting fresh cause or frame metadata | Last TX details may belong to prior frame | Record each requested frame and exact reject stage before any submission; report submitted/confirmed separately |
| RT_TX_COMPLETION aggregates callback unsuccessful, mismatch, fence and deadline | Can't distinguish ACK from software timing | Separate result fields for each failure, retain ESP error and timestamps |
| RX callback increments same rx_drops for parser/driver failure and queue full | Cannot localize loss | Separate driver RX failure, app overflow, invalid-format rejection, hardware reset/loss where available |
| RX drop makes backend_receive stop draining forever | Queue fills; drop count grows and hides initiating event | Quarantine invalid epoch; continue draining to diagnostic sink, never deliver stale data as valid |
| Error queue has 32 entries, only drained by verbose diagnostics | Oldest events occupy all slots, latest failure lost; trace drop itself gates health | Sticky first fault + bounded latest-event ring + monotonic per-category counters; snapshot under proper synchronization |
| volatile counters shared ISR/task | Not a coherent snapshot | ISR-safe atomics/critical section or single-writer records; verify IRAM safety |
| Health requires no error events since epoch including arbitration | Conflates protocol error and ordinary arbitration | Separate event telemetry from policy; do not silently permit ambiguous arbitration outcome |
| CAN_RECOVER blocked by any motor-service lock | Cannot requalify transport after benign loss | Separate transport generation, protocol uncertainty, and motion authorization |
| Mode 7 abort does not report full backend details | MOTION_RPDO_TX remains unlocalized | Capture fault before cleanup, dump detailed diagnostic after real-time loop |
| Pending set before send | Conservative but conflates never-submitted and potentially delivered | Structured TX outcome: rejected-before-submit, confirmed completion, uncertain; do not clear pending from unsupported inference |

## 4. Target design (no motion-policy change)

One ESP32-specific shared component, used by Studio and regression applications after qualification. Keep portable CANopen and AVATAR logic above it. No new MCU-specific motor-control code.

Proposed modules: twai_backend (public adapter and owner); twai_tx (one immutable owned TX, completion/cancellation state); twai_rx (timestamped bounded RX queue and health); twai_diagnostics (first fault/recent history and snapshots); twai_recovery (explicit transport epochs). Configuration includes bitrate, pins, effective sample point, clock, SJW, queue capacity and SDK provenance, not joint identity.

State: OFFLINE -> QUALIFYING -> READY -> FAULTED -> QUARANTINED -> QUALIFYING. No automatic motion restart. Motor lifecycle remains separately locked if an SDO/PDO outcome or demand history is uncertain. Operator confirmation and independent torque isolation required for controller recovery. Do not claim that controller reinitialization clears motor target buffers.

TX result contract: exact requested frame, sequence/epoch, stage, submit return, callback received/success/match, ownership fence, absolute deadline and software timestamps, error-category counts and transport state. No success from queue acceptance. Keep retry=0 for existing motion/state-changing operations. No ACK bypass. Arbitration is normal CAN contention; distinguish arbitration from actual bus error, but do not introduce retransmission for motion in this design. A future separately qualified bounded read-only retry policy can never be applied to motion or ambiguous writes; J6 139.843 ms recovery is not 2 ms recovery.

RX: copy inside driver callback, timestamp and enqueue without allocation/printing. Queue sizing based on measured peak burst and consumer service time; candidate 128 or 256 entries, not proof of reliability. Measure high-water and service gaps; overflow invalidates transaction epoch, never silently drops old frames into a valid epoch. Audit ISR priority/cache safety, internal RAM placement, timer task progress and watchdog behavior. SDK config is not changed merely to hide errors. No raw ECC reads or unapproved SDK patch.

Recovery: preserve counters and first fault, invalidate all protocol transactions and motion authorization, inhibit new sends, establish ownership quiescence or verified cancellation, discard quarantined RX/TX only through audited driver lifecycle, then new transport epoch. Bus-off recovery only if there is no retained transmission to replay. If driver cannot prove safe cancellation/queue disposal, remain quarantined until explicit controller reset under physical inhibition. No automatic delete/recreate in motion. Read-only passive qualification after recovery; motor qualification separately. Old generation callbacks and frames cannot authorize new transactions.

## 5. Physical discrimination

ACK is a physical CAN acknowledgement from at least one receiver; it is not an SDO reply and does not identify which node received a frame. Error-active with TEC8 does not mean healthy communication. Form/stuff/bit errors in passive windows and D9 with no reset request require electrical evidence as well as SDK analysis.

For both benches document actual transceiver part, RS mode, 3.3 V rail, CAN reference/common-mode within rated limits, wiring/connector continuity, end termination (two 120 ohm resistors at physical ends; about 60 ohm with power removed), cable/stubs and motor rated supply. The [TI SN65HVD230 reference](https://www.ti.com/product/SN65HVD230) identifies RS high-speed/slope-control/low-power modes. Verify actual module circuit rather than assuming breakout silk-screen. Do not hotplug or measure resistance on energized equipment. Observe TXD, RXD and differential bus with suitable safe instrumentation; isolate motors for independent two-peer tests. Use a listen-only analyzer for motor-bus observation so a third active peer does not mask missing motor ACK. A valid waveform at motor and missing ACK points to motor-side acceptance/driver; dominant ACK on bus but not RXD points to return path; correct RXD with error points toward controller sampling/timing. These are discriminators, not automatic diagnoses.

Independent additional blocker: J4 audit reports 24 V M6030G947 and J5/J6 M6030G9 family; Studio initialization and runtime electrical checks enforce 32.4–39.6 V (36 V bench). A transport fix cannot qualify 24 V motors. Introduce independently verified per-actuator electrical/model profiles before their motor tests; never raise supply to satisfy the old guard. Exact nameplates/limits remain pending.

## 6. Implementation and qualification sequence

1. Evidence-only instrumentation on current Studio baseline: exact TX rejection and completion stages, RX subcounters, first/recent errors, state changes, SDK/config/build fingerprints, terminal fault snapshot before any cleanup. Preserve all motion/stop policies.
2. Portable TX/recovery state tests: pre-submit reject, callback failure/mismatch/missing/late, RX overflow, stale epoch, error-active/passive/bus-off, queue retained, controller reset, no automatic replay. Real hardware evidence separate.
3. Compare exact SDK tag and installed source/build. Evaluate upstream fixes in a pinned isolated SDK build, not global edits. Reproduce with two independent normal-mode CAN peers and no motors, using normal ACK, bidirectional mixed payload and arbitration at representative rates. Isolated no-peer negative control only; self-test not a pass for external CAN.
4. Physical read-only motor campaigns under torque isolation. Use existing D02/D03 and passive evidence, fixed setup/config, actual sample-point readback. Stop on new unexpected errors and save first/recent trace. No repeat-until-pass or hidden retries.
5. Requalify real-time transport separately with representative normal-ACK 500 Hz traffic and injected communication faults on isolated peers. Proposed engineering gate: 100000 completed cycles (200 s at 500 Hz) per tested configuration, no missing/mismatched callbacks, RX loss, replay or unexplained protocol errors, deadlines met. This is a screening test, not safety certification.
6. Only after electrical and transport qualification, reuse existing supervised motor regressions, independently qualify physical stop, fault containment and model-specific electrical/travel envelope. All joints and eventual multi-axis topology require separate evidence. Do not change 2 ms schedule or fixed profiles to accommodate transport faults.

No current evidence identifies a single cause of every fault. The most useful next implementation is diagnostic stage 1, followed by exact SDK and independent peer qualification; do not ship speculative recovery or upstream patches as a finished solution.

## 7. Backend implementation candidate

Shared adapter now unifies ordinary/timed TX, requires ownership fences on every build (historical fence-OFF experiments are no longer reproduced by this candidate), and retains per-request metadata, first TX fault, first bus error and newest 32 error events. RX queue 128 entries, driver/overflow/format/discard counters, high-water, quarantine sink. Error flags are public driver callback flags, not ECC. All history counters survive controller recovery; the SDK's bus-error counter may reset. TX failure can release descriptor ownership only after matching callback and idle fence; delivery remains uncertain to protocol. Recovery refuses an owned descriptor, nonempty queue or callback loss; quiescent disable/enable or bus-off recovery followed by 200 ms clean receive quarantine creates a new transport epoch, not motor authorization. No delete, retry or replay. Idle-only transport faults may clear the motor-service lock; uncertain transactions retain lock even if transport recovers. Explicit CAN recovery confirmation required; independent torque isolation mandatory. No change to motion algorithms or limits. Installed SDK race and electrical causes remain unresolved; no ECC overlay or unmerged SDK patch applied. Compile and hardware qualification pending.

The pure C ownership gate passed all 96 input combinations; no driver execution is implied. Quarantined SDO traffic blocks requalification. SDK and physical qualification pending.

## 8. 16 December follow-up: strict epoch correction and isolated driver candidate

Reviewed J4/J5 audits and J6 DECC-R, TR00–TR05, CH01-B and root-cause matrix. J6 ECC D9 is a real TX ACK-slot miss, not a callback timeout; its recorded HAL reset flag was zero. Form errors with no application TX and failed sample-point sweeps rule out a universal descriptor-only correction. One guarded read-only recovery took 139.843 ms, far outside a 2 ms cycle. No normal-mode ACK correction is established. The 24 V supply profiles are a separate initialization change.

Reviewed exact upstream v6.1.1 on-chip driver blob ae528af92a480c812958c883e15e7b15ff578288, issue [#19068](https://github.com/espressif/esp-idf/issues/19068) (open) and [PR #19375](https://github.com/espressif/esp-idf/pull/19375) (open, unmerged; last updated 2026-12-01). The PR adds a per-node spinlock around task/ISR HAL and queue transitions and releases it around callbacks. The issue's stall has TEC/REC zero and no completion, unlike the connected J6 ACK fault. Upstream issue reporter's own earlier experiment is not our hardware validation. All 12 on-chip-source patch hunks were checked for unique matching context against the v6.1.1 source; build and hardware execution not performed here.

Confirmed adapter defect: discovery previously reset its error/state/driver baselines on every epoch begin, even if a transient passive fault's error counters had returned to zero. Bus-error callbacks also left RX eligible until task-side health checks. Now the ISR immediately quarantines RX on a reported bus/arbitration event or state transition, and callback-queue loss also quarantines. Coalesced RX is discarded instead of trusted; lost SDO traffic is counted on overflow. TX completion still runs for descriptor ownership. Only explicitly qualified controller recovery can reset health baselines. Strict epoch tests exercise mismatched historical counters. This contains corrupted/ambiguous RX, including ESP32 errata exposure, without retrying, bypassing ACK, changing bitrate/sample point, or changing any motor profile.

The SDK patch is deliberately not in the normal Studio image. It is stored verbatim as a diagnostic-only patch in `Firmware/ESP32/Tests/ESP32_Motor_Testing/tools/twai_sdk_race_v611.patch`; the helper pins the upstream blob and copies the driver component outside IDF_PATH. Use only an isolated, independently torque-inhibited single-motor read-only D02 comparison after wiring review, or a separate motor-free peer campaign. Different build directories and complete provenance are mandatory. Do not treat the candidate as a proven ACK fix or enable it in motion builds.

From the motor-testing directory in an ESP-IDF 6.1.1 terminal, build-only A/B for a confirmed node (example node 4; substitute the observed node):
```powershell
idf.py -B build_ack_stock -DTEST=D02 -DTEST_NODE=4 build
python tools/prepare_twai_sdk_candidate.py --output build_ack_candidate/overlay/esp_driver_twai
idf.py -B build_ack_candidate -DTEST=D02 -DTEST_NODE=4 "-DTWAI_SDK_RACE_OVERLAY=$PWD/build_ack_candidate/overlay/esp_driver_twai" build
```
Check `TWAI_DIAG_CONFIG` for sdk_race_candidate=0/1 and strict_epoch=1, and retain exact binary/SDK provenance. No ACK bypass, no arbitrary timing sweep. If both builds report a correlated ACK-slot miss, capture a real normal-ACK peer and/or the motor-end differential waveform plus TXD/RXD under reviewed lab conditions. A dominant ACK on CAN but absent on RXD localizes the receive path; absent ACK at the motor requires request-integrity/motor-interface investigation. No automatic motion restart.

References: [ESP32 TWAI API](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/twai.html), [ESP32 early-edge erratum TWAI-3.13.10](https://docs.espressif.com/projects/esp-chip-errata/en/latest/esp32/03-errata-description/esp32/twai-negative-phase-error.html), [RX erratum TWAI-3.13.5](https://docs.espressif.com/projects/esp-chip-errata/en/latest/esp32/03-errata-description/esp32/twai-invalid-received-data-frame.html), [TI SN65HVD230](https://www.ti.com/product/SN65HVD230), [CAN physical layer implementation guide](https://www.analog.com/en/resources/app-notes/an-1123.html).

Candidate preparation uses exact, unique hunk application instead of an implicit Git working-directory prefix. Duplicate same-state callbacks are not transitions; actual state changes continue to invalidate the transport epoch.

## 9. Isolated initialization recovery candidate (16 December)

J5 branch testing/j5-hardware-retransmission at 1894828 demonstrates a matching successful driver callback following ACK error, TEC7, one discarded SDO, and application failure TX_RETRY_RECOVERED_RX_UNQUALIFIED. This is not NMT4 or a qualified SDO response. The classic ESP32 v6.1.1 HAL selects single-shot for every retry count other than -1; positive counts do not implement bounded hardware retries. Native -1 can retain a frame indefinitely and cannot be enabled on this shared motion controller as a per-read policy. Keep strict single-shot in Studio. No edits to Roaa's branch.

The explicit isolated Initialize operation now owns a bounded ACK recovery scope (8 recoveries total, at most two additional attempts per upload). Match the exact failed request, one pure ACK event, matching failed completion, released descriptor, TEC8/REC0 and unchanged RX/callback/state health. In quarantine, discard at most one matching expedited orphan (never accept its value), observe the original 250 ms response window plus margin (350 ms), then controller requalification and 200 ms quiet period. A new event or unrelated/duplicate SDO fails closed. Fresh same-node heartbeat with unchanged qualified NMT transition policy is required. Only the new SDO_TX lock may clear. Reads may retry; ambiguous initialization downloads are not replayed, but their intended value can be verified by a new correlated upload before the original lifecycle postconditions. If value differs, lock. No NMT/heartbeat retry, no heartbeat-active/motion recovery, no automatic rearm, no change to supply or pending-target admission. The new recovery scope is a bench candidate; bounded response-window assumptions, controller reset behavior, and hardware recovery need validation. INIT_ACK_RECOVERY and TWAI_SDO_RECOVERY events expose progress. Existing J4-J6 24 V motion qualification remains pending.

### State-aware isolated write recovery

J5 log 17:16:36–38 Cairo, 16 December: three isolated ACK recoveries, final TEC/REC 0/0, 60/63 successful transmissions; reads 60FF and 606C recovered, disable 6040 desired 0 read back 2. No disable or initialization PASS. Exact recovered ACK with mismatching readback now returns an internal requalification outcome. The initialization FSM alone can issue a new bounded disable or common volatile configuration command: three fresh full snapshots must match either the previous qualified state or the requested disabled state, including unchanged node/NMT, motion demand/cache, supply band, position window and remaining configuration. If already applied, skip reissue. At most three commands per field and existing global ACK recovery budget. Unexpected state, inconsistent observations, unrelated protocol faults or exhausted budget remain terminal for that operation. No blind replay or change to watchdog/sync normalization, motion, save or NMT recovery. Hardware validation pending.

### Native retry completion and offline recovery scope (16 December)

J5 17:35:33 log: 28/28 confirmed transmissions, one ACK event, TEC7/REC0, one orphan SDO, TX_EPOCH_CHANGED. Earlier recovery erroneously required a failed completion and TEC8. Pure ACK attribution, matched completed TX and released ownership, controller health, exact request identity and unchanged receive history now qualify either single-shot or native completion for isolated recovery. Successful native retry is explicitly TX_ACK_RETRIED_RX_UNQUALIFIED; no quarantined value is accepted. Multiple attributable ACK events may qualify if trace and driver counters agree. Unknown/mixed errors, lost ownership, mismatched/duplicate orphan or changed health remain excluded. Offline Detect now shares recovery; its host timeout is 20s. Offline Initialize replaces the eight-event cap with a 45s recovery admission window, Detect uses 10s after discovery, and original three-attempt state-qualified writes remain bounded. Native diagnostic build is opt-in STUDIO_NATIVE_RETRY_DIAGNOSTIC=ON in a separate build directory; default strict single-shot stays unchanged. Actual retry count logged. Native frame allowlist rejects target/mode/enable writes, PDO, SYNC, timed traffic, NMT Start and save/address commands; mode preparation/start independently reject native configuration. No motion qualification from this change. Native retry is not time-bounded at the hardware level: a missing ACK can retain a descriptor and require independent isolation/controller reset. Recovered SDO response windows, reset behavior, all physical ACK causes, 24 V profile qualification, and ESP-IDF build remain pending.
