# Root-cause assessment and remaining sequence

**No permanent ACK/bit-error correction is validated.** This ranking sets investigation priorities; it does not assign probabilities. The disconnected link, intermittent active faults and ISR assertion may have different causes.

## Ranked hypotheses

| Priority / explanation | Supporting evidence | Contrary evidence and completed tests | Uncertainty | Smallest discriminator / equipment | Expected outcomes |
|---|---|---|---|---|---|
| 1. Marginal external signal path: connection, termination, reference, supply or module mode | A disconnected link caused silence. J4/J5/J6 fail across different application backends. Form/stuff errors also occurred without application TX. | Repaired J6 received 2,522 clean frames. J4 had a reported 60-ohm measurement and still failed after replacing ESP32/transceiver together. These exclude neither an intermittent contact nor poor signal margin. | Whether a valid request reaches the motor and ACK returns; actual Rs wiring, termination placement and electrical margin. | Document missing electrical details with a meter while deenergized; if sound, capture TXD, RXD and CAN voltages with a borrowed scope. | Bad bus with correct TXD implicates the external path. ACK on the bus but absent at RXD implicates the receiver/return path. Clean short trials remain inconclusive. |
| 2. Bit timing or clock margin, possibly interacting with ESP32 silicon errata | External failures coexist with clean isolated self-test. ESP32 v 3.1 retains a documented early-edge resynchronization defect. | Previous timing sweeps failed. However, inspected SDK default and 75% are identical, and requested 87.5% calculates 85% while changing SJW. | Actual clock/registers, motor timing, transceiver delay and early-edge magnitude. | Inspect existing build/helper/config files; correlate actual timing with scope edges if needed. | A qualifying early edge followed by shifted transmitted bits supports the silicon interaction. Distortion before that point supports an electrical cause. Another arbitrary sweep would not establish either. |
| 3. ESP-IDF task/ISR handoff or descriptor lifecycle defect | SDK ordering, upstream issue 19068/PR 19375 and Sara's WL-PANIC-01 assertion are concrete leads. All backends share the peripheral/SDK. | J6 has a matched failed callback, ACK_SLOT capture and TEC8; upstream 19068 reports a pipeline stall with zero bus errors. Fence fail 0 did not eliminate ACKs. Idle errors do not require application TX buffer reuse. | Exact SDK/binary per run and ISR interleaving. | Audit existing backtrace, ELF, SDK/config hashes and error timeline offline before proposing instrumentation or a driver change. | Slot/pointer corruption supports a lifecycle defect. Faithful software reporting of a real ACK-slot miss leaves physical/timing explanations open. Fixing the assertion alone does not close ACK faults. |
| 4. Motor-side CAN interface, clock, isolated supply or firmware | Connected failures; no matched response after failed TX; local self-reception succeeds. | Multiple joints/models fail. The same J6 completes clean restoration and DPROD. CAN ACK is separate from SDO object support. | Whether the motor received a complete valid frame but could not acknowledge it. | First establish motor-end waveform; then, if needed, compare an independent normal CAN controller on the same reviewed fixture. | Valid request at the motor with no ACK across independent controllers strongly implicates its interface. Success with another controller alone does not prove either endpoint defective. |
| 5. Cadence or incoming traffic triggers another defect | DPROD, CH and DECC expose different polling/spacing. Heartbeat phase comparisons produced different failure counts. | Faults span payloads, cadences and heartbeat phases; some preceded application TX. One stopped trial cannot establish a rate difference. | Actual on-wire phase and ISR history at failure. | Correlate existing full traces first; add timestamps only if they would answer a specific unresolved question. | Reproducible edge/contention correlation supports a trigger. Lack of overlap in software dequeue times does not rule out wire interaction. Arbitration loss is distinct from ACK failure. |
| 6. Unsupported SDO object or configuration is causing ACK errors | 6061/2620 time out; RPDO4 reverts to 255; heartbeat 1000 differs from target 100. | ACK faults also hit working 6064/6041/6040, mapping counts and controller heartbeat. CAN ACK is not application object acceptance. | Separate compatibility/persistence issues still matter for commissioning. | Review saved vendor responses and firmware-matched EDS/manual; no new motor queries now. | Valid TX with silence or an SDO abort establishes application behavior, not the ACK root cause. Do not write configuration to try to cure ACK errors. |

The electrical row groups possibilities because current records cannot rank them reliably within that group.

## Exact transceiver implications

The operator confirmed **SN65HVD230 module at 3.3 V**, with a disconnected CAN link reconnected. The project design independently names this module, CAT5 and two 120-ohm resistors. Neither verifies the installed Rs network or measured supply margin.

[TI's datasheet](https://www.ti.com/lit/ds/symlink/sn65hvd230.pdf) describes 3.3 V operation, up to 1 Mbit/s, adjustable slew rate and a receiver that remains active when Rs high disables the driver. Slower edges increase delay. It also describes termination placement and common-mode limits. These are specific missing checks; they do not establish that the module is faulty. Do not change Rs or termination blindly. Approximately 60 ohms alone does not verify placement, edge quality, cable impedance or reference margin.

## A. Finish the offline record

- **Why:** bind failures to actual source/configuration and remove duplicate captures.
- **What is new:** verifies provenance and realized timing instead of producing another first-fault count.
- **Equipment:** existing PC/files only. **Dependency:** none. **500 Hz contribution:** prerequisite evidence, not physical qualification.
- **Acceptance:** each comparison has known metadata or explicit unknowns; repeated timestamps/run paths count once; verify whether the installed helper made default/750 identical.

Recover existing session.log, session.serial, report files, ELF/bin, sdkconfig, CMakeCache, compile_commands, source fingerprints and SDK revision from the directories in [evidence_access.md](evidence_access.md). Preserve original bytes and hashes. No rerun is necessary to recover saved records. A fresh-READY host failure with no dispatch is not a CAN failure.

If this identifies an independent software defect, propose its correction separately for review. The absence of provenance is not evidence that hardware failed.

## B. Complete only missing deenergized electrical checks

- **Why:** examine the highest-priority details that were not measured/documented.
- **What is new:** identify actual Rs routing, termination positions, connector/reference path and the repaired link.
- **Equipment:** multimeter and exact module/connector documentation; no second controller or scope assumed.
- **Dependency:** verified identity/pinout. **500 Hz contribution:** physical prerequisite.
- **Acceptance:** recorded continuity, polarity, no unintended shorts, correct end termination and a documented reference arrangement against the actual part requirements. Nominal DC results rule out gross DC defects only.

With all bus participants deenergized, document cable length/stubs, repaired-connection continuity and retention, CANH/CANL polarity, both end terminators and measured total resistance. Identify the module's Rs circuit. Do not assume a standard CAN DB9 pinout: the manufacturer manual uses different pins and the wrist connector needs its own confirmation.

The motor manual describes an isolated CAN interface. Identify its actual CAN-side reference from verified documentation before connecting a ground; do not bond a guessed COM or motor power negative. Powered supply/ripple measurements require a separate approved measurement session. A3.3 V label is not a ripple measurement.

If existing recovered records already provide these measurements, reuse them. Correct a demonstrated violation deenergized and preserve before/after evidence.

## C. Independently observe one failure if the cause remains unresolved

**Preferred equipment:** borrow a scope/MSO with four analog channels, approximately 100 MHz bandwidth, at least 500 MS/s, sufficient memory and error/segmented capture. Use differential or isolated probes where required by the verified grounding arrangement; ordinary earth-referenced probe grounds can unintentionally bond isolated domains. Have the lab confirm suitable probes. This specifies measurement capability, not a purchase recommendation.

Capture CANH/CANL to derive differential/common-mode voltage together with local transceiver D/TXD and R/RXD. Correlate motor-end voltage if localization requires it.

- **Why:** ECC says ACK was not detected; independent waveforms reveal whether it existed and where the request degraded.
- **What is new:** adds evidence absent from prior sample sweeps, loopback and D02 repetitions.
- **Dependency:** documented connections/supplies and approved instrumentation.
- **500 Hz contribution:** localization first; later the instrument can measure deadlines.
- **Acceptance:** one fault correlated across request bytes, TXD, bus, RXD and error record. If no fault occurs within a predeclared bounded observation, mark inconclusive, not fixed.

A powered measurement requires **separate local authorization and independently verified continuous torque inhibition and cutoff**. Use a reviewed existing normal-ACK, single-shot, read-only path. Stop at first fault; no configuration writes or state commands. Scope observation adds no ACK participant.

| Failed-frame observation | Next conclusion |
|---|---|
| TXD missing/wrong before the bus driver | Inspect descriptor/HAL/controller state. Distinguish wrong software bytes from a controller bit shift using preceding edges and timing. |
| TXD correct but bus waveform wrong | Investigate transceiver supply/mode, loading, cable or reference, localized by endpoint capture. |
| Complete valid request at motor, no dominant ACK on bus | Motor receive/ACK interface becomes primary; verify voltage and timing, not only the decoder's label. |
| ACK on bus but absent/late at module R | Receiver, power/mode, reference or module connection. |
| ACK valid at ESP_RX throughout its actual sample interval, yet ACK error | Controller input/clock/peripheral behavior becomes primary. Establish actual programmed timing before claiming this result. |

**Alternative only if a peer is available:** a motor-free, documented two-controller/transceiver bus with normal ACK and known synthetic frames separates an external ACK path from self-test. Failure without a motor implicates the ESP/shared fixture; a clean peer trial does not exonerate it under motor loading. No second ESP32, STM32 or analyzer is assumed available.

Sara's D08-O intentionally includes marker contention, so it is not a quiet ACK-only test. Review a suitable existing quiet phase or propose a separate small diagnostic for review. Do not send synthetic peer traffic to a motor. If neither scope nor peer is available, leave localization BLOCKED; unchanged powered repeats cannot replace it.

An active CAN observer may acknowledge requests and mask missing motor ACK. Prefer passive electrical probing or verified silent hardware. Classic ESP32 listen-only behavior also needs its silicon-errata assessment before calling it electrically passive.

## D. Validate a concrete correction

- **Why:** prove correction and containment against a named fault.
- **What is new:** a demonstrated wiring defect, lifecycle interleaving or timing margin has changed.
- **Equipment:** depends on C. **Dependency:** discriminating evidence and separately reviewed correction.
- **500 Hz contribution:** transport gate first; full motion release remains separate.
- **Acceptance:** all expected completions/replies, no unexplained bus/errors/drops/duplicate callbacks/asserts/resets, strict stop on first failure, bounded fault handling. Predeclare workload duration/load from operational reliability and fault-latency requirements.

Record exact source, SDK, binary, config, topology and motor power history. Correlate the original fault signature with corrected electrical or lifecycle evidence. Do not replay ambiguous writes. Counts of 17,36 or 222 clean requests alone do not prove permanent reliability. Preserve all historical FAILs.

## Conditional permanent corrections — none implemented

| Correction | Evidence needed | Validation |
|---|---|---|
| Secure connectors/strain relief; correct cable, termination, reference, supply or Rs mode | A demonstrated violation or waveform localization; the disconnected link is already repaired | Electrical margin and strict normal ACK under worst relevant traffic/topology, then six nodes |
| Correct SDK TX/ISR ownership, or use a reviewed STM32 production transport | Exact defect/interleaving or vendor-accepted correction; separate SDK audit | Lifecycle/fault tests and real external ACK stress tied to exact SDK/config hashes. Changing MCU does not repair wiring. |
| Explicit verified timing/clock/delay budget | Actual clock/registers and waveform margin | Relevant phase/load/temperature/topology margins; no assumption that 875 means 87.5% |
| Bounded single-owner production transport with stable frame ownership and error correlation | Source-reviewed gaps, separate from ACK diagnosis | Late/duplicate callbacks, timeout/reset and partial-cycle containment; never SYNC an incomplete target set |
| Correct per-unit configuration in reviewed commissioning | Firmware-specific maps, timing, mode/cache and persistence evidence | Readback after actual motor restart and controlled functional validation; no inherited J2 consumer/motion profile |

No production ACK bypass or retries that conceal failure. Any eventual bounded CAN retransmission policy must expose faults and fit the control deadline; none is introduced here.

## Remaining release gates

1. **Transport:** close ACK/bit fault disposition and the separate ISR assertion on the released source/SDK/config. Validate with normal ACK.
2. **Per-unit commissioning:** actual identity/connector/supply, cold/warm history, PDO widths/types/timers, heartbeat settings and mode/cache compatibility. Keep 6061/2620 unverified until resolved.
3. **Cyclic timing:** one-owner scheduler, ordered targets/SYNC, fresh feedback association, bounded queues/arbitration/ISR latency and explicit partial-cycle response. Measure continuous physical 2 ms operation under worst background traffic.
4. **J6 calibration:** independent zero/direction, signed command/feedback scales, limits, stopping reserve and brake behavior in a reviewed fixture.
5. **Single-axis motion:** separately authorized bounded position/velocity/streaming, independently measured normal/fault stop and reset/restart inhibition. Register values do not establish physical stopping.
6. **Six axes:** actual production backend and all six actuators; coordinated 2 ms timing/tracking and reviewed fault/stop validation. Virtual or J2 tests cannot qualify J6 or the group.

This document authorizes no physical experiment, NMT START, heartbeat restoration, enable, target, SYNC or parameter change.
