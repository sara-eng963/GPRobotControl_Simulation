# Successful and failed execution paths

Sources are pinned to [Sara's 0a 79188](https://github.com/sara-eng963/GPRobotControl_Simulation/tree/0a7918807e034129e9f0c3e9170582d4cfef2864), the intended regression-worktree revision. This does not establish that every historical local tree was clean at that commit. The current tester branch contains an older copied backend; reading only that copy would misrepresent later Sara-worktree experiments.

## Application and transport comparison

| Experiment | Application path | Transport and ownership | What the comparison establishes |
|---|---|---|---|
| D02 | main/D02.c:84 alternates 6064/6041,50 ms response deadline,100 ms intended read interval, RX drain during idle, tick-based polling | Standard can_backend_twai.c:130: static descriptor/buffer, single-shot, callback queue,100 ms completion wait, optional pre/post idle fence | Accepted submit plus matched failed callback means a TX failure, distinct from response timeout. This pacing is not a 2 ms production schedule. |
| DPROD | main/DPROD.c:17 uses the production master's receive-only polling; yields a tick even when a response just completed;17 sequential uploads,200 ms SDO timeout | CMake explicitly links the same standard backend, plus the STM32 application CANopen master and root Avatar drive/codec | No different low-level driver was demonstrated. Request count, timing, initialization and polling exposure differ. |
| D06-c | Validates heartbeat, node and controlword before 16 stationary samples | Standard backend, no retries | Second setup upload 6040 failed. No sample mean/spread or calibration exists. Initialized zero fields are not acquired parameters. |
| D04 | Setup uploads precede heartbeat/feedback monitoring | Standard backend, default settings | Latest 1A03 count read failed before monitor start. Prior missing TPDO4 requires NMT/trigger interpretation. |
| PRE-OP restoration | CH transport's guarded before/after profile; one permitted write with ACK/readback; state gates | Independent CH backend:128-entry RX queue, timestamped copied RX, separate callback/error queues and bounded diagnostic read recovery | Clean 36 reads plus one write is useful independent application evidence, but shares ESP32, SDK and external interfaces. |
| DECC | diagnostics/DECC.c:121 fixed 6064,222 maximum,50 ms post-return observation even after failed TX; observed 120–130 ms spacing | Sara backend plus separate diagnostic HAL overlay; no ACK retry | Localizes the error but does not measure bus voltages. Instrumented ISR timing differs from unmodified production. |
| DREG4P | Eight W-order reads/group,2,000 groups planned,8 ms individual deadline | d 2d_timed.c: separate owner/queues, completion/error correlation, idle fence; narrow arbitration-only recovery | J6 entry passed,22 workload reads then ACK. Fence counts are not TX-success counts. No 2 ms group guarantee. |
| D08-Y |4,000 frames at 2 ms,4,000 at 1 ms,4,000 back-to-back | Timed backend, self-test/loopback; no remote ACK requirement | Exercises its isolated scope; cannot certify external ACK under motor traffic. |

Pinned sources: [D02](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/0a7918807e034129e9f0c3e9170582d4cfef2864/Firmware/ESP32/Tests/ESP32_Motor_Testing/main/D02.c#L84), [DPROD](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/0a7918807e034129e9f0c3e9170582d4cfef2864/Firmware/ESP32/Tests/ESP32_Motor_Testing/main/DPROD.c#L17), [standard backend](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/0a7918807e034129e9f0c3e9170582d4cfef2864/Firmware/ESP32/Tests/ESP32_Motor_Testing/components/can_protocol/can_backend_twai.c#L130), [timed backend](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/0a7918807e034129e9f0c3e9170582d4cfef2864/Firmware/ESP32/Tests/ESP32_Motor_Testing/main/d2d_timed.c).

## Callback and queue implications

The standard backend copies bytes into a static buffer and submits its descriptor address. Fence OFF records callback frame identity without enforcing it; fence ON also checks identity and driver idle around reuse. A matching address is not a unique transaction token when the same descriptor is reused. Queue-free 4 is a status snapshot, not proof that all prior ownership transitions were correct.

The timed backend rejects a non-owner sender, unexplained error events before the next command and error events accompanying a nominally successful callback. These contain faults; they cannot correct an electrical disturbance or establish the internal SDK interleaving.

The independent CH path uses a 70 ms quiet guard and nominal 50 ms response observation, with longer logical budgets. Observed recovery around 140 ms spans about 70 control periods. A valid recovered read is functional acquisition with strict transport FAIL. SDO has no transaction sequence number; the guard cannot distinguish arbitrarily late identical responses.

## SDK and ISR findings

Official ESP-IDF6.1.1 revision inspected: `051e4c4eb20346e043cdd47bc388fde75ff8af63`. Files inspected include esp_twai_onchip.c, esp_twai.c, twai_hal_v 1.c and the ESP32 twai_ll.h. See the [release](https://github.com/espressif/esp-idf/releases/tag/v6.1.1).

The saved local TWAI_SDK_Review.txt exports installed files under C:\esp\v 6.1.1\esp-idf. Lines 2150–2279 and 2560–2629 corroborate the relevant source behavior:

- ISR obtains HAL events and may apply an RX-errata reset before callbacks.
- TX callback occurs before clearing the current-frame pointer and publishing idle.
- Task-side atomic hw_busy operations do not themselves serialize the complete pointer/HAL handoff against the ISR.

Official driver lines 216–323 and 620–670 show the same ordering. The recorded original HAL hash exactly matches the official release file:

`229465dec2a2c8e9a38dc8c6ffd9bed1f588ce6598df46d3d71a34d767f03c86`

This ties one recorded component to the release; it does not establish the whole installed SDK or every tested ELF. Sara's separate J2 audit also mentions a local v 6.1 checkoutfff 9895c 82d 7, so do not assume identical SDK builds across every joint/run.

[Issue 19068](https://github.com/espressif/esp-idf/issues/19068) reports a permanent TX pipeline stall with continued RX, zero TEC/REC and no bus errors; its author tested a 6.0 fork and inferred other branches by inspection. J6 instead has a completed failed callback and a real ACK_SLOT capture with TEC8. These are different signatures. [PR19375](https://github.com/espressif/esp-idf/pull/19375), open when checked 15 December, proposes handoff serialization. Its description says hardware-dependent validation was not executed. It is a review lead, not a proven ACK correction.

## ECC and silicon interpretation

The ESP32 LL reads ECC once, rearming the error interrupt. HAL decodes error type/direction/segment; the public callback exposes coarse flags. An extra application read can disturb that ownership. DECC copies the already-decoded event through a diagnostic overlay instead.

`D9 = (3<<6) | (0<<5) |25`: OTHER, TX, ACK_SLOT. The connected event's reset_requested 0 argues against an RX-reset request causing that event; it does not establish that no reset ever occurred. ESP TEC8/REC0 does not reveal the motor's receive/error counters.

Espressif's [v 3.1 errata](https://docs.espressif.com/projects/esp-chip-errata/en/latest/esp32/_tags/v3-1.html) retain TWAI defects. [TWAI-3.13.10](https://docs.espressif.com/projects/esp-chip-errata/en/latest/esp32/03-errata-description/esp32/twai-negative-phase-error.html) describes transmitted-bit corruption after an early edge whose phase error exceeds SJW, with no documented workaround/fix. It is a relevant hypothesis, not a demonstrated cause. Other lost-interrupt/RX-reset errata must be assessed by their triggering conditions. Preserve HAL workarounds rather than disabling them to hide symptoms.

## What the timing sweeps actually requested

Official 6.1.1 esp_twai.c:26–62 chooses 750 permill by default at bitrates at least 800 kbit/s. Its exact function was compiled on the host with equivalent parameter structures and ESP32 constraints. Assuming an 80 MHz source:

| Requested permill | BRP | HAL propagation + phase 1 | Phase 2 | SJW | Calculated sample point |
|---|---:|---:|---:|---:|---:|
|0 (default)|4|4+10=14|5|2|75%|
|750|4|4+10=14|5|2|75%|
|800|4|4+11=15|4|2|80%|
|875|4|4+12=16|3|1|85%|

All use 20 time quanta/bit,50 ns/quantum and 1 Mbit/s. HAL combines propagation+phase 1 into hardware TSEG1. SJW is 100 ns for the first three rows and 50 ns for the last. Integer truncation changes the requested 87.5% to 85%. See [timing_calculation.txt](timing_calculation.txt).

**Limit:** this is an exact calculation for inspected release code, not a measurement of historical controller registers. CPU160 MHz does not mean peripheral clock 160 MHz. The local export does not include the timing-helper body; the historical per-build source/clock/register data are missing. Confirm those before assigning calculated values to a particular ELF. The release source nevertheless refutes the assumption that default-to 750 necessarily changed timing.

The checked-in sdkconfig has FreeRTOS100 Hz, CPU160 MHz, power management disabled and TWAI IRAM/cache-safe options disabled. Tick-based polling can explain roughly 10 ms dequeue quantization and DPROD's extra yield. It does not itself explain a hardware ACK-slot miss. Each Windows build can have a different generated config. No flash/cache stall was correlated with a fault. Changing an IRAM option alone is not a supported fix; callback dependencies and data placement also require review.

## CAN ACK versus application response

A CAN receiver acknowledges a valid received frame regardless of whether its application wants that identifier. An unsupported object affects the later SDO response; it does not normally select whether to generate CAN ACK. Any other active node can also acknowledge, so adding an active observer can mask missing motor ACK. See [Kvaser's protocol explanation](https://kvaser.com/lesson/can-error-handling/).

An ACK-slot failure therefore permits several causes: invalid request at the motor, motor unable to drive ACK, distorted/lost ACK on the return path, or incorrect local sampling. No SDO reply after failed TX does not distinguish them, because error handling can invalidate the frame.

6061/2620 silence is separate. Some requests had successful CAN completion and clean counters without a reply or explicit abort. Requested mode 6060 is not actual mode 6061. The manufacturer lists 2620 as a maximum-limit parameter but does not establish its tested-firmware read behavior. Preserve timeout conditions and widths; obtain a firmware-matched EDS or existing vendor read capture before another query. Do not infer unsupported objects or safe limits.

## Manufacturer and cross-joint interpretation

The saved manufacturer CANopen manual v 1.6 describes an isolated interface on pp 3–4; RPDO4 target 32/type 1 on p 22; TPDO4 position 32/status 16/type 255 on p 24;2 ms interpolation on pp 28–29; producer default 1000 ms on p 29; consumer example 2000 ms on p 30; NMT examples on p 31. These defaults do not replace actual J6 measurements. It contains inconsistent example IDs/widths and does not establish the wrist connector or CAN-side reference pin. Do not bond guessed COM or power ground to an isolated domain. The [manufacturer listing](https://avatarroboticparts.com/download/m/) corroborates available documentation/EDS, not a matched EDS for this unit.

J4 fixed 6064 produced 26/27 then ACK; fixed 6041 produced 7/8 then BIT. Replacing ESP32 and transceiver together did not eliminate a later 7/8 D03 bit failure. J5 D03 failed after seven uploads, and a separate D02 status request failed. These weaken a uniquely J6-specific explanation, but are not fully matched electrical comparisons.

Sara's J2 persistent silence/first-frame failures stopped after wire/termination correction:222/222 baseline,222/222 fenced,220/220 mixed D05 TX; later DREG3R15,859 clean TX and DREG4P16,000 clean reads. A subsequent DREG4W controller-heartbeat ACK failure and separate WL-PANIC-01 remained open. Do not transfer J2 PASS, calibration, consumer timing or motion permission to J6.

## Six-axis 2 ms feasibility

For a standard Classical CAN data frame, a conservative bound including intermission is `47 + 8*DLC + floor((33 + 8*DLC)/4)` bits, allowing maximum stuffing through CRC. At 1 Mbit/s, bits equal microseconds. This is an analytical bound, not measured occupancy.

| Assumed cyclic frame | Count/cycle | Bound/frame | Total |
|---|---:|---:|---:|
| RPDO4 target, DLC4 |6|95 us|570 us|
| TPDO4 feedback, DLC6 |6|115 us|690 us|
| SYNC, DLC0 |1|55 us|55 us|
| Total |13||1315 us /65.75% of 2 ms|

The remaining 685 us must cover background heartbeats/PDOs, software release/completion jitter, arbitration blocking and any allowed fault traffic. A frame already on wire cannot be preempted. Verify feedback's actual relation to RPDO/SYNC; its COB-ID alone does not establish timing. Account for unsolicited TPDO1/3 traffic before changing it through a separately reviewed configuration phase.

Two SDO reads per axis need four DLC8 frames per axis,24 frames total: conservative 3240 us before processing. This worst-case schedule cannot be guaranteed inside 2 ms. Validate PDO/SYNC for cyclic control; use bounded SDO scheduling for startup/diagnostics. Serial dequeue times, isolated loopback maxima and J2 burst tests do not qualify the six-axis schedule.
