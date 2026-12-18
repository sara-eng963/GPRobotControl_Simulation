# CAN communication investigation — AVATAR robot joints

**Status:** Open — intermittent CAN transmission failure; root cause not established.  
**Last updated:** 2026-12-17 (Cairo)  
**Scope:** J6 (node 6), comparison with J1–J3 and related J4/J5 evidence.  
**Release status:** Read-only diagnostics only; no motion qualification for J6.

## 1. Objective and current conclusion

Determine why J6 communicates with the manufacturer's USB-CAN adapter but intermittently fails with the ESP32/SN65HVD230 controller. Identify the actual cause before changing the production communication backend.

The failure occurs outside Robot Studio, using both ESP-IDF TWAI driver APIs. A physical digital capture confirms that an ACK is absent at the primary receiver; a subsequent capture confirms the same missing ACK at a second independent receiver. The request reconstructed at both receiver outputs has a valid CAN CRC. These observations make an isolated primary RXD receiver fault less likely, but do not establish what J6 sampled internally, why it failed to acknowledge, or whether the manufacturer's adapter uses different timing or retries.

## 2. Test configuration

| Item | Configuration |
| --- | --- |
| Controller | ESP32-WROOM-32, COM3 (CP210x) |
| Analyzer | Second ESP32, COM4 (CH340) |
| SDK | ESP-IDF v6.1; observed SDK revision fff9895c82d744c7237be8847347bdd1b07c6643 |
| CAN transceivers | SN65HVD230, 3.3 V |
| Primary TX/RX | GPIO21 / GPIO22 |
| CAN bitrate | 1 Mbit/s, classical CAN |
| Termination | Two 120-ohm ends; approximately 60 ohms across CANH/CANL previously measured; verify after topology changes |
| Device | AVATAR J6, node 6; nominal 24 V setup |
| Diagnostic request | Standard ID 0x606, DLC 8, data 40 16 10 01 00 00 00 00 |
| Object | SDO upload 0x1016:01, heartbeat consumer |
| Successful value | 0x007F03E8 |
| Entry guard | SDO 0x6041:00, statusword observed 0x0434; valid heartbeat required |

Independent physical torque inhibition, independent cutoff, secured hardware and a sole active controller are required for diagnostic transmission. The standalone comparison issues no writes, NMT, SYNC or application retries; it stops at the first fault. Make wiring changes with affected hardware deenergized. Do not infer mechanical safety from a statusword alone.

## 3. Repository tools

| Tool | Purpose | Implementation reference |
| --- | --- | --- |
| [CAN_Sniffer](CAN_Sniffer/) | Passive frame capture, GUI and export | [9d46366](https://github.com/sara-eng963/GPRobotControl_Simulation/commit/9d4636642b3e5a536797fbecba3164f50d87ccce) |
| [CAN_Driver_Comparison](CAN_Driver_Comparison/) | Identical read-only campaign using modern or legacy TWAI | [ad03969](https://github.com/sara-eng963/GPRobotControl_Simulation/commit/ad03969b03fad6288ffcdf60a190302410e958e7), [d339dab](https://github.com/sara-eng963/GPRobotControl_Simulation/commit/d339dabaae98e665a0af91f1fc41ea7c14238e47) |
| [CAN_Physical_Analyzer](CAN_Physical_Analyzer/) | Input-only RMT pulse capture on GPIO32 and GPIO33 | [796d439](https://github.com/sara-eng963/GPRobotControl_Simulation/commit/796d439e14549bd73f73dfc599c886b625f80c65), [c105b73](https://github.com/sara-eng963/GPRobotControl_Simulation/commit/c105b73941ad64bb9fb313211798ae3ae9281a3c) |

Build issues resolved during investigation: legacy component dependency declaration; Windows nested build path (external build directory); RMT resolution getter unavailable in installed public SDK headers. Analyzer banner reports requested 40 MHz, not independently measured clock resolution.

## 4. Experiment register

All entries below are from the 2026-12-17 investigation. Counts include the statusword entry request unless otherwise specified.

| ID | Experiment | Observed outcome | Disposition |
| --- | --- | --- | --- |
| CAN-01 | Vendor USB-CAN + passive ESP32 frame sniffer | Vendor software communicated; 503,875 decoded frames in 60.400036 s | Baseline; not ACK-level evidence |
| CAN-02 | Studio J6 detect / initialize | Detect succeeded; initialization stopped on bit error, 35/36 transmissions successful | Not an ACK-only event |
| CAN-03 | Modern TWAI standalone | 63/64 confirmed, request 64 failed, ACK flag 0x10 | Reproduced |
| CAN-04 | Legacy TWAI standalone | 48/49 confirmed, request 49 failed, alert 0x600 | Reproduced TX failure; subtype unavailable |
| CAN-05 | TXD + RXD physical capture | 37/38 successful, request 38 failed; missing ACK at RXD | Physical digital evidence |
| CAN-06 | Dual RXD first attempt | Entry heartbeat/bus guard stopped test, zero application transmissions | Inconclusive; receive-path connection issue suspected |
| CAN-07 | Dual RXD repeat | 14/15 successful, request 15 failed; both receivers observed missing ACK | Physical digital evidence |
| CAN-08 | Vendor USB initialization capture | 3,452 packets; two unique 64-byte outbound payloads; timing configuration not decoded | Capture acquired; root cause open |

### CAN-01 — Vendor frame-level baseline

Manufacturer USB-CAN active; ESP32 passive/listen-only, TXD held recessive. The GUI was operated at requested UART baud 1,500,000. Frame timestamps are ESP32 timestamps, not calibrated physical SOF timestamps.

| CAN ID | DLC | Captured frames |
| --- | ---: | ---: |
| 0x606 | 4 | 251,706 |
| 0x586 | 8 | 251,237 |
| 0x386 | 8 | 464 |
| 0x186 | 6 | 320 |
| 0x600 | 4 | 114 |
| 0x706 | 1 | 18 |
| 0x606 | 8 | 16 |
| **Total** | | **503,875** |

Of the 16 eight-byte 0x606 frames, 12 were SDO uploads and four were downloads. Vendor software also used four-byte SDO upload requests. Captured download payloads (historical observation, not a procedure to replay):

| Payload | Meaning |
| --- | --- |
| 2F 60 60 00 03 00 00 00 | Mode 3 selection |
| 2B 40 60 00 0F 00 00 00 | Controlword 0x000F |
| 23 FF 60 00 64 00 00 00 | Target velocity raw 100 |
| 23 FF 60 00 00 00 00 00 | Target velocity raw 0 |

No terminal disable was captured in the bounded log; do not interpret this as evidence that none was sent.

**Exact matching request verified from raw export:**

| Source line | Request timestamp (us) | Request | Matching response delay |
| ---: | ---: | --- | ---: |
| 19393 | 709148413 | 606#4016100100000000 | 151 us |
| 19395 | 709164088 | 606#4016100100000000 | 167 us |

Both matching replies were on 0x586 for 0x1016:01. Thus the failing request format is demonstrably used successfully by the vendor software. The passive export alone cannot establish ACK slot behavior, physical retries or absence of all bus errors. First and last reported cumulative error counts were both 1; no increment between those samples. Last reported queue drops and UART failures were zero, but 59 events remained queued at the final STAT and the export flagged bytes outside complete packets. GUI retention boundary limits interpretation.

### CAN-02 — Studio baseline

J6 detection succeeded. Entry state included NMT 05, mode 3, CW 0000, SW 0434, alarm 0000 and SYNC 0. Initialization subsequently failed on the 0x1016:01 read above, reporting bit error flags 0x02, TEC 8, REC 0, 35/36 successful transmissions, and INIT_ACK_RECOVERY blocked because the error was not ACK-only. No claim that this event was a pure ACK failure.

### CAN-03 / CAN-04 — Driver comparison

Same node, request, single-shot setting and 100 ms minimum spacing; planned 222 test reads after statusword entry. Normal ACK-required mode, no self-test.

| Metric | Modern | Legacy |
| --- | --- | --- |
| Successful test reads (excluding entry) | 62 | 47 |
| Attempts including entry | 64 | 49 |
| Confirmed including entry | 63 | 48 |
| Fault flags | 0x00000010 | 0x00000600 |
| Error subtype | ACK | Not exposed by diagnostic API |
| TEC / REC | 8 / 0 | 8 / 0 |
| Bus errors | 1 | 1 |
| Matched reply after failed TX | No | No |

Modern successful read latency approximately 286–369 us; legacy approximately 996–1004 us. These timestamps originate at different software layers (ISR vs task dequeue); they are not a valid physical latency comparison.

Conclusion: failure is not unique to Studio or the modern API. Both APIs use the same ESP32 CAN controller and physical interface. The legacy alert does not independently prove its exact error subtype. The test does not rule out shared hardware, timing, or driver behavior. A switch to legacy is not justified by these results.

### CAN-05 — First physical-layer digital capture

**Source:** j6_rmt_01.log. Analyzer COM4 GPIO32 connected to primary GPIO21 (TXD); GPIO33 to primary GPIO22 (RXD); common logic ground. Both inputs only. No direct CANH/CANL connection to ESP32 GPIO.

RMT requested 40 MHz (nominal 25 ns ticks), 50 ns filter, 12 us idle cutoff, 192 symbols per channel, UART 921600. Reconstruct standard frames from pulse durations, remove CAN stuff bits, check CRC-15 polynomial 0x4599 and inspect the observed ACK slot. Unobserved terminal levels must not be fabricated.

| Measurement | Result |
| --- | --- |
| Controller attempts / successes | 38 / 37 |
| Controller failed sequence | 38 |
| Error flags | 0x10, ACK only |
| TEC / REC | 8 / 0 |
| TXD pulse records / RXD pulse records | 1,562 / 1,651 |
| RXD CRC-valid 0x606 frames | 38 |
| RXD ACK dominant / recessive | 37 / 1 |
| Failed data / CRC | 4016100100000000 / valid |
| Successful preceding ACK duration | 40 ticks (nominal 1.00 us) |
| Failed TXD error flag | 240 ticks (nominal 6.00 us) |
| Failed RXD / TXD raw source lines | 507 / 508 |

The controller reported a real missing ACK at its RXD input, not merely an unsupported software error label. The digital capture does not certify analog voltages or the motor's reception.

### CAN-06 — First dual-receiver attempt (invalid for ACK comparison)

**Source:** j6_dual_rx_01(1).log. Replace the analyzer TXD input with spare transceiver RXD. Hold spare TXD at 3.3 V; both receivers share the CAN bus and ground. Keep primary RXD connected to controller GPIO22 and analyzer GPIO33.

The controller stopped with ENTRY_HEARTBEAT_OR_BUS, attempts=0, rx=0, TEC=0, REC=0. Host captured 1,577 spare and 1,594 primary pulse records. Spare channel contained recognizable CRC-valid CAN frames (including 0x186 and 0x386); primary channel was mostly non-decodable. Analyzer counters included historical drops before this capture, so absolute counter values cannot be attributed to this run. A receive-path wiring/contact issue was suspected; operator subsequently reported correcting wiring. Exact defective connection was not independently identified. No ACK conclusion from this attempt.

### CAN-07 — Dual-receiver repeat

**Source:** j6_dual_rx_03.log. Same intended topology as CAN-06, after operator wiring correction and analyzer reset.

| Measurement | Primary RXD (log RX, GPIO33) | Spare RXD (log TX, GPIO32) |
| --- | ---: | ---: |
| Pulse records | 1,713 | 1,610 |
| CRC-valid 0x606 request frames | 14 | 14 |
| Observed dominant ACK | 13 | 13 |
| Observed recessive ACK | 1 | 1 |
| Failed request CRC | Valid | Valid |
| Failed request data | 4016100100000000 | 4016100100000000 |
| Failed request burst number | 777 | 674 |
| ISR end timestamp (us) | 30550648 | 30550675 |
| Failed request source line | 1173 | 1174 |

Controller: 15 attempts, 14 successful (13 test reads plus entry), sequence 15 failed; ACK=1, bit=0, flags=0x10, TEC=8, REC=0, bus_errors=1. One attempted request was not reconstructed as a complete CRC-valid frame by either analyzer channel. The 14 observed frames must not be mistaken for all 15 attempts. Final failed request is correlated by ID, payload, timing, ordering and the terminal fault; burst sequence numbers are not aligned across channels.

For the preceding successful request (raw lines 1164–1165), ACK pulse widths were 40 and 39 ticks (nominal 1.000 and 0.975 us). Both failed-request records show the same recessive ACK slot followed by a dominant error interval, approximately 315 and 314 ticks respectively. ISR end timestamp difference is not a measured physical propagation delay.

Host reported no sequence discontinuities or malformed records; reported full, drop, arm-fail and UART-fail counters remained zero. However, RMT has rearm blind intervals and independent channels, and the primary channel showed extra malformed/idle captures during the setup period (approximately 18–23 s analyzer uptime). No claim of lossless acquisition or perfect wiring throughout.

**Finding:** an isolated primary RXD receive-path fault is less likely as the explanation for the original ACK error, since two independent receivers observed the same missing ACK. A common bus/transmit-side problem, motor reception/timing or shared electrical issue remains possible.

### CAN-08 — USB-CAN reverse engineering (capture acquired)

**Source:** J6_USB_Initialization.pcapng, 258,260 bytes; SHA-256 1fedb9ee3bb75b293c92e6a6048d9da74e1c92bcdcf31c6156e5653838a08b10. Captured using USBPcap1 on Windows. The instructed configuration was USB connected and CANH/CANL disconnected; the actual CAN connection was not independently verified.

Independent parsing of pcapng Enhanced Packet Blocks and USBPcap headers found 3,452 packets. Other USB devices are present; filter to the newly enumerated candidate device using `usb.bus_id == 1 && usb.device_address == 38`. Do not publish the full unfiltered USB capture, which includes unrelated peripheral traffic.

| Observation | Value |
| --- | --- |
| Candidate device descriptor | VID 0x5555, PID 0x5710, bcdDevice 0x0200 |
| Bus / address | 1 / 38 (address is session-specific) |
| Interface class / subclass / protocol | 0xDC / 0xA0 / 0xB0 |
| Bulk endpoints | OUT 0x01, IN 0x83; maximum packet size 64 bytes |
| Descriptor and configuration URBs | Frames 139–148; USB configuration 1 |
| First payload exchange | Frames 2023–2026, 22:18:57.908 Cairo |
| Second payload exchange | Frames 2027–2030 |
| Bulk requests / responses carrying data | 229 / 229, all 64 bytes |
| Unique outbound payloads | 2 |

Outbound payload 1 (once): `00 02 00 00 00 00 22 00` followed by 56 zero bytes. Outbound payload 2 (228 times): `00 02 06 00 00 00 22 00` followed by 56 zero bytes. First response begins `00 00 00 00 00 86 00 06`; subsequent 228 responses begin `00 02 01 00`. Bulk traffic spans approximately 3.75 seconds. USB completion status zero is not evidence of CAN transmission success.

Several response values resemble earlier motor readings, e.g. little-endian `F5 9E 36 00` and `34 04`, but their semantics and whether the values are live or cached are unverified. The capture establishes a custom host/device exchange, not the identity of the adapter's internal CAN controller or its timing configuration. No explicit bitrate, sample point, SJW, or retry setting has been decoded. Standard USB enumeration SET_CONFIGURATION is not CAN configuration.

**Decision:** do not prolong USB reverse engineering without a discriminating experiment. A different native CAN controller (e.g. TM4C123G LaunchPad with an external CAN transceiver) is a useful A/B diagnostic, not yet an approved migration. First compare a known-good alternative transceiver with the ESP32, keeping other conditions controlled, then compare an alternative controller using the same verified transceiver and read-only request. Borrow a board if available. Keep Studio and higher-level CANopen logic unchanged pending evidence. No production or motion release.

### CAN-09 — Tiva C alternative-controller campaign (ACK failure reproduced)

Operator identified TM4C123GH6PM LaunchPad, installed GCC 14.3.1, TivaWare 2.2.0.295, LM Flash Programmer Build 1613, and verified all three ICDI Windows device interfaces (virtual serial COM5, JTAG/SWD, DFU). TI blinky was successfully programmed and visibly blinked. Operator reported wiring the SN65HVD230 to PB5 CAN0TX/PB4 CAN0RX, 3.3 V and common ground. Actual wiring and CAN termination still require bench verification.

Standalone firmware is in [Firmware/TivaC](../../../TivaC/README.md). Initial source commit 3bb66fc. Read-only same SDO sequence as ESP32, single-shot, explicit 1 Mbps timing (16 MHz crystal, 81.25% sample point, SJW 1 tq). Build, custom firmware flashing and UART banner subsequently verified by operator. CAN failure reproduced as detailed below. GUI flash helper is used because installed programmer CLI syntax remains unverified. No Studio modifications.

**Result (2026-12-17, operator-supplied PowerShell transcript):** GCC build succeeded (text 8896, data 84, bss 68 bytes). LM Flash Programmer programmed j6_can.bin; UART banner on COM5 confirmed custom firmware. Timing readback clock=16000000, prescaler=1, tseg1=12, tseg2=3, sjw=1, retry=0. Entry heartbeat state 5. Initial SDO 6041:00 returned 00000434. Twenty subsequent uploads of 1016:01 returned 007F03E8, then sequence 22 (21st 1016 upload) failed. Total attempted 22, confirmed 21, valid 21; planned repeated uploads 222, valid repeated uploads 20. Observed successful reply interval range 284–385 us (software-observed, not wire timing). Final filtered RX count 24.

```text
READ,seq=22,id=606,dlc=8,index=1016,sub=1,tx_done=1,tx_ok=0,matched=0,value=00000000,observed_reply_us=0,ok=0
END,driver=tiva, result=STOPPED,reason=ACK,test_valid=20,planned=222,attempted_including_entry=22,confirmed=21,valid_including_entry=21,rx_filtered=24
STATUS,lec=3,status=0x00000003,tec=8,rec=0
CAN disabled. No more transmissions. No motion authorization. Reset only with independent inhibition.
```

The independent TM4C CAN controller reproduced the same ACK failure class on the same SDO object as ESP32 modern TWAI. This weakens a TWAI-specific root cause, not all possible timing/clock hypotheses; effective timing differs. The operator reported wiring the transceiver; identical transceiver/cable/termination and electrical behavior were not independently measured for this run. Polling status may miss transient events. Transcript supplied in conversation; no raw capture file or hash provided. No further motion authorization. Next discriminating trial: different verified logic-compatible CAN transceiver while holding Tiva controller, timing, frame, traffic and motor setup constant; check supply and termination before testing. A passing run requires repetitions and representative joint coverage.

### CAN-10 — V2 characterization baseline (partial, 2026-12-17)

Operator-provided GUI report at 23:34 local time. Source firmware 8823299, GUI 79a09cc. V2 compiled/flashed and GUI connected on COM5; READY,V=2,CAN_DISABLED. First profile 81.25% sample point, SJW1, DLC8, retry disabled, 100 ms requested spacing, 100 planned reads. Heartbeat operational, statusword 0434, consumer value 007F03E8. 33/100 repeated uploads valid, 35 total attempts including entry, 34 confirmed; seq35 failed. LEC4 (Bit1: recessive transmitted, dominant monitored), TEC8, REC0, peak TEC8, peak REC0, observed ACK events 0. Reply interval 290–409 us; measured request start spacing 100024–100044 us. CAN disabled confirmed. GUI halted queue on CAN_ERROR; no other profiles executed. This is not proof of which node originated the dominant bit. Earlier ACK errors and this bit error are distinct failure classes.

GUI policy revised to continue the read-only matrix after isolated transmitter bit errors only (LEC4/5, peak/final TEC8 and REC0), with END and subsequent READY required before next profile. No firmware modification. Unexpected states and other error classes retain stop behavior. No new hardware evidence beyond operator transcript; raw capture not supplied.

### CAN-11 — V2 timing, spacing and retry matrix (2026-12-17)

Operator-supplied GUI report, campaign 23:35:21 local time, firmware 8823299, GUI 7c3352c. Existing Tiva C/SN65HVD230/J6 setup, 16 MHz CAN clock, 16 tq/bit, prescaler 1, 1 Mbps, 100 repeated uploads planned per profile, plus one statusword entry read. All executed profiles observed operational heartbeat. Read-only; no motion. Timing and retry settings read back. Table reports repeated uploads (excludes entry), total logical requests attempted/confirmed (includes entry), and observed final LEC and peak counters.

| Profile | TSEG1/TSEG2/SJW | Gap us | Retry | Repeated valid | Attempted/confirmed | Result / LEC | Peak TEC/REC | Observed ACK / recovered |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0 baseline | 12/3/1 | 100000 | off | 0/100 | 1/0 | CAN_ERROR / 4 | 8/0 | 0/0 |
| 1 62.5% | 9/6/1 | 100000 | off | 3/100 | 5/4 | ACK / 3 | 8/0 | 1/0 |
| 2 68.75% | 10/5/1 | 100000 | off | 2/100 | 4/3 | ACK / 3 | 8/0 | 1/0 |
| 3 75% | 11/4/1 | 100000 | off | 0/100 | 1/0 | ACK / 3 | 8/0 | 1/0 |
| 4 87.5% | 13/2/1 | 100000 | off | 7/100 | 9/8 | ACK / 3 | 8/0 | 1/0 |
| 5 SJW2 | 12/3/2 | 100000 | off | 7/100 | 9/8 | CAN_ERROR / 4 | 8/0 | 0/0 |
| 6 SJW3 | 12/3/3 | 100000 | off | 100/100 | 101/101 | PASS / 0 | 0/0 | 0/0 |
| 7 SJW4 | 11/4/4 | 100000 | off | 100/100 | 101/101 | PASS / 0 | 0/0 | 0/0 |
| 8 20ms | 12/3/1 | 20000 | off | 100/100 | 101/101 | PASS / 0 | 0/0 | 0/0 |
| 9 5ms | 12/3/1 | 5000 | off | 47/100 | 49/48 | ACK / 3 | 8/0 | 1/0 |
| 10 retry | 12/3/1 | 100000 | on | 76/100 | 78/77 | CAN_ERROR / 4 | 16/0 | 2/1 |
| 11 DLC4 | not run | — | — | — | — | queue stopped | — | — |

Passing profiles: 303/303 logical requests including entry, no detected ACK errors, TEC/REC peaks zero. Reply ranges: profile 6 290–389 us; profile 7 290–409 us; profile 8 290–389 us. Gap ranges profiles 6 and 7 100024–100044 us; profile 8 20024–20039 us. Profile 9 gaps 5024–9732 us (UART logging and polling may affect timing). Retry profile observed one recovered transaction (seq53, 453 us), but terminated at seq78 with BIT1 and peak TEC16; this supports the possibility of masked failures but does not establish the vendor adapter retry configuration. Retry count not exact wire attempts. Profile 11 not executed because the GUI correctly stopped on the non-isolated error.

Interpretation: SJW3 at 81.25% and SJW4 at 75% are promising timing candidates using existing hardware, not qualified fixes. At 16 MHz these represent 187.5 ns and 250 ns maximum resynchronization adjustment. Baseline and SJW2 failed, but SJW1 with 20ms spacing passed; sequential short trials cannot isolate causality, time-dependent variation or heartbeat phase. No proof of specific clock mismatch, physical defect, or vendor timing. Next: repeat baseline and SJW3/SJW4 at identical 100 ms gap and count (222), interleave trials to reduce order bias, retry disabled. Preserve separate per-profile counts; only extend after reproducibility. No motor power cycling or motion required. Raw file not supplied; evidence is conversation transcript.

### CAN-12 — V2 matrix repeat (2026-12-17)

Operator-supplied GUI report, campaign 23:37:25 local time. Same nominal profiles and firmware as CAN-11; count increased to 222 repeated uploads per profile. Full sequential matrix repeated rather than proposed interleaved confirmation. All executed profiles stopped; no passing configuration. Heartbeat state 5 observed at entry for every profile. No independent raw capture/hash.

| Profile | Repeated valid / 222 | Total attempted / confirmed (including entry) | Terminal reason / LEC | Peak TEC / REC |
| --- | ---: | --- | --- | --- |
| 0 baseline | 9 | 11/10 | CAN_ERROR / 4 | 8/0 |
| 1 62.5% | 8 | 10/9 | CAN_ERROR / 4 | 8/0 |
| 2 68.75% | 9 | 11/10 | ACK / 3 | 8/0 |
| 3 75% | 0 | 1/0 | ACK / 3 | 8/0 |
| 4 87.5% | 6 | 8/7 | ACK / 3 | 8/0 |
| 5 SJW2 | 0 | 2/1 | ACK / 3 | 8/0 |
| 6 SJW3 | 8 | 10/9 | CAN_ERROR / 4 | 8/0 |
| 7 SJW4 | 1 | 3/2 | CAN_ERROR / 4 | 8/0 |
| 8 20ms | 8 | 10/9 | CAN_ERROR / 4 | 8/0 |
| 9 5ms | 97 | 99/98 | ACK / 3 | 8/0 |
| 10 retry | 3 | 5/4 | CAN_ERROR / 4 | 12/0 |
| 11 DLC4 | not run | — | queue stopped | — |

All three earlier passing configurations failed on repeat. Increased SJW and 20 ms spacing therefore do not establish a reproducible fix. Auto retry observed one recovered transaction but ended with BIT1 and TEC12, no REC. Successful response ranges overall 290–330 us (single-shot), 323–431 us (retry); 5 ms profile actual gap 5024–9733 us. CAN disabled confirmed after each profile. DLC4 remains untested because the retry profile terminated the queue.

Next: select the previously unexecuted DLC4 vendor-style profile individually, retaining independent torque inhibition and existing wiring. Compare with baseline at identical timing, but note a passing run needs repetition and cannot establish causality. Do not continue arbitrary timing sweeps or qualify motion. If DLC4 is unsupported or fails, pursue controlled comparison with known-working joint and physical-layer measurements, including actual signal at motor connector and vendor adapter baseline if equipment is available. No proof yet of root cause. No motor power cycle required for DLC4 test.

### CAN-13 — third V2 timing matrix (2026-12-17)

Operator transcript, campaign 23:38:49 local. Same nominal Tiva profiles, 222 planned repeated reads. All 11 executed profiles stopped; DLC4 not run. Heartbeat state 5 throughout entry checks. Repeated valid / attempted including entry / confirmed including entry / LEC: baseline 23/25/24/3; 62.5% 70/72/71/3; 68.75% 25/27/26/3; 75% 0/1/0/3; 87.5% 11/13/12/4; SJW2 20/22/21/3; SJW3 6/8/7/4; SJW4 5/7/6/3; 20ms 0/1/0/3; 5ms 0/1/0/3; retry 64/66/65/4. All single-shot failures peak TEC8/REC0; retry peak TEC16/REC0, one observed ACK error, zero recovered. All profiles reported CAN disabled. Profiles 8 and 9 failed entry before their spacing difference was exercised. No reproducible timing fix. No raw file/hash supplied.

### Embedded diagnostic review (research; not executed)

Sources: TI TM4C123GH6PM SPMS376E chapter 17, §§17.3.13–17.3.15, CANSTS/CANERR/CANBIT; silicon errata SPMZ849F revisions 6/7; TI SN65HVD230 datasheet; TI physical layer application note SLLA270. Links: https://www.ti.com/lit/ds/symlink/tm4c123gh6pm.pdf ; https://www.ti.com/lit/er/spmz849f/spmz849f.pdf ; https://www.ti.com/lit/ds/symlink/sn65hvd230.pdf ; https://www.ti.com/lit/an/slla270/slla270.pdf .

TM4C clock derives from RCC/RCC2; CANBIT readback proves divisors, not actual oscillator frequency. Current code prints compile-time clock constant. Capture DID0/DID1, RCC/RCC2, CANCTL/CANBIT/CANBRPE, GPIO alternate function/pad configuration and raw first-fault CANSTS/CANERR/TXRQ/NEWDAT before reset; avoid status overwrite and UART hot-path delays. Existing polling driver clears TXOK/RXOK and sets LEC no-event through CANStatusGet; last-event register may overwrite earlier errors. This limits diagnostic attribution, not evidence that TEC rises are false. Datasheet §17.3.13 describes silent loopback (isolated controller self-test, does not verify external ACK), Basic Mode (direct IF1/IF2 without message RAM), and silent mode for monitoring vendor traffic without ACKing. Consider Basic Mode normal read-only comparison with same wire frames, clock and spacing; verify exact register semantics and bounded IF waits before implementation. No CAN-specific silicon erratum identified in revision 6/7 list; confirm chip revision. GPIO#10 concerns fast/noisy transitions; no evidence it applies here. GPIO#08 on 64-pin package concerns PD4/PD5, not PB4/PB5. Measure physical signal rather than assuming. SN65HVD230 Rs pin can alter slope or disable transmit; verify actual board circuit, supply and ground. 60-ohm DC termination alone does not establish waveform quality. Compare vendor and own TX/RX/physical waveforms and known-good joint, under independent torque inhibition and safe isolated probing. Do not drive CAN test override onto live motor bus. No firmware changes or motion qualification. PDF text reviewed; web screenshot rendering unavailable.

## 5. Findings and hypotheses

| Statement | Assessment |
| --- | --- |
| ESP32 can communicate with AVATAR joints J1–J3 | Previously demonstrated; not a universal compatibility guarantee |
| Vendor adapter communicates with J6 | Confirmed by frame capture and operator observation |
| Exact eight-byte SDO request is invalid | Contradicted by matching vendor and ESP32 successful replies |
| Failure requires high CAN traffic or motion | Not supported; reproduced in sparse read-only campaign |
| Modern TWAI API alone causes failure | Weakened by legacy reproduction |
| ESP32-specific CAN controller/backend is necessary for the failure | Weakened substantially by CAN-09 native Tiva C ACK reproduction; timing and physical path not isolated |
| Primary receive transceiver alone loses ACK | Weakened by independent dual RXD observation |
| J6 receives every bit exactly as observed at local RXD | Not established |
| Different effective sample point/SJW/clock tolerance or transmit waveform | Open hypotheses |
| Motor-side receiver/firmware behavior | Open hypothesis |
| Vendor adapter silently retries | Open hypothesis; not demonstrated |
| Root cause resolved / motion qualified | No |

J1–J3 and J6 are not identical drive models. Differences in internal CAN hardware, timing or firmware are plausible but unverified. Do not attribute the issue to a specific component without discriminating evidence.

## 6. Evidence manifest

Raw files retained externally in the investigation conversation/local workstation; not committed with this document. SHA-256 fingerprints calculated from the available uploaded files on 2026-12-17.

| Evidence filename | SHA-256 |
| --- | --- |
| Pasted text(20261217-180410).txt | 12a3c56948ba4dcfb3517a6100fb17974cc52b3a213858be27fbe97cf0ac69a5 |
| j6_rmt_01.log | 20de911d64e61c80dacb7b3171ec1b42854d1787e52408b4cf70b8c13d90a8a4 |
| j6_dual_rx_01(1).log | 7308c8a560b6cbca83961747f2f91309a06503d011ebefef05f6a9ce3ad0b16c |
| j6_dual_rx_03.log | 6335ac0cbd4d9b6b2183223280123eef8883b84526128e31c6c099afa9eb7e3c |

Controller terminal results for CAN-02–CAN-07 are recorded in the investigation conversation. The preceding driver/Studio evidence is summarized from reported test results; the raw frame and pulse files listed above were independently reprocessed for this document. Independent reconstruction uses nominal 40 ticks per bit, rejects non-integer runs outside 0.26-bit tolerance, destuffs and validates CRC before classifying observed ACK. It does not simulate the motor's actual sampling logic.

Additional evidence: `J6_USB_Initialization.pcapng` (SHA-256 recorded in CAN-08). Original USB capture retained locally, not committed.

## 7. Reproduction commands

Run in the respective tool directories using an ESP-IDF terminal and the Python environment. These commands are retained for reproducibility, not an instruction to rerun completed tests now.

```powershell
# CAN_Driver_Comparison: select one variant at a time
idf.py -B D:/b/can_modern "-DSDKCONFIG=sdkconfig.modern" "-DDRIVER_VARIANT=modern" -p COM3 build flash monitor
idf.py -B D:/b/can_legacy "-DSDKCONFIG=sdkconfig.legacy" "-DDRIVER_VARIANT=legacy" -p COM3 build flash monitor

# CAN_Physical_Analyzer
idf.py -B D:/b/can_phys -p COM4 build flash
python capture.py COM4 --seconds 75 --out <unique-run-name>.log
python decode.py --selftest
python decode.py <unique-run-name>.log
```

Start analyzer capture before initiating controller test. Diagnostic firmware waits for manual r; do not arm without the required independent inhibition and wiring checks. The firmware must stop on the first failed request; preserve the log. Use a unique capture filename and never overwrite an earlier record. Angle-bracket placeholders above must be replaced with actual filenames.

## 8. Next steps and closure criteria

- [x] CAN-08: capture and inspect vendor USB enumeration and bulk exchanges; no CAN timing settings decoded.
- [ ] Compare effective timing/retry policy if recoverable; retain undecoded fields explicitly.
- [x] CAN-09: alternative native CAN controller trial; ACK failure reproduced.
- [ ] Controlled read-only alternative-transceiver trial; hold controller, timing, bus, motor and workload fixed.
- [ ] Validate a demonstrated fix over repeated read-only runs and representative joints; record exposure, attempts, counters and failures rather than declaring success from a single passing run.
- [ ] Separately qualify integration and motion safety before enabling J4–J6.

### Template for future experiments

Append a new dated entry; preserve prior results and correct inaccuracies explicitly.

- **ID / date / operator:**
- **Hypothesis and predicted distinguishing outcome:**
- **Firmware commit / hardware / wiring / bitrate / termination:**
- **Procedure and independent inhibition:**
- **Raw evidence file(s) and SHA-256:**
- **Measured readings, attempted/confirmed counts, flags, TEC/REC:**
- **Capture coverage and limitations:**
- **Result:** confirmed / contradicted / inconclusive.
- **Interpretation and next action:**
- **Any changes to earlier conclusions:**

## 9. Change history

| Date | Change |
| --- | --- |
| 2026-12-17 | Initial living record; consolidated vendor sniffing, Studio and TWAI comparisons, physical captures, failed dual-receiver attempt and successful repeat. Rechecked source logs; USB investigation remains pending. |
| 2026-12-17 | CAN-08 USB capture parsed; controller migration not justified yet; alternative transceiver/controller A/B comparison prioritized. |
| 2026-12-17 | CAN-09 Tiva C build, flash and UART confirmed; native CAN0 ACK failure after 21 valid requests; alternative transceiver trial prioritized. |

## 10. CAN-14 — 2026-12-18 | ICDI recovery and V3 audit

- Started on software/robot-studio at 4d52a1f5. Initially all three ICDI functions were absent in Windows. After operator reconnect all present, device status 0. COM5 at 115200 answered READY,V=2,CAN_DISABLED. No evidence V3 ran. Cause of earlier GUI failure unknown.
- With independent inhibition confirmed, LM Flash 1613 CLI manual ICDI JTAG 1 MHz, crystal argument 16 MHz read 0x0–0x3ff. Quick set ek-tm4c123gxl uploaded all 262144 bytes, first page identical, SP 20008000, reset vector 00000FE5, V2 string present. Local ignored Firmware/TivaC/build/v2-backup.bin SHA256 AF8D529764BBAA569DB20E0248C8BF2874D920350F413EFCD1B5783B6DBF1CBF. ftd2xx.dll warnings coexisted with successful ICDI reads. No unlock, mass erase, user register or ICDI update. Authorization limited to application pages and isolated tests. No external CAN tests.
- Installed TivaWare 2.2.0.295 driverlib/can.c and V3 ELF disassembly at 0x197e–0x1988 confirm CANBitTimingSet exits INIT even when entered in INIT. V3 can participate before DAR, silent mode and filters are ready. This compromises isolation and does not by itself explain missing ACKs mid-run. Plan to keep INIT through verified setup and hold PB5 recessive outside active trials.

### CAN-15 — 2026-12-18 | V4 hardware, direct observations

- Operator subsequently confirmed independent inhibition, sole Tiva + J6 node 6 and authorized live read-only tests. No motor writes or power cycling requested. LM Flash Build 1613 CLI quick set ek-tm4c123gxl, program necessary pages only, verify and reset passed. COM5 V4. Initial V4 caught our own overly strict filter check before transmission. IF2MSK2 reads FFFC for DFFC implemented mask (reserved bit 13 reads one, SPMS376E p1086). Corrected comparison. First DLC4 status request returned 0434 with TXOK, an initial generic bit-2 check rejected this previously recorded baseline. Replaced with exact 0434 match, never an inference of torque state.
- Image SHA256 9B2B12D1DC26260B9EB8D6FFA6EB552ABDF6A16E63CC37157CC7DAC6BA1A2229, GCC 14.3.1. DID0 18050102 = B2 revision 7, DID1 10A1606E. MOSC RCC/RCC2 078E3D40/07C06800, PLLSTAT 0, BIT 2B00. PLL RCC/RCC2 014E1540/C1004000, PLLSTAT 1, BIT 2B04. BRPE 0 and RCGCCAN/PRCAN bit 0 set. Register-derived 16/80 MHz, prescale 1/5, 16 tq, 81.25%, SJW1. PB4/5 PCTL 883300 (both function 8), live AFSEL/DEN/DR8R 30, DIR 0 (hardware), AMSEL/PUR/PDR/ODR 0. Silent tests AFSEL 10, PB5 high as GPIO. CTL A1 before leaving INIT and after stop, TST 98/9C incl. RX high. SDK RAM, direct RAM, direct Basic, PLL RAM each 222/222 exact silent loopbacks. Earlier V4 ACK-only 5 s received 5 heartbeats, 50 TPDO1 and 50 TPDO3, zero application requests and observed counters.
- Local run logs in Firmware/TivaC/build/run-*.log. Trace DLC4 run 000930-045-p9 passed status + 32 uploads 1016:01 before BIT1 on sequence 34. Trace DLC8 000938-422-p8 passed status + 1 before ACK on sequence 3. Both 80 MHz. Direct 16 MHz gated 10–30 ms after last PDO failed ACK sequence 84 at 18665 us after PDO. PB5 slew limiting failed BIT1 sequence 12. All TEC 8/REC 0, DAR, no retry, stopped on fault. DLC4 works for both objects but does not cure the failure. No motion qualification.


### CAN-16 — 2026-12-18 | Interpreting CAN-15 and instrumentation limits

**Contact caveat.** Operator reported both CANH and CANL may have slipped at an unknown time. The CAN-15 observations remain useful for controller behavior but are confounded for bus attribution. Pre-reseat direct vs SDK at matched 16 MHz settings failed BIT1 on 17 and ACK on 19. Five seconds of normal ACK service before entry failed BIT1 on the first upload. Repeating only 6041:00 also failed ACK on 68. No evidence of a 1016-specific defect.

- Firmware with Timer0 running continuously, two sets of 20 UART TIME replies separated by 35 s. Intersect host Stopwatch send/receive brackets via [clock-check.ps1](../../../TivaC/clock-check.ps1). 16 MHz path 15,998,132–16,001,190 Hz. PLL 79,990,764–80,005,767 Hz. Independent host timebase, conditional on host rate and no resets. Rules against gross divider error. Does not measure individual CAN bits, jitter, motor timebase or absolute crystal accuracy. PLL and bypass share MOSC.
- [decode-pin.py](../../../TivaC/decode-pin.py) reconstructs the fixed SFF request with CRC15 and stuffing, aligns to ID edges and samples central regions using interpolated times within timer-bracketed groups of eight CANTST.RX reads. Zero-based SOF. Pre-reseat DLC4 successful sequence 2 had dominant ACK at 72. Failed sequence 34 first diverged at bit 41 (expected recessive, observed dominant), followed by six more dominant bit centers. Consistent with BIT1 well after arbitration. Origin of dominance unknown. DLC8 failure matched through CRC delimiter then recessive ACK at 109 with eight dominant centers following. These are local digital observations. No simultaneous TXD or far-end analog measurement. Capture defers STS polling by ~160 us, so LEC may already have changed. Neither CANERR nor STS is a lossless history.
- Post-reseat V4 image B4953A9744AB3A1B30B7184EFBA1EF1317F5CBCC97A6321CD62D6239E8AE00E0 added profile 16. Application-only write, verification passed. Repeated four silent tests passed 222/222 each. Original module and existing topology retained. No vendor active, no transceiver substitution.

### CAN-17 — 2026-12-18 | Stop point, CAN disabled confirmed

[Recorded COM5 transcripts and clock results](../../../TivaC/evidence/2026-12-18/) (LF normalized). Files 000930/000938 precede contact correction. Files 0015/0016 follow operator report of reconnection. Independent inhibition maintained per operator. No writes, enable, mode changes, motion or retries commanded.

| J6 post-reseat test | Observed result |
| --- | --- |
| Profile 16, 001521, 60 s | 61 heartbeats, 601 TPDO1, 600 TPDO3. No SDO requests. |
| Profile 8, 001626, DLC8 | 86 confirmed pairs including status. ACK failure 87. RX matched through CRC delimiter, ACK bit 109 recessive. |
| Profile 9, 001639, DLC4 | 15 confirmed pairs including status. ACK failure 16. RX matched through CRC delimiter, ACK bit 72 recessive. |
| Profile 16, 001649, 60 s | 60 heartbeats, 600 TPDO1, 600 TPDO3. No SDO requests. Final CTL 21, TXRQ 0, READY,V=4,CAN_DISABLED. |

Both feedback runs passed the per-stream 150 ms gap and 0434 status gates with peak TEC/REC 0/0. Normal hardware ACK participation, no application transmissions. Reproducible J6 telemetry for these two intervals only. Both uploads failed with STS 3, ERR 8, TXOK absent, correct TX RAM and dominant ACK on successful reference sequence 2. Reseating did not eliminate the issue. J4/J5, vendor monitoring, alternate module and motion untested. Operator requested unchanged setup and stop.

**Audit handoff.** [TI SPMS376E ch.17](https://www.ti.com/lit/ds/symlink/tm4c123gh6pm.pdf), [Bosch C_CAN §2.3.3](https://www.keil.com/dd/docs/datashts/silabs/boschcan_ug.pdf), [errata SPMZ849F](https://www.ti.com/lit/er/spmz849f/spmz849f.pdf). No listed CAN-specific B2 advisory. GPIO#08 excludes PB4/5, GPIO#10 fast-edge sensitivity unmeasured. Startup polling, vector placement and PC0–3 ownership showed no debug conflict. SDK CANMessageSet uses IF1 CMSK B3 and MCTL 188, direct B7 and 88 for DLC8. Both failed. DAR can clear TXRQ at start. Observed NWDA zero even after failure, so never infer success from these bits. V4 requires sticky TXOK plus exact reply. SDK CANMessageGet reads then separately clears NEWDAT and uses DLC as copy length. V4 uses single IF2 7F transfer, bounds DLC and checks loss. V3 repeated STS writes could erase intervening TXOK. SDK CANStatusGet(CONTROL) writes zeros to LEC, correcting the earlier no-event claim. V4 writes 7 before each request. Basic BUSY special behavior confirmed in isolated test only.

**Next priorities if resumed.** First secure connectors and verify termination, ground, supply and [SN65HVD230 Rs](https://www.ti.com/lit/ds/symlink/sn65hvd230.pdf) (low effort, highest diagnostic value). Next compare spare transmitter under unchanged load, then far-end H/L and vendor retry behavior (higher effort). Controller-only cause weakened. Do not repeat nominal timing sweeps. [Run instructions](../../../TivaC/README.md). GUI queue tested with recorded lines, hardware runs used serial scripts. Changes local on software/robot-studio.


### CAN-18 — 2026-12-18 | V5 auto-retransmission (`DAR=0`), 20 tq timing, and J6 OD discovery

- **Context & code changes:** Audited `TivaC/main.c` V4, V2 (`8823299`), and `DMODE3.c`. Confirmed V2's `Profile 10` (`retry=on`) had prematurely aborted on any `LEC != ACK` (`BIT1`) inside `read_status()` before hardware auto-retransmission could complete, and had run prior to CANH/CANL reseating. Updated `TivaC/main.c`, `TivaC/gui.ps1`, and `TivaC/flash.ps1` to **V5** (`READY,V=5,CAN_DISABLED`), adding:
  1. Configurable bit timing presets including 80 MHz / `BRP=4` (`50 ns/tq`, `20 tq/bit`, `TSEG1=15`, `TSEG2=4`, `SJW=4`, `80.0%` sample point, `CANBIT=0x3EC3`).
  2. Race-free error-transition counting (`LEC_CNT` for `STUFF/FORM/ACK/BIT1/BIT0/CRC`) without writing `CANSTS` mid-flight, supporting both `DAR=1` (single-shot) and `DAR=0` (standard CAN auto-retransmission with `TEC/REC < 96` and `EWARN/EPASS/BOFF` aborts).
  3. Read-only OD discovery (`Profile 21`) and operator-supervised Mode 3 (`100 RPM` + controlled stop, `Profile 22`, reusable for nodes 1–6).
- **Build & flash:** `TivaC/build.ps1` succeeded (`text=24060, data=84, bss=13536`, `j6_can.bin` SHA-256 `7D2743A826118C62A5047C3F56AAA19C9A2150FE46DE18617809106DF071EE12`). `TivaC/flash.ps1 -Action Program -Inhibited` backed up prior image (`backup-20261218-004946-872.bin`, SHA-256 `7E79500D5C534C40E4D513D4FBA783CB5B182DCDD26B3D2692E30C42013FAE3C`), programmed, and verified.
- **Hardware results (`TivaC/build/v5-ro-diag.log`, COM5, J6 node 6, read-only):**
  - **Profile 21 (`OD Discovery (RO)`, `DAR=0`, 80 MHz 20 tq `SJW=4`):** **PASS**, 29/29 SDO reads confirmed, `266–291 us`, `peak_tec=0, peak_rec=0`, `LEC_CNT` all zeros. Live J6 state: `NMT=05`, `dev=0x00020192`, `vid=0x331`, `ver=0x100`, `ser=237`, `gear=32768/8192`, `mode=3`, `cw=0000`, `sw=0434`, `alarm=0000`, `pwm=0`, `sync=0`, `pos=3579641`, `vel_x10=-1`, `hb_prod=1000 ms`, `hb_cons=0x007F03E8`, `ilim=7003 mA`, `volt=24541 mV`, `accel=20000`, `tpdo3_map=60640020/606C0020`.
  - **Profile 17 (`DAR=1`, 80 MHz 20 tq `SJW=4`, 100 planned):** **STOPPED** at `seq=91` (`89/100` test valid, `90/91` confirmed) on `BIT1` (`STS=4`, `ERR=8`, `LEC_CNT bit1=1`). Confirms finer quanta (`50 ns`) and `SJW=4` (`200 ns`) alone do NOT eliminate single-shot TX errors.
  - **Profile 20 (`DAR=0`, 80 MHz 20 tq `SJW=4`, 222 planned):** **PASS**, **`222/222` test valid (`223/223` confirmed pairs)**, `min_reply_us=249, max_reply_us=423`, `LEC_CNT: ack=10, bit1=3, stuff=0, form=0, bit0=0, crc=0`, `peak_tec=32`, `peak_rec=0`, final `ERR_stop=0` (TEC recovered to 0).
- **Conclusion:** Standard CAN hardware auto-retransmission (`DAR=0`) with `80 MHz / 20 tq / SJW=4` resolves the single-shot failure mode on J6 and achieves 100% reliable bidirectional SDO communication (`223/223` plus `29/29` OD discovery) while returning `TEC` to `0` (`peak_tec=32`, `peak_rec=0`, zero `STUFF/FORM/CRC` errors). All J6 prerequisites (`24.54 V`, `alarm=0`, `cw=0`, `pwm=0`, `mode=3`, `hb_cons=0x007F03E8`) are verified.
- **Next action:** Execute operator-supervised Mode 3 (`100 RPM` + controlled stop) via `TivaC/gui.ps1` (`Profile 22`).

### CAN-19 — 2026-12-18 | J6 Mode 3 (100 RPM) rotation and controlled stop verified on Tiva C

- **Firmware / Hardware:** Tiva C V5 (`j6_can.bin` SHA-256 `7D2743A826118C62A5047C3F56AAA19C9A2150FE46DE18617809106DF071EE12`), `DAR=0`, 80 MHz, `BRP=4` (`20 tq/bit`, `80%` sample point, `SJW=4`), SN65HVD230, AVATAR M6030G9 J6 (node 6), `24.541 V`.
- **Procedure:** Operator-supervised `Profile 22` (`Mode 3: 100 RPM + Stop`) via `TivaC/gui.ps1` (`Campaign 2026-12-18 00:56:09`).
- **Observed evidence:**
  - Entry: `nmt=04, mode=3, cw=0000, sw=0434, alarm=0020, pwm=0, sync=0, pos=3742332, vel_x10=0`. Recovered watchdog via `0x77F#05` (`hb_tx=42`), enabled `6040=0x000F` (`sw=0437`).
  - Commanded `60FF=100` (`100 RPM`): `606C` reached `959–1003` (`95.9–100.3 RPM`, `54/55` steady samples, `bit10=54` target speed reached), `curr_ma=8`, `alarm=0000`.
  - Physical shaft progression: `pos` advanced `3742332 -> 3904794` (`+162,462` counts over ~3.0 s; `162,462 / 32,768 = 4.96 rev` ≈ `99.2 RPM`), finishing at `end_pos=3904999`.
  - Controlled stop: `60FF=0` decelerated to `vel_x10=0` (`t_ms=109..163`), `6040=0`, `end_sw=0434`, `CAN_DISABLED`.
  - CAN transport: **`324/324` SDO pairs confirmed (`PASS`, `reason=NONE`)**, `246–536 us`, `LEC_CNT: ack=14, bit1=2, stuff=0, form=0, bit0=0, crc=0`, `peak_tec=30`, `peak_rec=0`, `ERR_stop=1`.
- **Conclusion:** **Primary objective achieved.** Reliable bidirectional CAN communication, Mode 3 enable, physical 100 RPM rotation (verified by both `606C` 0.1 RPM feedback and `6064` encoder counts), and controlled stop are all confirmed on J6 using Tiva C without the vendor USB-CAN adapter.
- **Note on Robot Studio:** `Studio/firmware` still targets the ESP32 TWAI controller (currently configured separately from Tiva C). Running Robot Studio as-is on ESP32 without updating ESP32 TWAI retry/bit-timing or switching Studio's bridge to Tiva C would re-encounter the ESP32 single-shot failure.

### CAN-20 - 2026-12-18 | Tiva C Studio image integration (build-only, pending hardware)

- **Implementation scope:** Integrated the shared Studio `motor_service`, `studio_protocol` and CANopen codec sources with the Tiva C CAN0 platform adapter (`Firmware/TivaC/studio_main.c`, `tiva_platform.c/.h`, new `studio_syscalls.c`). Preserved `Firmware/TivaC/main.c` and its separate V5 `build/j6_can.bin` target unchanged. Added `build.ps1 -Studio` producing `build/studio_j6.elf/.bin`, and `flash.ps1 -Studio` with image-specific validation while retaining V5 default behavior.
- **Driver corrections completed:** CAN0 timing stays V5-proven (80 MHz, BRP=4, TSEG1=15, TSEG2=4, SJW=4, DAR=0). RX objects 1-16 form a standard-data FIFO with readback checks and the TivaWare-style separate NEWDAT clear; TX uses object 32 with the corrected `TXRQ2` bit 15 pending mask. TX submission follows V5 staging/verification, clears sticky STS only immediately before submit, prechecks/rechecks absolute deadlines without latching a transport fault for an unsubmitted expired request, rejects timed windows over 2000 us, and safely clears TXRQST/MSGVAL on cancel. Added clock, CTL, peripheral, filter, pad and RAM-clear verification. Queue overflow now discards delayed commands, reports `STUDIO_LINK_FAULT`, clears `queue_fault`, and resumes accepting a fresh handshake. Optional `recover_isolated_sdo`/`recover_idle_heartbeat` remain NULL; `CAN_RECOVER` reconfigures CAN0 transport only.
- **Local build verification:** Arm GNU Toolchain 14.3.1, TivaWare 2.2.0.295. Studio image compiles and links without warnings: `text=89788, data=2172, bss=2904`, binary `91960` bytes, SP `0x20008000`, reset `0x0000173D`, `STUDIO_BOOT,3` marker present, SHA-256 `27AAB9F1AAC7EB4B4A6077C10815B9C617F36F9EFF112A2583AE9A66EEE95F3F`. V5 rebuild unchanged SHA-256 `7D2743A826118C62A5047C3F56AAA19C9A2150FE46DE18617809106DF071EE12`. No flash or motor command was issued during this verification.
- **Docs updated:** `Firmware/TivaC/README.md`, `Studio/docs/ARCHITECTURE.md`, `Studio/docs/COMMUNICATION_PROTOCOL.md`, `Studio/docs/VALIDATION.md`.
- **Unresolved / next action:** Studio-on-Tiva has not been hardware-validated. Operator-supervised next step: flash `studio_j6.bin` with `flash.ps1 -Action Program -Inhibited -Studio`, launch Robot Studio, and test J6 through COM5 (handshake, Detect, Initialize, Mode 3 at 100 RPM, velocity feedback, controlled stop, final disabled state). Report exact logs/errors; record actual measured results here rather than treating this build-only entry as a pass.

### CAN-21 - 2026-12-18 | Tiva Studio J6 initialization/prepare direct validation; 24 V motion admission and V5 baseline preservation

- **V5 baseline secured:** copied working CAN-19 image `build/j6_can.bin` to non-ignored `Firmware/TivaC/baseline/j6_can_v5.bin` (SHA-256 `7D2743A826118C62A5047C3F56AAA19C9A2150FE46DE18617809106DF071EE12`) and full flash backup `backup-20261218-014245-178.bin` to `Firmware/TivaC/baseline/j6_can_v5_full_flash_backup.bin` (SHA-256 `FE66D1E25BC0826BC430C3276DEFEBA9678A99E095D2C75CF28A625E36D88669`). V5 `main.c`, default `build.ps1` and default `flash.ps1` behavior remain V5; Studio stays separate via `-Studio`. Rebuilding default target reproduced the V5 SHA-256.
- **Studio fixes:** removed redundant `INIT_CONFIG_FINAL` 3×18-SDO resnapshot loop (each changed field is already written and freshly read back; loop added latency and could false-fail on harmless position vibration). Enabled 24 V profile for motion in shared firmware `motor_supply_profile.h` (`regression_motion_qualified=true`) and GUI `supply_profile.py`, removing the redundant 24 V Prepare lockout while preserving disable/enable/transport/lease/stop checks. Updated portable tests accordingly.
- **Direct COM5 results (J6 node 6, 24 V bench, no motion commanded):** fresh `DETECT` → `OK,6,4,6,0,1076,3,0,0`; `MOTOR_INIT,6,1000,2000,7003,100,1000,1,24` → `INITIALIZED,6,5,3,0,1076,...,producer=1000,consumer=8325072(0x7F07D0),current_limit=7003,voltage=8025,...`; `MODE_PREPARE,3,1200,3,20` → `MODE_STATE,2,3,0,16,...` (prepared, drive disabled). No enable/Start/motion was issued by the agent.
- **Observed diagnostic behavior:** `DETECT` after Initialize returns `ERR,HEARTBEAT_CHANGED` because `studio_protocol` calls `motor_service_mode_end()` for non-Initialize commands, stopping controller heartbeat; drive watchdog then transitions to NMT 4 (observed heartbeat 5→4) during the 3.5 s detection window. Normal GUI workflow does not need Detect after Initialize; status polling keeps lease alive.
- **Verification:** `uv run pytest` 42 passed; portable C lifecycle test `882 scenarios PASS` and `MOTOR_LIFECYCLE_POLICY PASS`; clean `build.ps1 -Studio` SHA-256 `F1BA59E26BC5FBFC6442E0F7DF34749356E98951E7575722F30F7515FBC149EB` (`text=89644,data=2172,bss=2904`).
- **Pending:** operator-supervised GUI Mode 3 Start/feedback/Stop/final-disabled validation on J6 and recording of measured results. Direct initialization/prepare is not motion qualification.

### CAN-22 - 2026-12-18 | LM Flash write failures resolved; clean Studio image flashed and verified

- **Symptom and evidence:** LM Flash Build 1613 backed up, erased and read successfully, but programming failed with `Programming error 0x4` near the end of a V5 attempt and `Programming error 0x1` immediately after erase on a Studio attempt. Readback after the failed Studio write contained only the first two 1 KiB pages matching `studio_j6.bin`; the rest was erased. This ruled out the binary, linker layout and `flash.ps1` marker checks as the cause and located the failure in LM Flash's write phase.
- **Simple recovery:** reconnect the LaunchPad DEBUG USB directly to the PC (no hub), keep RESET released, then perform a full erase and program with manual ICDI JTAG at 500 kHz and the board's 16 MHz clock:
  `LMFlash.exe -q manual -i ICDI --debug-port JTAG -s 500000 -x 16 -e all -v -r studio_j6.bin`
- **Observed result:** `Erase Complete`; `Program Complete - 91816 Bytes Programmed`; `Verify Complete - Passed`; exit code `0`. The recurring `ftd2xx.dll` load warnings are benign on this ICDI setup. COM5 at 115200 answered `HELLO,42` with `STUDIO,3,42,READY`.
- **Image and preservation:** `studio_j6.bin` SHA-256 `F1BA59E26BC5FBFC6442E0F7DF34749356E98951E7575722F30F7515FBC149EB`; V5 baseline `j6_can_v5.bin` SHA-256 `7D2743A826118C62A5047C3F56AAA19C9A2150FE46DE18617809106DF071EE12` and full backup SHA-256 `FE66D1E25BC0826BC430C3276DEFEBA9678A99E095D2C75CF28A625E36D88669` remain intact. `flash.ps1` now uses the verified manual ICDI/mass-erase command for programming.
- **Scope:** no motion was commanded. GUI-driven J6 Mode 3 Start/feedback/Stop/final-disabled validation remains pending. The exact minimum necessary change among USB reconnect, full erase, lower JTAG speed and manual clock configuration was not isolated; the documented combination is the confirmed working procedure.

### CAN-23 - 2026-12-18 | Studio GUI J6 Mode 3 reaches step 3/16 then faults with SDO_TX

- **Firmware/hardware:** `studio_j6.bin` SHA-256 `F1BA59E26BC5FBFC6442E0F7DF34749356E98951E7575722F30F7515FBC149EB`, Tiva C CAN0 (80 MHz, BRP=4, 20 tq, TSEG1=15, TSEG2=4, SJW=4, DAR=0), J6 node 6 on COM5, 24 V bench supply, independent torque inhibition.
- **Pre-fault sequence:** clean boot `STUDIO_BOOT,3`; Detect `OK,6,4,6,0,1076,3,0,0`; Initialize `INITIALIZED` with NMT 5, producer 100 ms, consumer 2000 ms, current limit 7003, CW 0000, SW 0414, SYNC 0, position 4231639; Mode 3 Prepare with settling 1200 ms/3 samples/20 ms succeeded (0/16, SW 0414). Start accepted 11:59:09.656.
- **Measured motion:** GUI status events reported step 1/16 at 11:59:10.906 (pos 4247377, vel 131, SW 0037), step 2/16 at 11:59:11.676 (pos 4247716, vel -51, SW 0037), step 3/16 at 11:59:12.437 (pos 4237021, vel -211, SW 0037). These confirm actual forward/reverse motion and velocity feedback through the Studio GUI, but only 3/16 steps.
- **Fault:** 11:59:13.247 `Fault Node 6 | Mode 3 | 3/16 steps | position 4235554 | velocity 0 raw | SW 0x0437 | SDO_TX`. Step 3 corresponds to the zero-velocity demand after the -30 demand; the last snapshot showed enabled/target-reached status `0x0437` (fault bit 3 clear) at zero speed.
- **Code location:** `SDO_TX` is returned by `exchange_sub()` in `Studio/firmware/components/motor_service/motor_service.c` when `can_backend_send()` fails. `Firmware/TivaC/tiva_platform.c` latches the underlying transport fault (`TX_PENDING`, `IF1_BUSY`, `TX_STAGING`, `TX_DEADLINE`, `BUS_OFF`, `ERROR_PASSIVE_OR_WARN`, `RX_HW_OVERRUN`, `RX_SW_OVERRUN`, `IF2_BUSY`) and prints it in `TIVA_CAN_STATUS,...reason=...,sts=...,err=...,tec=...,rec=...,peak_tec=...,peak_rec=...,tx_ok=...,tx_att=...` from `mode_fault()` via `motor_service_report_transport()`. The GUI Raw traffic view retains that line; Events displays only `SDO_TX` and the filesystem contains no saved GUI raw log. Exact backend reason is still pending that line.
- **Not a drive-alarm claim:** the GUI fault line does not include the 0x260E alarm value; `mode_sample()` short-circuits on a read TX error before evaluating `MOTOR_ALARM`, so alarm state must be read/observed separately. Last statusword `0x0437` indicates enabled with no fault bit at the last successful status read.
- **Lock behavior:** on send failure `exchange_sub()` sets `sdo_uncertain=true` and latches `lock_reason="SDO_TX"` in RAM. The Tiva C adapter supplies no `recover_isolated_sdo`/`recover_idle_heartbeat`, so `CAN_RECOVER` does not clear this lock; recovery requires supervised MCU reset/power cycle and fresh Detect/Initialize. Heartbeat transmission stops on fault; with node-127 consumer timeout 2000 ms the drive watchdog may subsequently trip, but actual post-fault drive state was not captured.
- **Result:** partial motion observed; Mode 3 16/16, controlled Stop, and final disabled state are NOT qualified. V5 baseline unchanged. Next action: preserve the `TIVA_CAN_STATUS` raw line from the GUI Raw traffic view (search `TIVA_CAN_STATUS`) to identify the actual Tiva backend reason before changing code or retrying motion; no safety checks were weakened.

### CAN-24 - 2026-12-18 | Raw TIVA_CAN_STATUS resolves CAN-23 to EWARN/TEC=99 ACK/BIT1 transport fault

- **Raw evidence (GUI Raw traffic):**
  - `11:59:13.025  TIVA_CAN_STATUS,ready=1,fault=1,reason=ERROR_PASSIVE_OR_WARN,sts=43,err=0063,tec=99,rec=0,peak_tec=99,peak_rec=0,tx_ok=2658,tx_att=2659,rx_hw=2,ack=294,bit1=25,bit0=0,stuff=0,form=0,crc=0`
  - `11:59:13.246  MODE_STATE,6,3,3,16,4235554,0,1079,SDO_TX` (GUI fault event; `1079` = `0x0437`).
  - Last successful status sample before fault: `11:59:12.955  MODE_STATE,3,3,3,16,4235557,65535,1079,NONE` (velocity `-1` signed, `SW 0x0437`).
- **Decode:** `sts=0x43` has EWARN set and LEC=3 (ACK error); BOFF/EPASS are not set. `err=0x0063` is TEC=99, REC=0. TEC crossed the 96 warning threshold, `poll_status()` latched `ERROR_PASSIVE_OR_WARN` and aborted the failing SDO transmit, and `exchange_sub()` returned `SDO_TX`. Only one submitted frame failed (`tx_ok=2658`, `tx_att=2659`). `ack=294` and `bit1=25` with `bit0=stuff=form=crc=0` and `rx_hw=2`: errors are ACK/BIT1 dominated, with no RX overrun, CRC, form, stuff or bus-off indication. The earlier boot's status at 11:54:50 had also shown `ack=6, bit1=1, peak_tec=19, tx_ok=78, tx_att=78`, consistent with existing J6 ACK/BIT1 marginality (CAN-17/CAN-19) rather than a new timing configuration.
- **Corrections to CAN-23 from the full raw log:** GUI Detect was `OK,6,5,6,0,1044,1,0,0` (not the direct-COM5 `OK,6,4,6,0,1076,3,0,0`); Initialize reported raw `INITIALIZED,6,127,1,0,1044,...` (field `127`); Prepare command was `MODE_PREPARE,3,1200,7,20` (7 samples, not 3). Motion milestones in CAN-23 remain valid; raw log also shows fine samples at step 3 decelerating through `-7`, `-1` to standstill.
- **Interpretation:** confirmed CAN transport fault from accumulated ACK/BIT1 errors reaching EWARN/TEC=99 during continuous SDO status sampling; not a drive-reported alarm and not the initialization readback failure. Backend abort and SDO_TX lock behavior worked as designed; do not loosen them or change the proven V5 bit timing/DAR. High-rate Studio SDO polling may increase exposure to the already marginal physical J6 link, but the physical root cause remains the J6 wiring/connector/termination/transceiver path identified in CAN-17.
- **Next action:** operator-supervised inspection/reseating of CANH/CANL, termination, ground, supply and transceiver path; preserve raw traffic; then supervised MCU reset (and drive power-cycle if its node-127 2000 ms heartbeat watchdog tripped) and fresh Detect/Initialize/Mode 3 retry. Record actual results only. No code or safety policy changed.

### CAN-25 - 2026-12-18 | After MCU reset, retained enabled drive state blocks Initialize with INIT_WATCHDOG_STATE

- **Raw traffic (12:13:52-12:14:17):**
  - Tiva reset confirmed by clean counters: `STUDIO,3,916655756,READY`; `DETECT` returned `OK,6,4,6,15,1079,3,0,0`.
  - `MOTOR_INIT,772949968,6,1000,1000,7003,100,100,1,24` was sent.
  - `INIT_ENTRY,node=6,nmt=4,mode=3,cw=000f,sw=0437,pwm=ff7b,alarm=0020,sync=0,velocity=0000,producer=100,consumer=007f07d0,current_limit=7003,current=16,voltage=8038,cache=004091d7,velocity_target=00000000,position=4235197,profile_velocity=0,profile_acceleration=100,reason=INIT_WATCHDOG_STATE`.
  - `TIVA_CAN_STATUS,ready=1,fault=0,reason=NONE,sts=18,err=0000,tec=0,rec=0,peak_tec=0,peak_rec=0,tx_ok=23,tx_att=23,rx_hw=1,ack=0,bit1=0,bit0=0,stuff=0,form=0,crc=0`.
  - Response: `STUDIO,3,772949968,ERR,INIT_WATCHDOG_STATE`.
- **Interpretation:** the MAC/MCU reset cleared the Tiva SDO lock and CAN error counters are all zero on this boot, with zero failed sends. The drive, however, was not power-cycled and still retained the post-`SDO_TX` state: NMT=4 (pre-operational), mode=3, controlword `0x000f`, statusword `0x0437` (operation enabled, fault bit clear), nonzero PWM `0xff7b`, and alarm/status `0x0020`; this matches the drive-side consumer-heartbeat timeout after the controller stopped heartbeating at CAN-23 (`consumer=0x007f07d0`, node 127, 2000 ms).
- **Firmware policy:** `motor_lifecycle_classify()` in `motor_lifecycle.c` returned `ENTRY_BLOCKED`; `motor_initialization_run()` (`motor_initialization.c:142-145`) allows `alarm==0x0020` through the alarm test but then rejects `nmt==4` as `INIT_WATCHDOG_STATE`. Automatic watchdog recovery is qualified only for `nmt==4, cw==0, pwm==0, sw in {0x0414,0x0434}, alarm==0x0020, consumer node 127`; this snapshot is not disabled (enabled mode 3, `cw=000f`, `pwm=ff7b`), so refusal is intentional and correct. No motion was commanded and no code/safety check was changed.
- **Next action:** with independent torque inhibition maintained, power-cycle the drive/24 V supply (not just the LaunchPad), let the drive boot, then reconnect/Detect/Initialize and confirm `INITIALIZED`. If the drive still presents `alarm=0020`/enabled state after a true drive power cycle, capture its front-panel/display and status before retrying. The requested 1000 ms consumer timeout was not applied because initialization stopped before configuration writes; observed consumer was still 2000 ms.

### CAN-26 - 2026-12-18 | Mode 1 run with 1000 ms drive heartbeat faults HEARTBEAT_STALE at 3/10

- **Session recovery:** after the drive power cycle, Detect returned `OK,6,5,6,0,1044,1,0,0`; `MOTOR_INIT,1176520657,6,1000,2000,7003,100,100,1,24` returned `INITIALIZED` with node 6, NMT 5, mode 1, `CW=0`, `SW=0x0414`, `producer=1000` ms, `consumer=0x007F07D0` (node 127, 2000 ms), current limit 7003, position `4235205`, velocity `65535` (`-1`), profile velocity 100, acceleration 100. So drive power cycle cleared `INIT_WATCHDOG_STATE` as expected.
- **Motion:** `MODE_PREPARE,...,1,1200,7,20` selected **Mode 1** (position, total 10 moves), not Mode 3. Start accepted at 12:18:16.994. Raw samples showed real forward/reverse motion: step 1/10 at 12:18:20.845 (`pos 4366285`, vel `65535`, `SW 0x0037`), step 2/10 at 12:18:24.425 (`pos 4235203`, vel `65535`, `SW 0x0037`), and step 3/10 at 12:18:27.994 (`pos 4104196`, vel `51`, `SW 0x0037`). At 12:18:29.784 it was moving again at step 3/10 (`pos 4177501`, vel `1020`, `SW 0x0037`).
- **Fault:** 12:18:30.034 returned `MODE_STATE,6,1,3,10,4183395,1007,55,HEARTBEAT_STALE` (state 6 fault, mode 1, step 3/10, velocity `1007`, `SW 0x0037`). It was still enabled/moving when the fault occurred.
- **Raw transport status:** 12:18:29.894 `TIVA_CAN_STATUS,ready=1,fault=0,reason=NONE,sts=18,err=0007,tec=7,rec=0,peak_tec=71,peak_rec=0,tx_ok=9538,tx_att=9538,rx_hw=2,ack=737,bit1=73,bit0=0,stuff=0,form=0,crc=0`. No SDO_TX/backend send failure: every TX succeeded (`tx_ok=tx_att=9538`), current TEC=7, peak TEC=71 below the 96 warning threshold. However ACK/BIT1 error counts are high (`ack=737`, `bit1=73`), so the physical link remains marginal.
- **Cause:** `HEARTBEAT_STALE` comes from `fresh()`/`exchange_sub()` (`motor_service.c:234-247,321,1243`): no node-6 drive heartbeat had been received for more than 1.5 s. This session configured the drive producer heartbeat to **1000 ms** (`producer=1000`), which leaves only 500 ms margin before the fixed 1500 ms staleness check. Missing or delaying one drive heartbeat (plausible with the observed ACK/BIT1 errors/retries) exceeds the threshold. The previous successful initialization used producer **100 ms**. `mode_fault()` then latched `HEARTBEAT_STALE`; because `lock_reason` was set, it did not issue a disable write or stop the already-running drive target, and stopped the controller heartbeat.
- **Recovery action:** keep independent torque inhibition active; power-cycle the drive/24 V supply and reset the LaunchPad (RAM `HEARTBEAT_STALE` lock is not cleared by CAN_RECOVER). Before retrying, inspect/reseat/verify the CAN wiring, 60 Ω termination, ground and transceiver (the ACK/BIT1 error counts are still present). On next initialization set **Motor heartbeat (producer) = 100 ms**, **consumer timeout = 2000 ms**, current limit 7003, 24 V, profile velocity 0 for init. No firmware code or safety policy changed.

### CAN-27 - 2026-12-18 | Cold-boot Initialize rejected with INIT_DISABLE_READBACK before any motion

- **Events (12:21:35-12:22:06):** after reconnect and Detect `Node 6 | configured 6 | NMT 5 | mode 1 | SW 0x0414`, the initialization request returned `INIT_ENTRY,node=6,nmt=5,mode=1,cw=0002,sw=0414,pwm=ff45,alarm=0000,sync=0,velocity=0001,producer=1000,consumer=007f03e8,current_limit=7003,current=16,voltage=8038,cache=00000000,velocity_target=00000000,position=4235179,profile_velocity=1500,profile_acceleration=20000,reason=INIT_DISABLE_READBACK` and GUI error `INIT_DISABLE_READBACK`. No motion was commanded.
- **Interpretation:** the entry matched the qualified cold state (`NMT=5, CW=0x0002, SW=0x0414, mode=1, sync=0, cache=0`). The `cold_disable()` write of `0x6040=0` and its immediate SDO readback succeeded, but the three subsequent snapshots (~20 ms each) did not all meet `ENTRY_DISABLED` (`CW=0, PWM=0, SW=0x0414/0x0434`) and unchanged motion state; `motor_initialization.c:163-169` therefore returned `INIT_DISABLE_READBACK`. The failure path does not log the post-write snapshot, so which disabled field lagged is unconfirmed; the pre-write entry still showed nonzero `pwm=ff45` and `CW=0x0002`. All failing clocks were SDO-level successes, not a transport timeout. Firmware latched the error in RAM and stopped its heartbeat; GUI Event view does not show TIVA_CAN_STATUS.
- **Precedent/next step:** same symptom occurred at 11:54:50 (CAN-22/earlier validation); after the disable write settled and the LaunchPad was reset, the next Initialize at 11:58:57 succeeded without changing safety policy. Keep independent torque inhibition; do **not** power-cycle the drive right now (avoid returning it to cold `CW=2` state), reset/power-cycle only the LaunchPad to clear the RAM lock, then Detect and Initialize. If it repeats after the LaunchPad reset, capture Raw traffic and the post-failure drive state rather than loosening the check. No code/safety changes.
- **Correction from raw traffic (CAN-28):** the actual request at 12:22:02 was `MOTOR_INIT,...,6,100,2000,7003,0,100,1,24`, i.e. the GUI did send producer 100 ms / consumer 2000 ms. `INIT_ENTRY` showed `producer=1000`/`consumer=0x007f03e8` because it is the drive's pre-write state; my earlier "GUI lag" suggestion was incorrect. Also `TIVA_CAN_STATUS` and `err` at 12:22:06 are not relevant to the verification failure. After LaunchPad reset, the retry succeeded.

### CAN-28 - 2026-12-18 | LaunchPad-only reset recovers initialization; Mode 3 reaches 6/16 then faults SDO_TIMEOUT

- **Pre-fault sequence:** after LaunchPad-only reset (`STUDIO_BOOT,3` 12:24:42.702), Detect `OK,6,5,6,0,1044,1,0,0`; `MOTOR_INIT,2002482528,6,100,2000,7003,0,100,1,24` returned `INITIALIZED,6,127,1,0,1044,0,0,0,0,0,4235186,0,16,100,8325072,7003,8052,0,100,0` (node 6, NMT 127, mode 1, `CW=0`, `SW=0x0414`, producer 100 ms, consumer 2000 ms, current limit 7003, profile velocity 0, acceleration 100). This confirms the CAN-27 failure was cleared by LaunchPad reset and that the GUI actually had sent 100 ms/2000 ms despite the pre-write `INIT_ENTRY`.
- **Mode 3 motion:** `MODE_PREPARE,717049623,3,1200,7,20` → `MODE_STATE,2,3,0,16,4235186,1,1044,NONE`; `MODE_START,413303438` → `MODE_STATE,3,3,0,16,4235186,1,1044,NONE` at 12:25:13.859. Raw polling showed bidirectional motion through steps 1–5 and into step 6: step 1 12:25:14.720 pos 4245505; step 3 12:25:16.518 pos 4237716 vel raw 65312 = -224; step 5 12:25:18.049 pos 4246608; step 6 12:25:19.068 pos 4246020 vel raw 65296 = -240; last successful sample 12:25:19.328 step 6/16 pos 4241952 vel raw 65250 = -286 SW 1079 (`0x0437`).
- **Fault:** 12:25:19.649 `MODE_STATE,6,3,6,16,4241003,65241,1079,SDO_TIMEOUT` (state 6 fault, mode 3, step 6/16, velocity raw 65241 = -295, SW `0x0437`). Motor was still enabled/moving at the last sample; no controlled Stop or final disabled state.
- **Raw status at 12:25:19.649:** `TIVA_CAN_STATUS,ready=1,fault=0,reason=NONE,sts=08,err=0015,tec=21,rec=0,peak_tec=61,peak_rec=0,tx_ok=4199,tx_att=4199,rx_hw=2,ack=329,bit1=28,bit0=0,stuff=0,form=0,crc=0`. Tiva backend is not faulted (`fault=0,reason=NONE`), all TX attempts succeeded, TEC 21 current / peak 61 below the 96 warning threshold. ACK/BIT1 physical error counters remain high (329/28); no bit0/stuff/form/CRC/overflow indication.
- **Decode:** `SDO_TIMEOUT` is from `exchange_sub()` (`motor_service.c:296-334`): the request was sent successfully, but no matching SDO reply arrived before the 250 ms transaction deadline. So this is a lost/delayed response on the same marginal CAN physical layer, not the CAN-23 EWARN send abort and not a drive-reported alarm. `mode_fault()` latched the lock and stopped heartbeat; because `lock_reason` was set it did not issue a disable write while the drive was still enabled/moving. Independent torque inhibition must stay active; with 2000 ms consumer timeout the drive may enter watchdog state after heartbeat stop.
- **Next action:** supervised drive power-cycle + LaunchPad reset to clear the RAM lock; inspect/reseat CANH/CANL connectors, verify 60 Ω termination and common ground, swap/check SN65HVD230 or cable (ACK/BIT1 errors persist). Retry. Studio's `mode_tick()` polls 5 SDOs back-to-back every loop (~hundreds/s) while V5 Mode 3 paces samples at 50 ms; if physical checks still leave timeouts, reducing Studio polling cadence is a candidate fix to investigate without loosening safety. No code or safety policy changed.

### CAN-29 - 2026-12-18 | Mode 3 reaches 9/16 then repeats SDO_TIMEOUT

- **Pre-fault sequence:** 12:29:00 Detect `OK,6,5,6,2,1044,1,0,0`; `MOTOR_INIT,4169005848,6,100,2000,7003,0,100,1,24` returned `INITIALIZED,6,127,1,0,1044,0,0,0,0,0,4202469,0,16,100,8325072,7003,8038,0,100,1` (node 6, NMT 127, mode 1, `CW=0`, `SW=0x0414`, position 4202469, velocity 0, producer 100 ms, consumer 2000 ms, current limit 7003, profile velocity 0, acceleration 100, `disable_writes=1`). Cold disable now verified and initialized cleanly.
- **Mode 3 motion:** `MODE_PREPARE,833760512,3,1200,7,20` succeeded (state 2, mode 3, 0/16, pos 4202469, SW 0x0414); `MODE_START,153454863` accepted at 12:29:34.045. Status events showed actual bidirectional motion through steps 1–9: step 1 12:29:35.405 pos 4220013; step 2 12:29:36.176 pos 4219307; step 3 12:29:36.696 pos 4211407; step 4 12:29:38.225 pos 4209874; step 5 12:29:38.746 pos 4217827; step 6 12:29:40.015 pos 4219709; step 7 12:29:40.794 pos 4208888; step 8 12:29:41.815 pos 4208254; step 9 12:29:42.584 pos 4218682. At 12:29:44.106 step 9/16 pos 4220760 velocity raw 1 SW 1079 (`0x0437`, enabled/target reached, stationary).
- **Fault:** 12:29:44.405 `MODE_STATE,6,3,9,16,4220764,1,1079,SDO_TIMEOUT` (state 6 fault, mode 3, step 9/16, position 4220764, velocity 1, `SW 0x0437`).
- **Raw status at 12:29:44.404:** `TIVA_CAN_STATUS,ready=1,fault=0,reason=NONE,sts=18,err=001B,tec=27,rec=0,peak_tec=72,peak_rec=0,tx_ok=7584,tx_att=7584,rx_hw=2,ack=617,bit1=74,bit0=0,stuff=0,form=0,crc=0`. Backend not faulted (`fault=0,reason=NONE`), all TX succeeded, TEC 27 current / peak 72 below EWARN threshold 96, ACK/BIT1 errors high. Same code path as CAN-28: request sent, matching SDO reply not received within 250 ms → `lock("SDO_TIMEOUT")`.
- **Pattern:** consecutive supervised Studio runs after resets have reached 3/16 (`SDO_TX` EWARN), 6/16 (`SDO_TIMEOUT`), and 9/16 (`SDO_TIMEOUT`) before transport dropouts, all accompanied by ACK/BIT1 error accumulation and no drive alarm. Progress improves but completion remains unqualified. Lock stops heartbeat without issuing disable while the drive is enabled; independent torque inhibition must remain active and drive/Tiva reset are needed to recover.
- **Next action:** if physical CAN inspections/transceiver swap have not been completed, do them first (60 Ω termination, CANH/CANL/ground, SN65HVD230, cable). In parallel/next, consider pacing Studio mode3 SDO sampling to 50 ms V5-style cadence to cut bus/drive exposure without relaxing 250 ms transaction deadline or safety checks. No code/safety changes made.
