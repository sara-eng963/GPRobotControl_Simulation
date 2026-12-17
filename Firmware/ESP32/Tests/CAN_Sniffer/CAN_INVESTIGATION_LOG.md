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
