# J6 bench D08-Y isolated self-reception — 2026-12-15

Related: [DREG4P failure](J6_DREG4P_HARDWARE_RESULT_2026-12-15.md), [transport investigation](J6_TRANSPORT_INVESTIGATION_2026-12-15.md). Intended source Sara hardware/motor-regression 0a7918807e034129e9f0c3e9170582d4cfef2864 in detached Sara_Motor_Regression worktree. Actual local Git SHA/dirty-state and full ELF digest not supplied. Boot ELF prefix 8c37fc1a7, ESP-IDF v6.1.1, ESP32-D0WD-V3 rev3.1, crystal40MHz, CPU160MHz, COM3. Build/flash succeeded, app binary 0x43fa0 (278432 bytes), partition0x100000, 73% free, bootloader0x6530. Flash hashes verified; generic BOYA flash and physical4MB/configured2MB warnings nonfatal in observed run.

## Setup and source
Command from console: TEST=D08 TEST_JOINT=6 TEST_NODE=6 D2D_TX_IDLE_FENCE=ON TWAI_DIAG_SAMPLE_PERMILL=0 TWAI_DIAG_TX_FENCE=OFF, build_isolated_j6. Selector y then Y. Required motor power OFF, all actuator CAN cables physically disconnected, isolated correctly terminated ESP32/transceiver bus, no other CAN node. Operator proceeded through isolation confirmation; no independent photo/resistance measurement supplied. Do not infer verified electrical termination from log alone.
[Sara D08.c](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/0a7918807e034129e9f0c3e9170582d4cfef2864/Firmware/ESP32/Tests/ESP32_Motor_Testing/main/D08.c) y_loopback_test uses timed backend self-test + loopback (actual physical TX; no remote ACK requirement), alternating 6064/6041 shaped uploads, exact echo data/ID/time checks, 8ms deadline, first4000 frames 2ms, next4000 1ms, last4000 back-to-back with periodic yields. Error, duplicate, mismatch or timeout stops. No motor commands to a connected actuator.

## Terminal evidence
```text
D08_Y_BEGIN,frames=12000,isolated_self_reception=1,actuator_commands=0
D2D_TX_FENCE,enabled=1,before=12000,after=12000,fail=0
D2D_ERROR_SUMMARY,events=0,trace_drops=0
D2D_ARB,recovered=0,last_us=0
D08_Y_END,PASS,completed=12000,expected=12000,max_tx_us=783,max_cycle_us=951,tec=0,rec=0,errors=0,drops=0,quiet=1,reason=NONE
I (21182) main_task: Returned from app_main()
```
Build/flash PASS; isolated self-reception PASS. No recorded bus errors, trace/RX drops, retries, fence failures, crash or reset during workload; local TWAI disable succeeded. Maximum TX completion 783us, max echo cycle951us, software timestamps, not wire latency or per-pacing maxima. 12000/12000 is one successful workload, not proof of zero underlying failure probability. No normal ACK, motor, physical stopping, or six-axis control qualification.

## Interpretation and decision
Contrast DREG4P connected motor: entry PASS, 22/16000 workload reads then ACK failure, TEC8, fence fail0. Isolated Y clean under sustained local TX/RX workload supports local path/callback/fence operation in self-test mode. Two tests differ in motor presence, topology/loading, workload and ACK mode; cannot attribute improvement solely to motor removal or conclude motor defective. Normal ACK detection, peer-side interface, connected wiring/reference/loading and driver/peripheral behavior under external traffic remain possible causes. Sara previously obtained 12000/12000 isolated Y on J2 bench; scoped concordant evidence, not proof of same hardware or cause. No further unchanged connected motor retries.

Next discriminating test if available: Sara's existing D08-O two ESP32/transceiver isolated external-peer test with all motors deenergized and physically disconnected, correctly terminated bus, normal ACK enabled on both nodes. Source reviewed: peer P first (READY, first request within 60s), controller C second, synthetic request/reply with marker traffic; controller up to2000 reads, stops on first classified arbitration recovery or other fault. Both boards same TEST_NODE and D08 build; separate USB/serial ports required. Need confirmation of two functioning ESP32/transceiver sets and suitable termination before providing wiring/run commands. If unavailable, mark blocked and pursue offline/common firmware work; no vendor adapter or additional equipment assumed. D08-O is not a pure remote-ACK-only test because marker contention is intentional; assess both terminal logs, no-arbitration-observed vs correlated recovery separately. D08-O NOT RUN. Normal motor transport remains OPEN, CH14P/configuration/heartbeat restoration/motion blocked. Keep disconnected until reviewed next powered experiment. Preserve full raw terminal logs locally if available; this record captures supplied excerpt only.
