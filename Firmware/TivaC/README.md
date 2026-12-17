# TM4C123GH6PM CAN0 read-only bench | V4

Independent torque inhibition, secured mechanics and independent cutoff throughout. Make wiring changes only with affected equipment deenergized. Keep the chosen joint and Tiva as the only active CAN participants. The vendor monitor is the sole exception and requires two existing peers. A statusword cannot establish mechanical safety.

## Run

The tested LaunchPad already has V4. Close other COM5 clients. From Firmware/TivaC use

    powershell -NoProfile -STA -ExecutionPolicy Bypass -File .\gui.ps1

1. Connect on COM5 at 115200. Expect `READY,V=4,CAN_DISABLED`. Select the physical node (default 6), verify the hardware and tick the confirmation.
2. **Run selected** defaults to 60 seconds of PDO feedback. This sends no application frames. It acknowledges correctly received traffic. Watch heartbeat, both PDO counters, status and maximum intervals. Use **Self-tests** for internal tests only.
3. **Live sequence** runs 0–4, 8, 9, 5 and 6 with the selected count (1–222). It stops on the first failed test. Select another specific comparison separately only after reviewing the evidence. **Stop** requests cancellation over UART. Keep inhibition in place on serial loss. A running test is bounded but cannot detect a USB unplug by itself.
4. Logs save automatically under `build/campaign-*.log`. Wait for END and READY. A stopped campaign leaves CAN in INIT and PB5 high. On a two-node bus this removes the motor's ACK peer. The drive may retry periodic messages during gaps. Do not infer its error state from local counters.

PB5 → SN65HVD230 D, PB4 ← R, 3.3 V, common ground, H/L paired and securely clamped. Check the board's Rs network and termination with affected equipment deenergized. Two 120 Ω ends should give about 60 Ω across H/L. Do not add a third termination. No need to cycle motor power for a profile change.

## Profiles

| ID | Controlled variable |
| --- | --- |
| 0–3 | Silent SDK message RAM, silent direct RAM, silent Basic without RAM, silent PLL direct RAM. Exact alternating payloads, PB5 separately held high as GPIO. |
| 4 | Five seconds normal receive and ACK, no application TX. |
| 5 / 6 | Direct IF1 vs SDK CANMessageSet. Same direct timing, checked setup, bounded IF2 receive and guards. |
| 7 | Direct four-byte upload, vendor-style experimental format. |
| 8 / 9 | PLL, CANTST.RX snapshot of DLC8 / DLC4 requests. TX override stays zero. |
| 10 | PB5 digital slew limiting at 8 mA. This does not change transceiver Rs. |
| 11 | Five seconds silent vendor monitoring with PB5 parked. Only on an already working, inhibited, read-only bus with another ACK peer. Counts uploads, stops on detected loss. Never replay unknown USB transfers. |
| 12 / 13 | Five seconds of ACK participation before reads / statusword only. |
| 14 / 15 | PLL without sampling / submit 10–30 ms after the most recent observed PDO. |
| 16 | Sixty seconds normal RX + ACK. Require 6/8-byte TPDO1/3, status 0434, ≤150 ms gaps per stream and heartbeat within 2.5 s. Raw snapshots once per second, not synchronized. |

All live uploads require heartbeat 05 or 7F, status 6041:00 = 0434 and matching expedited responses. J6 also requires 1016:01 = 007F03E8. Other nodes retain the status gate and report their own consumer value. Confirm their IDs and mapping first. Standard IDs only. No NMT, SYNC, motor writes or retries. One outstanding request, 50 ms deadline, 100 ms minimum start spacing. A pass covers only the observed interval. No motion qualification.

## Programming and diagnostics

Only if rebuilding or recovering a target, use Windows PowerShell from this directory. Inspect is the default. The programming path backs up the existing diagnostic, programs just the necessary pages, verifies and resets. Both backup and program may halt/reset the target. Keep inhibition throughout.

    .\flash.ps1
    .\build.ps1
    .\flash.ps1 -Action Program -Inhibited

Set TIVAWARE_ROOT if needed. GCC resolves via PATH or the installed Arm toolchain registry entry. Use LMFLASH_EXE for a nonstandard Build 1613 location. The CLI uses the ek-tm4c123gxl preset. Check DEBUG power/cable, target power jumper, RESET, PC0–3 and other debugger clients before a readback. COM5 alone proves no debug access. No unlock, erase-all, protection changes or ICDI updates. If disconnected close the GUI and recheck enumeration.

While idle and disconnected from the GUI, `.\clock-check.ps1` brackets Timer0 against the PC stopwatch. Use after profile 1 or 3 to check the two clock paths. For a saved trace run `python decode-pin.py build/<file>.log` with Python 3. Timing is interpolated within eight-read groups. Bit zero is SOF. Missing samples or failed alignment are inconclusive. See the [investigation log](../ESP32/Tests/CAN_Sniffer/CAN_INVESTIGATION_LOG.md#10-can-14--2026-12-18--icdi-recovery-and-v3-audit) for register interpretation and measured results.
