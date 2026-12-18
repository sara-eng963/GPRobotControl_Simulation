# TM4C123GH6PM CAN0 firmware

Two independent images share the same Tiva C board, linker script and TivaWare driverlib:

| Image | Entry point | Output | Purpose |
| --- | --- | --- | --- |
| V5 characterization | `main.c` | `build/j6_can.bin` | Standalone COM5/GUI profile bench, including supervised Mode 3 on J6 |
| Robot Studio | `studio_main.c` | `build/studio_j6.bin` | Existing Studio protocol and shared `motor_service` over CAN0 |

The V5 characterization source and build target are preserved unchanged. The Studio image uses the shared portable Studio service/protocol and the Tiva C CAN0 platform adapter (`tiva_platform.c`). CAN0 timing matches the proven V5 setup: 80 MHz, 1 Mbit/s, BRP=4 (50 ns/tq), TSEG1=15, TSEG2=4 (80% sample point), SJW=4, DAR=0. Studio RX uses objects 1-16 as a standard-data FIFO for discovery; TX uses object 32.

A durable copy of the working V5 characterization image is kept outside gitignored `build/` at `baseline/j6_can_v5.bin` (SHA-256 `7D2743A826118C62A5047C3F56AAA19C9A2150FE46DE18617809106DF071EE12`), with a full-flash backup and restore note in [`baseline/README.md`](baseline/README.md).

## Safety

Independent torque inhibition, secured mechanics and independent cutoff remain mandatory. Make wiring changes only with affected equipment deenergized. Keep the chosen joint and Tiva as the only active CAN participants unless using the documented vendor monitor. A statusword is not mechanical safety.

PB5 - SN65HVD230 D, PB4 - R, 3.3 V, common ground, H/L paired and securely clamped. Check termination with affected equipment deenergized (two 120 ohm ends should give about 60 ohm across H/L). Do not add a third termination.

## Build

From the repository root, with Arm GNU Toolchain available via `PATH` or the installed Arm toolchain registry entry, and TivaWare at `C:\ti\TivaWare_C_Series-2.2.0.295` (or `TIVAWARE_ROOT`):

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\Firmware\TivaC\build.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File .\Firmware\TivaC\build.ps1 -Studio
```

The V5 build emits `build/j6_can.elf` and `build/j6_can.bin`. The Studio build emits `build/studio_j6.elf` and `build/studio_j6.bin` and links the shared `Studio/firmware/components/motor_service` and `studio_protocol` sources with the Tiva platform adapter.

## Flash

Build first. Programming backs up the existing image, verifies that the backup/target look like the expected diagnostic or Studio image, mass-erases, programs, verifies and resets. Both backup and program may halt/reset the target. Keep inhibition throughout. Inspect is the default; `-Inhibited` is required for Backup/Program.

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\Firmware\TivaC\flash.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File .\Firmware\TivaC\flash.ps1 -Action Program -Inhibited
powershell -NoProfile -ExecutionPolicy Bypass -File .\Firmware\TivaC\flash.ps1 -Action Program -Inhibited -Studio
```

Omit `-Studio` for V5 (`j6_can.bin`); include it for the Studio image (`studio_j6.bin`). Set `LMFLASH_EXE` for a nonstandard LM Flash Build 1613 location. Programming uses manual ICDI JTAG at 500 kHz with the board's 16 MHz clock and a full erase; this combination was verified after Build 1613 intermittently failed with `Programming error 0x1`/`0x4` using the default quick set. If a write still fails, unplug/reconnect the DEBUG USB directly to the PC (prefer USB 2.0), keep RESET released, and retry. No unlock, protection changes or ICDI updates. Close other debugger clients; COM5 alone proves no debug access.

## Robot Studio

On 18 December 2026 the clean Studio image was flashed and verified (`91816` bytes, SHA-256 `F1BA59E26BC5FBFC6442E0F7DF34749356E98951E7575722F30F7515FBC149EB`), and COM5 `HELLO,42` returned `STUDIO,3,42,READY`. After flashing the Studio image, close other COM5 clients and launch from the repository root:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -Command "Set-Location '.\Studio'; uv run robot-studio"
```

Connect on COM5 at 115200; the firmware boots with `STUDIO_BOOT,3`. Use the normal Studio workflow: Connect, Detect, Initialize, select Mode 3, Prepare, Start, observe velocity feedback, Stop, then End/verify disabled state. On 18 December 2026 the 24 V supply profile was enabled for supervised J6 bench motion validation (the redundant post-write `INIT_CONFIG_FINAL` resnapshot loop was also removed); direct COM5 Detect, Initialize and Prepare succeeded, while GUI motion/stop validation remains operator-supervised. A `DETECT` issued after Initialize ends the active initialized session by protocol design, so use the normal Detect → Initialize → Prepare → Start order. `CAN_STATUS`/`TIVA_CAN_STATUS` diagnostics are text traffic reported by the shared service; the wire command protocol is unchanged. Studio `CAN_RECOVER` reconfigures CAN0 only and does not clear a motor/protocol lock. Tiva C does not expose `recover_isolated_sdo` or `recover_idle_heartbeat`; transient CAN errors are handled by DAR=0 hardware retransmission.

## V5 characterization bench

The V5 image answers `READY,V=5,CAN_DISABLED` and is driven with `.\gui.ps1` from this directory. The full profile table and earlier V4 results remain in the [investigation log](../ESP32/Tests/CAN_Sniffer/CAN_INVESTIGATION_LOG.md). V5 Mode 3 J6 results are recorded there as CAN-19.

While idle and disconnected from the GUI, `.\clock-check.ps1` brackets Timer0 against the PC stopwatch. For a saved trace run `python decode-pin.py build/<file>.log` with Python 3.
