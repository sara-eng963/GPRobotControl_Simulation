# Tiva C — J6 CAN controller comparison

Standalone diagnostic for EK-TM4C123GXL (TM4C123GH6PM), native CAN0, external SN65HVD230. No Studio integration and no motor writes. Current implementation is source-reviewed; Windows GCC/SDK build and bench behavior are not yet verified.

## Wiring

With affected hardware deenergized, use PB5 -> TXD/CTX, PB4 <- RXD/CRX, 3.3 V -> VCC, common GND. Use the same transceiver and CAN cable as the ESP32 comparison. CANH to CANH, CANL to CANL; preserve two end terminations (~60 ohms with power removed). Remove ESP32 and vendor adapter as active controllers. Keep motor independently torque inhibited and independent cutoff available. No direct CANH/CANL to MCU pins.

## Build and program

Installed: ARM GCC 14.3.1, TivaWare 2.2.0.295, LM Flash Programmer Build 1613, ICDI, COM5. The build script uses the local SDK driver library and project-owned polling startup/linker files, with an 8 KiB reserved stack and bounded heap; no SDK is copied into Git. In PowerShell:

```powershell
powershell -ExecutionPolicy Bypass -File .\build.ps1
powershell -ExecutionPolicy Bypass -File .\flash.ps1
```

Flash helper copies the binary path and opens the GUI if found. Select TM4C123G LaunchPad; Program tab -> Browse -> paste path; offset 0; verify and reset checked. Program only if overwriting existing firmware is acceptable. Actual CLI flash syntax is not established; do not guess switches. After programming:

```powershell
powershell -ExecutionPolicy Bypass -File .\monitor.ps1 -Port COM5
```

Reset Tiva if startup text was missed. With verified sole-controller wiring, motor logic powered and independently torque inhibited, enter r once. No auto-start or retry. Ctrl+] exits pyserial miniterm.

## Campaign

16 MHz main crystal, nominal 1 Mbps, 16 tq, sample point 81.25%, SJW 1 tq; actual controller timing readback printed. CAN hardware automatic retransmission disabled and verified. Heartbeat 0x706 states 5/127 required, then read 0x6041:00, then 222 uploads of 0x1016:01 at >=100 ms spacing. Standard IDs 0x606 / 0x586. Strict expedited response matching (0x4B statusword, 0x43 consumer); one outstanding request, 50 ms timeout. Polls CAN status, TEC/REC, heartbeat and filtered RX message objects; aborts at first detected fault. CAN disabled after run. No SDO downloads, NMT, SYNC, target or motion commands. Normal CAN reception generates ACKs. RX count includes only configured message objects, not all bus traffic. Timing differs from ESP32 auto timing; successful A/B result would implicate the combination, not prove a particular silicon defect. Polling may miss transient status events and does not qualify production reliability.

Evidence: [CAN investigation log](../ESP32/Tests/CAN_Sniffer/CAN_INVESTIGATION_LOG.md). Record terminal output and setup before any changes.
