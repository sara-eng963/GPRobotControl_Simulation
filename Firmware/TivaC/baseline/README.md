# Preserved V5 characterization baseline

These files are durable copies outside the gitignored `build/` directory.

| File | Purpose | SHA-256 |
| --- | --- | --- |
| `j6_can_v5.bin` | Exact V5 application image built from `Firmware/TivaC/main.c`; same as the CAN-19 J6 Mode 3 image | `7D2743A826118C62A5047C3F56AAA19C9A2150FE46DE18617809106DF071EE12` |
| `j6_can_v5_full_flash_backup.bin` | Full 256 KiB Tiva C flash backup captured before Studio testing; starts with the same V5 image | `FE66D1E25BC0826BC430C3276DEFEBA9678A99E095D2C75CF28A625E36D88669` |

`Firmware/TivaC/main.c` and `main_v5_char.c` remain identical V5 source
(SHA-256 `BBE153CEB0BBA1D32F6974B82F8629AE3ABCA3D83BAB92EC7640C4B3A0B48514`).
Rebuilding the default target (`build.ps1` without `-Studio`) reproduces
`build/j6_can.bin` with the V5 SHA-256 above.

## Restore / run the working V5 basic GUI

From `Firmware/TivaC`, after closing Robot Studio/other COM5 users and keeping
independent torque inhibition:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\flash.ps1 -Action Program -Inhibited
powershell -NoProfile -STA -ExecutionPolicy Bypass -File .\gui.ps1
```

`flash.ps1` without `-Studio` validates the `READY,V=5,CAN_DISABLED` marker and
selects `build/j6_can.bin`. If `build/j6_can.bin` is ever missing, copy
`baseline\j6_can_v5.bin` to `build\j6_can.bin` first.

The current `flash.ps1` backs up the board, mass-erases, then programs at
500 kHz ICDI JTAG with the 16 MHz board clock; these baseline files are
unaffected by flashing.
