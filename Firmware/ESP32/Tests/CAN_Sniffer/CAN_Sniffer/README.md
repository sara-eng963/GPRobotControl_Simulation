# Standalone CAN sniffer (ESP32 / ESP-IDF 6.1)
Passive diagnostic only. No CAN TX APIs. Keep GPIO21 disconnected from transceiver TXD; tie TXD to its own 3.3 V. RXD to GPIO22. Verify CAN reference and two physical-end 120 ohm terminations with bus unpowered. Connect CANH/CANL in parallel at adapter CAN1; no third termination. Do not connect adapter 5 V. Keep independent cutoff and secured unloaded fixture; do not rewire energized hardware.

## Architecture
Core 0: TWAI listen-only at 1 Mbit/s, interrupt callbacks enqueue frames/errors/state into 2048-event queue. Core 1: batched compact binary CSN2 output via UART0 TX ring at 2,000,000 baud, yields to idle every iteration. FreeRTOS tick 1000 Hz. Task watchdog remains enabled. Host writes raw binary while capturing and decodes afterward. At 9800 frames/s with 8-byte payloads, event traffic is about 167 kB/s plus packet overhead; UART 8N1 theoretical capacity 200 kB/s. Actual USB bridge and CPU throughput require bench verification.

## Build and capture (ESP-IDF PowerShell)
```powershell
$env:IDF_TARGET="esp32"
idf.py -B build_sniffer_v2 -DSDKCONFIG=sdkconfig.sniffer_v2 set-target esp32
idf.py -B build_sniffer_v2 -DSDKCONFIG=sdkconfig.sniffer_v2 -p COM3 flash
python -m pip install pyserial
python -m unittest -v test_capture
python capture.py COM3 --seconds 150 --out avatar_j6_v2
```
Disconnect CAN during flashing. Close serial monitor before capture. Do not use text monitor to interpret binary output. New output names only. Start capture before opening vendor device; close device several seconds before capture stops. Outputs .bin (raw), .csv (frames), .log (diagnostics). Offline decode: python capture.py --decode avatar_j6_v2.bin --out decoded_j6.

## Integrity
Compare first and last STAT counters, queue drops, read failures, UART failures, queued events, host checksum/packet-sequence diagnostics. Packet boundaries at capture start/end may be incomplete; a capture that starts mid-stream cannot prove earlier traffic. Even with zero reported loss, hardware FIFO overrun or invisible ACK-slot behavior cannot be ruled out. Directions inferred from default COB-IDs, not source identity. The CSN2 binary format uses little endian and FNV-1a integrity checks; see firmware and host code. Do not infer physical ACK behavior from zero observed errors. Build and bench validation pending.
