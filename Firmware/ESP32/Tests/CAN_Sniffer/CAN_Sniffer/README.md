# Standalone CAN sniffer (ESP32 / ESP-IDF 6.1)
Passive diagnostic only. No CAN TX APIs. Keep GPIO21 disconnected from transceiver TXD; tie TXD to its own 3.3 V. RXD to GPIO22. Verify CAN reference and two physical-end 120 ohm terminations with bus unpowered. Connect CANH/CANL in parallel at adapter CAN1; no third termination. Do not connect adapter 5 V. Keep independent cutoff and secured unloaded fixture; do not rewire energized hardware.

## Architecture
Core 0: TWAI listen-only at 1 Mbit/s, interrupt callbacks enqueue frames/errors/state into 2048-event queue. Core 1: batched compact binary CSN2 output via UART0 TX ring at a selectable baud (default 921,600), yields to idle every iteration. FreeRTOS tick 1000 Hz. Task watchdog remains enabled. Host writes raw binary while capturing and decodes afterward. At 9800 frames/s with 8-byte payloads, event traffic is about 167 kB/s plus packet overhead; UART 8N1 theoretical capacity is 92.16 kB/s at 921600, 150 kB/s at 1500000, and 200 kB/s at 2000000. The default is a link-qualification rate, not a lossless full-bus guarantee. Actual USB bridge and CPU throughput require bench verification.

## Desktop GUI (normal workflow)

From this directory in the existing Python 3.13 environment:

```powershell
python -m pip install -r requirements.txt
python sniffer_gui.py
```

Select the sniffer serial port (e.g. COM3) and the UART baud matching the flashed firmware (GUI defaults to 1500000; firmware build defaults to 921600). Close serial monitor, Start, then open vendor software. Close the vendor device several seconds before Stop. Copy log copies the entire in-memory session, including frame DLC, ESP timestamps, inferred role, error/state events and integrity diagnostics. The live view retains the latest 10,000 lines for responsiveness. No capture files are created automatically. Starting a new session, Clear or closing the application discards the prior log after confirmation. An explicit limit of 500,000 log lines stops capture rather than silently losing old data; a final buffered read and diagnostics may extend that limit slightly. Capture is read-only; no serial commands or CAN transmissions are made. The firmware and physical TX isolation requirements remain unchanged. The GUI does not replace a wire-level ACK analyzer.

The original CLI remains available for raw capture, replay and link qualification when needed. Existing local captures are not deleted. Run decoder tests with `python -m unittest -v test_capture test_stream_decoder`. GUI throughput and clipboard capacity require bench verification at the actual serial rate.

## Build and capture (legacy CLI / ESP-IDF PowerShell)
 ```powershell
$env:IDF_TARGET="esp32"
idf.py -B D:/sniffer_b921 "-DSDKCONFIG=sdkconfig.sniffer_v2" "-DSNIFFER_UART_BAUD=921600" -p COM3 flash
python -m pip install pyserial
python -m unittest -v test_capture
python capture.py COM3 --baud 921600 --probe
```
Only proceed after SERIAL_LINK_PASS. Probe with CAN disconnected and vendor device closed; this verifies the serial link at idle, not sustained throughput. Then reconnect passive sniffer safely and use:
```powershell
python capture.py COM3 --baud 921600 --seconds 150 --out avatar_j6_v4
```
For a higher rate, reflash using a distinct short build directory and matching `-DSNIFFER_UART_BAUD=1500000` or `2000000`, then use the same `--baud` for probe and capture. If 921600 fails, use 460800 or 115200 with matching firmware and host settings. Low rates cannot sustain full-speed traffic; inspect queue losses before interpreting results. UART configured using APB clock and actual divisor-derived baud read back; STAT includes both requested and actual firmware baud. A USB bridge can still use a different rate; the checksum-valid probe is required.

Disconnect CAN during flashing. Close serial monitor before capture. Do not use text monitor to interpret binary output. New output names only. Start capture before opening vendor device; close device several seconds before capture stops. Outputs .bin (raw), .csv (frames), .log (diagnostics). Offline decode: python capture.py --decode avatar_j6_v2.bin --out decoded_j6.

## Integrity
Compare first and last STAT counters, queue drops, read failures, UART failures, queued events, host checksum/packet-sequence diagnostics. Packet boundaries at capture start/end may be incomplete; a capture that starts mid-stream cannot prove earlier traffic. Even with zero reported loss, hardware FIFO overrun or invisible ACK-slot behavior cannot be ruled out. Directions inferred from default COB-IDs, not source identity. The CSN2 binary format uses little endian and FNV-1a integrity checks; see firmware and host code. Do not infer physical ACK behavior from zero observed errors. Build and bench validation pending.
