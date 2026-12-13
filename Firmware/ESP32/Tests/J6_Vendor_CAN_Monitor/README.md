# J6 vendor CAN monitor — motor-free bench only

No vendor discovery repeated. Existing local J6_Vendor_CAN_Test is absent from remote testing/j4; this project is a capture extension, not a replacement workload/USB tool. Source reuses shared CANopen SDO/heartbeat parsers. No shared source edits. All captures are offline evidence; no live authorization.

## Wiring / prerequisites
Physically disconnect ALL actuators before connecting monitor and vendor adapter. Power off before changing wiring. Vendor CANH to monitor transceiver CANH, CANL to CANL; use verified signal reference/ground per isolation documentation. Terminate only the two ends (count installed resistors, aim for ~60 ohm H-L power-off). ESP GPIO22 receives transceiver RXD; GPIO21 to TXD for BENCH_ACK only. Verify transceiver voltage/levels, exact chip and module schematic. Both USB devices connected to PC; identify correct ESP COM port, not vendor USB device. Do not connect motor supply to logic.

BENCH_ACK is a normal CAN receiver; may ACK and emit error frames, intentionally only for motor-free capture. LISTEN_ONLY sets listen flag and no TWAI TX GPIO (-1); GPIO21 must not be connected to TXD in this mode. Do not leave transceiver input floating: use verified hardware TX-disable or documented recessive bias per actual part. Prior electrical design selected SN65HVD230 but exact installed part/module not verified. TI SN65HVD230 product page https://www.ti.com/product/SN65HVD230 documents Rs high disables driver while retaining receiver; SN65HVD231 differs. Verify module routing, no conflicting hard pulldown, levels and receiver bandwidth before adopting. No unverified pin changes. Without hardware proof, do not use on live motor. Both current modes require motor-free confirmation.

ESP32 boot log showed v3.1. See https://docs.espressif.com/projects/esp-chip-errata/en/latest/esp32/_tags/v3-1.html (RX FIFO, corrupt RX, timing errata) and https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/twai.html (listen-only flag); official example https://github.com/espressif/esp-idf/tree/master/examples/peripherals/twai/twai_network/twai_listen_only uses TX=-1. Local IDF6.1.1 source/config and electrical behavior still need checking. No certification from zero software TX. Check local driver/headers for flags, -1 and errata workarounds. Scope TXD and bus or independently verify hardware driver-disabled before considering live capture. An ACK-only bench cannot prove vendor adapter CAN timing/retry reliability.

## Build and capture
From this directory, ESP-IDF 6.1.1 shell:
    idf.py -B build_ack -DMONITOR_MODE=BENCH_ACK build
    idf.py -B build_ack -p COM3 flash monitor

Check motor-free wiring, close GUI, type BENCH_NO_MOTOR. On CAPTURE_ARMED immediately open GUI, select adapter/connect/poll/read ONLY while motor disconnected. Capture lasts 30s; records buffered in RAM and printed after disabling TWAI; 2048 record capacity; overflow/receive failure/error events explicitly logged. Save console to capture.txt (including CAPTURE_BEGIN/END). Reset for separate capture windows, label startup/connect/read actions and timestamps in notes. No application frames transmitted. Record timestamp is ISR observation, not physical wire time. Hardware FIFO loss not fully observable; zero reported loss is not proof of full capture. Error events and counters are monitor-side only. Capture window includes enable/disable overhead.

    python -m unittest -v test_parse_capture.py
    python parse_capture.py capture.txt --out captures/startup

Candidate software listen-only build, still motor-free:
    idf.py -B build_listen -DMONITOR_MODE=LISTEN_ONLY build
    idf.py -B build_listen -p COM3 flash monitor

Use distinct build directories and check displayed mode; do not reuse ACK firmware for live measurement. Two-node listen-only capture may show no valid frames because no receiver ACKs the adapter. That is expected, not a valid reliability result. No automated GUI actions, USBPcap install or driver changes. If USBPcap is already installed, local operator may optionally record a separately labeled USB trace without sending additional commands.

## Interpretation / gates
Firmware labels standard CANopen requests, replies, EMCY, NMT, SYNC, RPDO/TPDO and heartbeat. Unknown format/segmentation or remapped IDs require manual review; extended/RTR/FD records flagged, payload clipped to eight bytes. Only observed exact expedited upload request format is a read candidate; no GUI action certified safe from disconnected capture alone. Response-dependent startup/polling remains unknown. Python matches only same node/index/sub within explicit timeout, flags overlapping duplicates and orphan replies, separates abort/missing/capture-ended; no hardware retry visibility, no exact first attempt or wire latency. CSV/JSON export does not replace existing workload; integrate locally with existing parser only after inspecting its schema. Any errors, drops, unknown/write/control traffic or incomplete capture blocks interpretation. Even clean motor-free capture does not authorize reconnecting J6. Stage C requires a verified read-only interface and validated electrical isolation of monitor TX, independent physical inhibition, and explicit local review. Until then live comparison BLOCKED.

Build and physical capture not executed remotely. Python tests supplied; repeat locally with the installed Python version. Host parser tests do not exercise the ESP32 or vendor interface. No actuator commands or configuration changes.
