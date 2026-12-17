# Standalone CAN sniffer (ESP32, ESP-IDF 6.1)

Receive-only diagnostic. Not part of Robot Studio. No CAN transmit calls.

## Wiring and isolation
Before flashing, disconnect the ESP32 transceiver from CANH/CANL. Also disconnect GPIO21 from transceiver TXD/D and tie TXD/D to the module's own 3.3 V supply (recessive). Keep RXD/R connected to GPIO22. Connect module VCC to 3.3 V and GND to ESP32 GND. After firmware is verified, attach CANH/CANL in parallel at the vendor adapter CAN1 terminals, with the equipment deenergized during wiring changes. Verify compatible CAN reference, no third termination, about 60 ohms across the unpowered bus, and independent physical torque isolation. Keep CAN2 unused. Do not connect the adapter's 5 V terminal. Do not reconnect TXD during this test.

## Build and run
From this folder in the ESP-IDF PowerShell terminal:

```
idf.py set-target esp32
idf.py -p COM3 flash
```

For a basic readiness check use `idf.py -p COM3 monitor -b 921600` (exit monitor with Ctrl+]). The firmware prints SNIFFER_READY and STAT. Close monitor before opening the Python logger. Change COM3 to actual ESP32 port.

```
python -m pip install pyserial
python capture.py COM3 --seconds 90 --out avatar_j6
```

With the capture running, open vendor software, open the device, and read motor information with torque isolated. Keep capturing idle traffic and close the vendor device. Upload both `avatar_j6.log` and `avatar_j6.csv`. Output names must be new; existing captures are not overwritten.

## Data and limitations
F rows contain ESP32 receive callback timestamp (microseconds since boot), CAN ID (hex), DLC, data hex, and flags (bit 0 extended, bit 1 RTR, bit 2 FD). E rows are observed error flags; S rows are observed state changes. STAT reports cumulative receive events, error callbacks, driver receive failures and queue drops. The CSV direction is inferred from default CANopen COB-IDs; CAN frames do not encode physical sender identity. Raw log preserves event flags and counters. The serial logger is not a bit-level CAN analyzer. It cannot establish whether a transmitter received ACK or count all retries. Queue drops, receive failures and UART throughput constrain completeness; ESP32 hardware errata can also affect capture. No actual CAN traffic or ESP-IDF compilation has been tested in the creation environment.
