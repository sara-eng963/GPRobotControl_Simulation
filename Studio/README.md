# GP Robot Studio

Independent subproject: Python desktop application in src/, ESP-IDF companion firmware in firmware/, Python tests in tests/. Product requirements are in docs/PRODUCT_SPEC.md.

## Desktop

From Studio/ on Windows:
```powershell
uv sync
uv run pytest
uv run robot-studio
```
The initial uv sync generates uv.lock; commit it after dependency resolution. Close any serial monitor before connecting. Select the actual ESP32 COM port. Connection requires a passive STUDIO_READY,1 handshake from the companion firmware. There is no automatic reset or flashing.

## Firmware review and build

The candidate targets ESP32-WROOM-32, ESP-IDF 6.1, UART0 115200 baud, CAN 1 Mbit/s, TX GPIO21 and RX GPIO22. It explicitly consumes the existing CAN protocol component from the regression firmware, with its TX ownership fence enabled; it does not copy or modify the component.

From an ESP-IDF terminal, in Studio/firmware/:
```powershell
idf.py set-target esp32
idf.py build
```
Review the low-level sources and build output before flashing. No hardware qualification or live test is claimed. Do not open the Studio against another firmware image. Use a sole actuator/controller, rated supply, secured unloaded fixture and independently maintained physical torque isolation with logic powered; no motion is authorized.

## First milestone

Motor Testing contains Detect Motor and a read-only Node Configuration section. Detection requires three consistent heartbeats within 3.5 seconds from one node, then four validated SDO uploads (2615, 6040, 6041, 6060). No NMT, controller heartbeat, SYNC, PDO commands, SDO downloads, save or motor restart. No automatic SDO retry. Communication errors fail closed; SDO exchange failure locks further detection until a reviewed controller restart. A stopped or unresponsive SDO server is reported as a failure, not recovered automatically. A legacy SDO address differing from the heartbeat is not resolved automatically. The detection window is not proof of unique physical node identity, nor a safety guarantee.

## Protocol v1

Firmware emits STUDIO_READY,1 while idle. Host sends DETECT,<decimal request id> followed by LF, only after handshake. Response:
- STUDIO,1,<id>,OK,<heartbeat node>,<NMT decimal>,<2615 decimal>,<6040 decimal>,<6041 decimal>,<6060 decimal>
- STUDIO,1,<id>,ERR,<reason>

The host validates the version, request ID, field counts, ranges and node match; a failed or disconnected request clears prior results. The command is read-only. Node configuration editing is intentionally disabled.

## Review status

Initial implementation candidate; desktop tests, ESP-IDF compilation and physical verification must be performed before claiming qualification. Existing motor regression tests and product specification remain unchanged.
