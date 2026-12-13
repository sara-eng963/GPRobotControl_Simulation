# J6 CAN hardware audit

## 2026-12-13 — Vendor configuration, partial verification

Operator reports J6 responds at equipment6 after address-change procedure. Updated UI screenshots show RPDO4 ID506/type1/count1/abbreviated mapping607a00; TPDO4 ID486/typeFF/count2/abbreviated mappings606400 and604100. Enable0, displayed mode0 (different from J4/J5 mode1; raw requested mode unverified). UI write list shows address/save and communication configuration requests; raw ACKs and save status not supplied. Original configuration screenshots, exact motor nameplate, bitrate readback, producer and consumer readback not supplied. PDO UI scope PASS, overall configuration partial. Do not change operating mode to force match. Shared authoritative tip checked cbe733b164a70cb8f66f78c61a1e0d7a276f5b6c. Next verify MOTOR_INFOR and bitrate; isolated read-only D01/D03/D02 after safe reconnection, record possible volatile reversion. No shared firmware changes.
