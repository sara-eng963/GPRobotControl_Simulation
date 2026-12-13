# J6 CAN hardware audit

## 2026-12-13 — Vendor configuration, partial verification

Operator reports J6 responds at equipment6 after address-change procedure. Updated UI screenshots show RPDO4 ID506/type1/count1/abbreviated mapping607a00; TPDO4 ID486/typeFF/count2/abbreviated mappings606400 and604100. Enable0, displayed mode0 (different from J4/J5 mode1; raw requested mode unverified). UI write list shows address/save and communication configuration requests; raw ACKs and save status not supplied. Original configuration screenshots, exact motor nameplate, bitrate readback, producer and consumer readback not supplied. PDO UI scope PASS, overall configuration partial. Do not change operating mode to force match. Shared authoritative tip checked cbe733b164a70cb8f66f78c61a1e0d7a276f5b6c. Next verify MOTOR_INFOR and bitrate; isolated read-only D01/D03/D02 after safe reconnection, record possible volatile reversion. No shared firmware changes.

## 2026-12-13 — Final vendor UI readback PASS

MOTOR_INFOR screenshot equipment6, selected bitrate1000K, producer100ms, consumer node0x7F/2000ms, identity vendor0x331/product0x1/revision0x100/serial0x237 (same reported identity as J4/J5, not unique). UI voltage24.62V, current0.01A, speed0, output0%, enable0, displayed mode0, normal operation. Combined with prior PDO screenshots, intended communication configuration verified at UI scope. Original baseline, exact nameplate, raw mapping widths, actual wire timing and persistence remain unverified. Shared tip checked cbe733b164a70cb8f66f78c61a1e0d7a276f5b6c. No shared firmware edits.

## 2026-12-13 — D01 controller initialization PASS

Operator console: TWAI backend ready 1 Mbit/s TX21 RX22, state0, TEC0 REC0 bus errors0 RX drops0 TX blocked NO, attempts0 successes0 failureNONE, callback drops0 error events0 error trace drops0 TX queue free4. D01 BACKEND INIT PASS; application TX disabled; physical motor verification NOT RUN. Generic BOYA flash driver and 4MB physical vs 2MB image header warnings, nonblocking for initialization. Exact flashed ELF and local SHA not supplied. Shared remote tip checked cbe733b164a70cb8f66f78c61a1e0d7a276f5b6c. Next D03 cold at confirmed node6 under independent motion inhibition.
