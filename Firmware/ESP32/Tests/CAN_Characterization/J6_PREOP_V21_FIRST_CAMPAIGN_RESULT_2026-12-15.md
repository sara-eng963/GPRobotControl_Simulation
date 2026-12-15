# J6 PREOP V2.1 first hardware campaign — 2026-12-15

Source operator uploaded Pasted text(20261215-103349).txt (395 lines). Lines1–8 repeat prior pre-dispatch reset failure, not additional CAN evidence. Lines9–36 local 18/18 Python checks pass; 37–104 explicit inhibition/reset checkpoint, reset banner and fresh exact READY before run; same firmware ELF prefix 3b47def32, ESP-IDF6.1.1. Subsequent NEXT explicit, SW_CPU_RESET and fresh READY confirmed. Reported warm24V, independent physical inhibition confirmation; actual physical conditions and motor power continuity not independently verified. Evidence C:\j6preop\regression-results\J6_node6_PREOP_20261215T103259390511Z. Full session raw serial and report files retained locally, not supplied. No reflash in supplied successful campaign.

|Case|Logical|Attempts|Valid|First|ACK|Bit|Max us|Result|Map|
|---|---:|---:|---:|---:|---:|---:|---:|---|---|
|PDO4-verify|18|18|18|18|0|0|60000|COMPLETE|MATCH|
|TPDO4-timers|8|8|8|8|0|0|60003|COMPLETE|NOT_RUN|

Both strict_transport NO_TX_ERRORS_OBSERVED, motion BLOCKED, advance True; final state0 TEC0 REC0 bus/events0 all drops0 tx_free1; no aborts/timeouts/recoveries. PREOP entry/exit observed 4/3 and 3/4 heartbeat counts over respective 3.5s windows. V2.1 fresh-ready handshake works in this session, no universal reliability claim. BOYA generic flash driver and 4MB detected vs 2MB image warnings persisted, no demonstrated causal link.

## Readbacks
All widths in bytes, hex raw. PDO4-verify: 2615:00 w2=0006; 6040:00 w2=0002; 6041:00 w2=0414; 260E:00 w2=0000; 6060:00 w1=01; 1403:02 w1=01; 1017:00 w2=03E8; 1016:00 w1=01; 1016:01 w4=007F03E8; 1005:00 w4=00000080; 1403:01 w4=00000506; 1603:00 w1=01; 1603:01 w4=607A0020; 1803:01 w4=00000486; 1803:02 w1=FF; 1A03:00 w1=02; 1A03:01 w4=60640020; 1A03:02 w4=60410010.
TPDO4-timers: first six gate objects identical, then 1803:03 w2=0000 (inhibit time), 1803:05 w2=0000 (event timer). Raw replies 4B03180300000000 and 4B03180500000000. Both actual reads, not unsupported. Conventional CANopen semantics zero inhibit/event interval, vendor runtime behavior not established. No operational PDO or SYNC execution test performed.

Restoration follow-up COMPLETE for retained configuration, previous restoration strict bit fault remains recorded; type1 confirmed across ESP32 resets, no evidence of persistence across motor restart. HB producer1000 and consumer node127 timeout1000 unchanged. Requested mode1 not actual. Cumulative RREG V1 + PREOP V2.1 97 valid reads across 7 unique executed cases (6 complete,1 partial); excludes separate configuration utility and failed pre-dispatch attempts. Next independently selectable read-only D03-mode-display (6061) with fresh explicit ESP32 reset checkpoint, same retained power history and independent physical inhibition; no configuration writes, NMT/SYNC, drive enable or motion. D03-max-position (2620) separate after review. Stop on terminal noneligible fault; do not automatically retry SDO timeout. Original Sara branches unchanged.
