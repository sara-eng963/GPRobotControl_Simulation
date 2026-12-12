# J4 vendor configuration — UI readback

Vendor UI configuration experiment, 2026-12-12, J4 node4 M6030G947, YZ_CANOPEN_V2.0 CAN1/1000K. Initial UI showed 0 communication field, enable0, requested mode1, CW0002/SW0414, speed0, target10 RPM, acceleration100, gearing32768/8192, voltage24.38V. MOTOR_INFOR showed producer1000ms, consumer node127 timeout1000ms, identity331/1/100/237 hex. RPDO4 UI initial row7 FF, COB-ID504, count1. Manual USBTCAN commands entered COBID604 and data 2F 03 14 02 01 00 00 00; 23 16 10 01 D0 07 7F 00; 2B 17 10 00 64 00 00 00, one at a time. Subsequent UI RPDO4 row7=1; MOTOR_INFOR consumer2000ms and node127 unchanged; final producer100ms consumer2000ms node127. Final screenshot mode1, enable0, indicated speed0, current0.01A, voltage24.34V, CAN Read Operating normally. Screenshots provided in chat; raw response/ACK and actual wire ID not captured (TX table displays ID04), independent ESP32 readback pending. UI evidence only, not D04B/C PASS; no save or power cycle reported, persistence unverified. Changes intended volatile, not proven persistent. No motion authorization. Current authoritative tip8c0771e22c34a9a83737ab035c0b22cdde802b0c; D02 blob 669674baf91aa83f78f8578e9460735519054b7a, backend 66042cdeefe2a35d018ab251c0a3dca652cee07f, D03 blob 46aa7b72bf52d3a012a16c2bfb2d71a92ea4af9c. Next disconnect vendor controller using approved inhibited bench procedure without motor power cycling if supported; verify D03 cold subset (menu name cold does not itself power-cycle) and then D02 matched read-only comparison only if baseline and clean counters verified. No claim that configuration caused or fixed ACK/bit errors.

|Parameter|Before|After (UI)|
|---|---|---|
|RPDO4 type|255|1|
|Consumer node|127|127|
|Consumer timeout|1000 ms|2000 ms|
|Producer interval|1000 ms|100 ms|
