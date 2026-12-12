# D01A-P replacement hardware

New hardware D01A-P PASS within receive-only scope, 2026-12-12. Operator replaced ESP32 and transceiver together. Same ELF acc7a6076 as prior D01A, ESP-IDF6.1.1 COM3; flash hash verified. 150 frames in 5s: 384=50,184=50,704=50; heartbeat gap exactly100000us, last state05, statusword0414 in last PDO. TEC0 REC0 bus errors0 RX drops0 TX blocked NO, zero application TX, diagnostic drops0. Active CAN controller still acknowledges received frames. The 100ms producer period remains active; other settings and motor power-cycle history unverified. Earlier partial console excerpt was same run, not additional trial. Shared tip85c14cce7f656a3cdd68db99315b4fc91d5514ad, D03 blob46aa7b72bf52d3a012a16c2bfb2d71a92ea4af9c; exact local hashes and physical component IDs/termination not supplied. Next read-only D03 cold, then matched D02 if clean and prerequisites met. No firmware changes.

```text
TRAFFIC,384,50,100,3020168,7910164,90000,100000,91F0260000000000
TRAFFIC,184,50,040,3020174,7920164,99994,100000,91F026001404
TRAFFIC,704,50,002,3060164,7960164,100000,100000,05
State: 0
TEC: 0
REC: 0
Bus errors: 0
RX drops: 0
TX blocked: NO
TWAI_DIAG,attempts=0,successes=0,failure=NONE,callback_drops=0,error_events=0,error_trace_drops=0,tx_queue_free=4
D01A P: CAPTURE COMPLETE; inspect counters; no application TX
```
