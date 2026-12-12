# D01 new ESP32 and transceiver

New hardware setup A/B comparison: operator replaced both ESP32 and CAN transceiver. D01 controller initialization PASS, ESP-IDF6.1.1 COM3 ELF0b48e2aa7, 1Mbit/s TX21 RX22. TEC0 REC0 bus errors0 RX drops0 TX blocked NO; zero application TX attempts; diagnostic drops0. Physical motor verification NOT RUN. Board/transceiver model, termination measurement, motor power-cycle/config retention and exact tested Git revisions not supplied. Shared remote tip85c14cce7f656a3cdd68db99315b4fc91d5514ad checked after result. Both components replaced simultaneously, so improvement cannot isolate either component. Next synchronize branch, D01A-P then D03 cold readback and matched D02 if prerequisites met. No firmware source changes.

```text
TWAI BACKEND READY
Bitrate: 1000000 bit/s
TX=21 RX=22
State: 0
TEC: 0
REC: 0
Bus errors: 0
RX drops: 0
TX blocked: NO
TWAI_DIAG,attempts=0,successes=0,failure=NONE,callback_drops=0,error_events=0,error_trace_drops=0,tx_queue_free=4
D01 BACKEND INIT: PASS
Application TX: DISABLED
Physical motor verification: NOT RUN
```
