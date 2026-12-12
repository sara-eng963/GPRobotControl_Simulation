# D03 replacement hardware

Replacement ESP32 and transceiver D03 cold acquisition FAIL/STOPPED, 2026-12-12. ELF26cc104fa same as prior D03, ESP-IDF6.1.1 COM3, flash hash verified. Baseline25 heartbeat05. 7/8 successful uploads: node4, CW2, SW0414, alarm0, requested mode1, producer100ms, consumer count1. Seq8 1016:01 heartbeat consumer read failed with bit error flag0x02 (not ACK error), matching unsuccessful TX callback despite ESP_OK submit. TEC8 REC0 bus errors1 RX drops0 TX blocked YES, no diagnostic drops. Consumer timeout and PDO4 not reached on replacement setup, prior live readback remains evidence from old setup only. Replacing both components did not eliminate observed transmit failures; common wiring/termination/reference/bit timing/motor interface remain possible. Exact physical components, termination and local tested Git hashes absent. Shared tip85c14cce7f656a3cdd68db99315b4fc91d5514ad checked, D03 and backend unchanged. No writes or motion. New hardware D02 not yet run. Prioritize physical checks and waveform/cross-joint comparison, avoid repeated blind requests or further motor configuration changes.

Selected excerpt:
```text
OBJECT,8,4,0x1016,1,heartbeat_consumer,BACKEND_ERROR,0,,,,,packed,0x00000000
TEC: 8
REC: 0
Bus errors: 1
RX drops: 0
TX blocked: YES
TWAI_DIAG,attempts=8,successes=7,failure=TX_CALLBACK_FAILED,callback_drops=0,error_events=1,error_trace_drops=0,tx_queue_free=4
TWAI_LAST_TX,id=604,dlc=8,data=4016100100000000,submit_rc=ESP_OK(0x0),submit_us=10190113,submit_return_us=10190133,callback_received=1,callback_success=0,frame_matches=1,callback_us=10190218,wait_return_us=10190248
TWAI_BUS_ERROR,t_us=10190206,flags=0x00000002,arb_lost=0,bit_err=1,form_err=0,stuff_err=0,ack_err=0
D03 ACQUISITION: FAIL/STOPPED
```
