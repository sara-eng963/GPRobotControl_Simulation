# D02 run04 — post-configuration comparison

D02 run04 post-config FAIL/STOPPED, 2026-12-12. Live three settings independently confirmed in preceding D03 cold PASS. ESP-IDF6.1.1 COM3, ELF de633d443, bin0x2c010, flash hash verified. Initial and 10_READS phases PASS; 100_READS stopped at seq38 statusword request. 37/38 valid attempted (19/19 position,18/19 status), 37/222 planned; position2551951–2551955 counts, status0414 throughout, no timeouts/aborts/wrong/malformed/drive alarm. Position observed reply latency min9227 median9813 p999822 max9822 us; status min9817 median9821 p999822 max9822 us. Unrelated discarded3300, includes long operator confirmation pause (~101.6s between initial last reply and next request). TEC8 REC0 bus errors1 RX drops0 TX blocked YES, matching unsuccessful TX callback, submit ESP_OK, ACK error flag0x10, diagnostic drops0. Earlier D02 runs 7/8,26/27,6/7; latest higher count not sufficient to establish improvement. ACK failure persists with independently verified settings; no further config changes recommended. No writes or motion; persistence not tested. Latest shared tip 1f69a14d67808842e3ff0d80f07cb00fd7a95087, D02 blob 669674baf91aa83f78f8578e9460735519054b7a, backend 66042cdeefe2a35d018ab251c0a3dca652cee07f; exact locally tested Git hashes absent. Next physical comparison same J4 with known-good transceiver/cabling or same interface with known-good joint, one variable at a time and correct supply, deenergized wiring changes, independent motion inhibition. Preserve current config if safe; if power cycle required, document and verify readback before comparing. No active second adapter (ACK masking).

Selected console excerpt:
```text
PHASE INITIAL: PASS
PHASE 10_READS: PASS
READ,38,100_READS,0x6041,BACKEND_ERROR,,0x00000000,
PHASE 100_READS: FAIL
OBJECT 0x6064: 19/19 valid
Observed reply latency us: min=9227 median=9813 p99=9822 max=9822
OBJECT 0x6041: 18/19 valid
Observed reply latency us: min=9817 median=9821 p99=9822 max=9822
Unrelated frames discarded: 3300
TEC: 8
REC: 0
Bus errors: 1
RX drops: 0
TX blocked: YES
TWAI_DIAG,attempts=38,successes=37,failure=TX_CALLBACK_FAILED,callback_drops=0,error_events=1,error_trace_drops=0,tx_queue_free=4
TWAI_LAST_TX,id=604,dlc=8,data=4041600000000000,submit_rc=ESP_OK(0x0),submit_us=110053104,submit_return_us=110053124,callback_received=1,callback_success=0,frame_matches=1,callback_us=110053264,wait_return_us=110053288
TWAI_BUS_ERROR,t_us=110053256,flags=0x00000010,arb_lost=0,bit_err=0,form_err=0,stuff_err=0,ack_err=1
D02 COMMUNICATION: FAIL/STOPPED
```
