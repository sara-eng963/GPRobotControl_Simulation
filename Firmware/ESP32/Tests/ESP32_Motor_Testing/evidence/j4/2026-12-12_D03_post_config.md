# D03 post-configuration verification

D03 post-vendor configuration cold-menu readback FAIL/STOPPED. ELF26cc104fa (same prefix as previous D03), ESP-IDF6.1.1 COM3. First menu attempt blocked before CAN initialization. Second attempt observed zero heartbeat/PDO/other frames in initial 2.5s observation; last_state00 is initialized variable, not received boot-up. First node-address upload 604#4015260000000000 failed, 0/1 valid, TX_CALLBACK_FAILED, matching unsuccessful callback, ACK flag0x10, TEC8 REC0 bus errors1 RX drops0 TX blocked YES. No configuration readback acquired. Compared with earlier continuous unsolicited traffic, complete observed silence after adapter exchange warrants physical connection/power/termination and receive-only checks before further active tests. Cannot attribute failure to configuration changes or conclude settings retained. No writes, D02 post-change not run. Latest shared tip8c0771e22c34a9a83737ab035c0b22cdde802b0c unchanged; tested local/shared hashes absent. No power-cycle implied by cold menu. Maintain independent physical inhibition, no active second controller, no automatic retries.

```text
NMT_OBSERVED,hb_count=0,last_state=0x00
FRAME,1,9523062,TX_REQUEST,0x604,8,4015260000000000
OBJECT,1,4,0x2615,0,node_address,BACKEND_ERROR,0,,,,,raw,0x00000000
TWAI_DIAG,attempts=1,successes=0,failure=TX_CALLBACK_FAILED,callback_drops=0,error_events=1,error_trace_drops=0,tx_queue_free=4
TWAI_LAST_TX,id=604,dlc=8,data=4015260000000000,submit_rc=ESP_OK(0x0),submit_us=9523088,submit_return_us=9523298,callback_received=1,callback_success=0,frame_matches=1,callback_us=9523544,wait_return_us=9523607
TWAI_BUS_ERROR,t_us=9523485,flags=0x00000010,arb_lost=0,bit_err=0,form_err=0,stuff_err=0,ack_err=1
SUMMARY,valid=0,optional_unsupported=0,errors=1,tpdo_seen=0,tpdo_logged=0,other=0
D03 ACQUISITION: FAIL/STOPPED
```
