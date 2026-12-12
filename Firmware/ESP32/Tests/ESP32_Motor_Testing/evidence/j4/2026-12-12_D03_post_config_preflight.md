# D03 post-configuration preflight

D03 post-configuration corrected setup, D05 preflight option p (not cold), FAIL/STOPPED. ELF26cc104fa, ESP-IDF6.1.1 COM3. 35 observed heartbeat05 during baseline; 7/8 valid uploads, node4 CW2 SW0414 alarm0 requested mode1 actual position2551968 target0; mismatch prohibits motion authorization. Seq8 actual velocity606C read failed, ESP_OK submit, matching unsuccessful callback, ACK flag0x10, TEC8 REC0 bus errors1 RX drops0 TX blocked YES, no diagnostic drops. Producer behavior100ms previously independently confirmed; consumer2000ms and RPDO4 type1 vendor UI only, not reached in this run. ACK failure persists after vendor configuration session, but all settings not independently verified and matched D02 not yet run. No writes or motion. Current shared tip fd29029924090bcb2dde024d9f9e55c07acd9b27; exact tested hashes absent. Recommend stop repeating preflight, inspect physical layer and compare same ESP32/transceiver/cable against known-good joint using correct supply and approved inhibited procedure; independent configuration readback remains pending.

Selected console excerpt:
```text
NMT_OBSERVED,hb_count=35,last_state=0x05
OBJECT,1,4,0x2615,0,node_address,OK,2,4B15260004000000,0x00000004
OBJECT,2,4,0x6040,0,controlword,OK,2,4B40600002000000,0x00000002
OBJECT,3,4,0x6041,0,statusword,OK,2,4B41600014040000,0x00000414
OBJECT,4,4,0x260E,0,alarm_code,OK,2,4B0E260000000000,0x00000000
OBJECT,5,4,0x6060,0,requested_mode,OK,1,4F60600001000000,0x00000001
OBJECT,6,4,0x6064,0,actual_position,OK,4,43646000A0F02600,0x0026F0A0
OBJECT,7,4,0x607A,0,target_position,OK,4,437A600000000000,0x00000000
OBJECT,8,4,0x606C,0,actual_velocity,BACKEND_ERROR,0,,,,,raw_unverified,0x00000000
TWAI_DIAG,attempts=8,successes=7,failure=TX_CALLBACK_FAILED,callback_drops=0,error_events=1,error_trace_drops=0,tx_queue_free=4
TWAI_LAST_TX,id=604,dlc=8,data=406C600000000000,submit_rc=ESP_OK(0x0),submit_us=12633042,submit_return_us=12633061,callback_received=1,callback_success=0,frame_matches=1,callback_us=12633205,wait_return_us=12633235
TWAI_BUS_ERROR,t_us=12633193,flags=0x00000010,arb_lost=0,bit_err=0,form_err=0,stuff_err=0,ack_err=1
D03 ACQUISITION: FAIL/STOPPED
D03 SCOPE: D05 PREFLIGHT
```
