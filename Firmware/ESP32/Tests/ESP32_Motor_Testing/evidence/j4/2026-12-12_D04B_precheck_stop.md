# D04B precheck transmission failure

D04B precheck stopped, no configuration write attempted. J4 node4, ESP-IDF6.1.1 COM3 ELF cb7453d29; build and flash verified, binary0x2b580. Four valid uploads 2615=4,6040=2,6041=0414,260E=0. Fifth request6060 read failed: ESP_OK submit, matching unsuccessful TX callback, bit error flag0x02 (ACK flag0), TEC8 REC0 bus errors1 RX drops0 TX blocked YES, callback/error trace drops0. No RPDO4 mapping precheck or write reached; firmware explicitly precheck did not authorize write. No SDO writes in this run. Crystal estimate warning41.01 normalized40MHz noted, not established clock fault. Current shared tip6445c7ea1f1f887604a636c992484af91382178d unchanged; exact tested Git hashes not supplied. RPDO4 last observed255, consumer timeout1000ms, producer1000ms. D04C requires consumer already2000 and RPDO4 type1; D04K prerequisites not met. Configuration attempt blocked by recurring transport errors; recommend independent vendor adapter read/verify and approved guarded configuration, no save or motion, disconnect ESP32 while vendor active. Do not bypass prechecks or auto-retry. D02 remains FAIL.

Selected console excerpt:
```text
READ,0x2615,0,2,0x00000004
READ,0x6040,0,2,0x00000002
READ,0x6041,0,2,0x00000414
READ,0x260E,0,2,0x00000000
FRAME,9193901,TX_REQUEST,0x604,8,4060600000000000
TWAI_DIAG,attempts=5,successes=4,failure=TX_CALLBACK_FAILED,callback_drops=0,error_events=1,error_trace_drops=0,tx_queue_free=4
TWAI_LAST_TX,id=604,dlc=8,data=4060600000000000,submit_rc=ESP_OK(0x0),submit_us=9198329,submit_return_us=9198336,callback_received=1,callback_success=0,frame_matches=1,callback_us=9198413,wait_return_us=9198440
TWAI_BUS_ERROR,t_us=9198397,flags=0x00000002,arb_lost=0,bit_err=1,form_err=0,stuff_err=0,ack_err=0
D04B STOPPED: precheck did not authorize write; no retries. Verify configuration independently. No motion authorized.
```
