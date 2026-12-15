# J6 DECC-R connected result — 2026-12-15

Related [isolated control](J6_DECC_X_ISOLATED_RESULT_2026-12-15.md), [build](J6_DECC_BUILD_RESULT_2026-12-15.md), [DACKN](J6_DACKN_HARDWARE_RESULT_2026-12-15.md), [DACKS](J6_DACKS_HARDWARE_RESULT_2026-12-15.md). Operator reconnected J6 and ran R. Same DECC image intended; connected excerpt omits boot, entry, and sequences1–17; full connected ELF/config/entry logs and independent physical measurements not supplied. Final counters report 41 successes. Scope only J6, no writes or commanded motion.

## Supplied evidence
Sequences18–41 each reported tx_ok=1, matched=1, other_sdo=0, rx_error=0, unexpected=0; id586 DLC8 with expedited position upload prefix 43646000. The reported low payload bytes 5B/5A/59 correspond to raw position 1714523/1714522/1714521 (not calibrated motion). Visible sequence start spacing120 or130ms (not exact100ms), TX call duration186–206us. Dequeue timestamps are application times, not wire response latency. Final evidence verbatim:
```text
DECC_MATCHED_REPLY,seq=41,dequeue_us=11903027,id=586,dlc=8,data=4364600059291A00
DECC_READ,seq=41,start_us=11893026,return_us=11893212,tx_ok=1,matched=1,other_sdo=0,rx_error=0,unexpected=0
DECC_READ,seq=42,start_us=12013026,return_us=12013248,tx_ok=0,matched=0,other_sdo=0,rx_error=0,unexpected=0
DECC_END,attempted=42,valid=41,failed_tx=1,reply_after_failed=0,reason=TX_FAILED_OBSERVATION_COMPLETE
State: 0
TEC: 8
REC: 0
Bus errors: 1
RX drops: 0
TX blocked: YES
TWAI_DIAG,attempts=42,successes=41,failure=TX_CALLBACK_FAILED,callback_drops=0,error_events=1,error_trace_drops=0,tx_queue_free=4
TWAI_LAST_TX,id=606,dlc=8,data=4064600000000000,submit_rc=ESP_OK(0x0),submit_us=12013033,submit_return_us=12013044,callback_received=1,callback_success=0,frame_matches=1,callback_us=12013211,wait_return_us=12013247
TWAI_BUS_ERROR,t_us=12013191,flags=0x00000010,arb_lost=0,bit_err=0,form_err=0,stuff_err=0,ack_err=1
DECC_CAPTURE,total=1,stored=1,overflow=0
DECC_EVENT,seq=1,ecc_valid=1,ecc=0xD9,type=3,dir=0,seg=25,reset_requested=0,arb=0
No further application TX. Diagnostic only; no motion release.
I (12387) main_task: Returned from app_main()
```

## Analysis
Strict transport FAIL: 41/222 valid, failed attempt42. One correlated failed callback and one pure ACK error; ECC reconstructed 0xD9 = OTHER(3), TX(0), ACK_SLOT(25). Same classification as deliberately isolated DECC-X. Error at application start+165us, callback+185us, send returned+222us. No matching SDO within post-return observation window; no RX/callback/trace drops reported. HAL reset requested flag zero for this event, not proof no reset ever occurred in previous experiments. The sender did not detect a dominant ACK at the expected slot; cannot determine whether motor rejected frame, failed to drive ACK, or ESP32/transceiver failed to receive/sample ACK. No waveform data or independent normal-mode peer. DACKS previously failed with bit error despite no ACK requirement; not localized by this run. Longer run than DACKN is not evidence of a fix or improved reliability, especially with changed instrumentation and power history. No statistical failure-rate estimate from first-fault-stopped samples. D08-Y isolated self reception passed, does not qualify normal-mode external path. No evidence that peripheral reset explains this particular fault.

## Decision
Current ECC localization goal achieved; normal ACK qualification remains FAIL/OPEN, electrical root cause unresolved. Stop unchanged ACK repeats and do not use bypass in production. No second ESP32 or oscilloscope available; D08-O blocked, other motors kept separate per operator preference. A separate isolated normal-ACK peer or simultaneous TX/RX/CAN waveform measurement would discriminate physical origin; a separately approved J4/J5 comparison may help identify unit-specific versus shared-path behavior but not prove cause. ECC capture of a bit error in a matched self-test variant remains optional if needed, not automatic next test. Prioritize offline adaptation of Sara's automated read-only regression campaign with per-unit manifests, evidence reuse, strict first-fault gating, and explicit blocked results; do not start powered regression through unresolved transport fault or inherit J2-specific writes/motion. CH14P, heartbeat restoration, state writes, motion and 500Hz six-axis qualification remain blocked. Use non-instrumented normal ACK images for eventual acceptance; diagnostic overlay excluded. Preserve full serial logs locally when available. No additional source changes or hardware runs authorized by this record.
