# CH15 hardware result — 2026-12-15

Related [plan](J6_CH15_READ_ONLY_PLAN_2026-12-15.md), [build verification](J6_CH15_BUILD_VERIFICATION_2026-12-15.md), [parameter matrix](J6_PARAMETER_EVIDENCE_MATRIX_2026-12-15.md).

## Operator-supplied terminal excerpt
```text
CH_ATTEMPT,10,1,submit=ESP_OK
CH_TX_DONE,10,1,ok=1,match=1,us=26453508
CH_HEALTH,AFTER_TX,state=0,tec=0,rec=0,bus=1,events=1,rx_drop=0,callback_drop=0,error_drop=0,tx_free=1
CH_FRAME,10,RX,26453654,586,8,4B1C260000000000
CH_OBJECT,10,0x261C,0,width=2,value=0x00000000,abort=0x00000000,attempts=1,elapsed_us=60000
CH15_PARAMETER,0x261C,0,synchronization_setting,width=2,value=0x00000000,raw=0
CH_HEALTH,FINAL,state=0,tec=0,rec=0,bus=1,events=1,rx_drop=0,callback_drop=0,error_drop=0,tx_free=1
CH_EXTENDED,bit_errors=0,bit_recovered=0,expected_timeouts=0
CH_SUMMARY,logical=10,attempts=11,tx_success=10,valid=10,optional_aborts=0,first=9,recovered=1,ack_errors=1,other_failures=0,max_us=140006,reason=NONE
CH15_RESULT,entry=5/5,parameters=5/5,acquisition=COMPLETE,strict_transport=FAIL,local_reason=NONE,transport_reason=NONE,motion=BLOCKED
No further application TX. Preserve partial values. No automatic retry of session or motion release.
I (27796) main_task: Returned from app_main()
```

## Assessment
Entry 5/5 and acquisition 5/5 COMPLETE as reported; strict transport FAIL due to one ACK error; one recovered read, nine first-attempt, eleven physical TX attempts, ten valid reads, no reported bit/other errors, zero final TEC/REC/drop counters, bus/events1. Max logical elapsed 140.006ms (~70x 2ms target), includes software pacing/observation, not wire latency. Not transport qualification, not permission for motion. No automatic session restart reported. Intended warm power history per prior user instruction; actual power continuity, fixture and full boot/ELF/raw recovery trace not independently confirmed in excerpt.

## Parameter evidence update
261C:00 width2 raw0 explicitly verified in this excerpt, matched reply 586#4B1C260000000000. 260A,260B,6081,6083 all acquired according to summary but numerical readbacks not included; do not invent values or infer physical synchronization semantics from raw0 alone. Directly inspected historical D05-d coverage increases from 13/23 to 14/23. Four numerical targets pending earlier CH15_PARAMETER lines, not a new motor test. Exact ACK location and guard evidence also not included. Request complete CH15 log or four missing lines and CH_ERROR/CH_RETRY_ALLOWED; retain current run. Do not repeat successful CH15 just to recover missing transcript. Next planned read-only feedback counterpart CH06-V (menu7) after reviewing full parameter log and actual state/provenance; reuse strict acquisition evidence if already available. No state changes, motion or production qualification. No firmware changes in this record.
