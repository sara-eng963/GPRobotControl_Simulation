# Saved source captures cross-check

These are selected evidence lines from the saved source files read during this investigation. They corroborate existing records; they are not additional runs. Empty result-line selections identify source/build exports rather than runtime results. Duplicate terminal prefixes across uploads are not counted again. Read evidence_access.md for reconciliation.

## Pasted text(20261215-111618).txt

Source: https://chatgpt.com/library?file_id=libfile_ec2943c4d884819180676bd667cb08eb&account_id=personal
Read lines 1–398; has_more=false. Terminal text is a supplied excerpt, not necessarily a complete serial file.

> I (191) app_init: ELF file SHA256:  10448db5b...
> RESTORE_BEFORE,type=255
> RESTORE_AFTER,type=1,state=PREOP,write_ack=1
> CH_SUMMARY,logical=36,attempts=36,tx_success=36,valid=36,optional_aborts=0,first=36,recovered=0,ack_errors=0,other_failures=0,max_us=60004,reason=NONE
> RESTORE_RESULT,VERIFIED,reason=NONE,motion=BLOCKED,no_automatic_restart=1

## Pasted text(20261215-083946).txt

Source: https://chatgpt.com/library?file_id=libfile_180654a0efc48191bca2bcad4dcad2a2&account_id=personal
Read lines 1–324; has_more=false. Terminal text is a supplied excerpt, not necessarily a complete serial file.



## Pasted text(20261215-092842).txt

Source: https://chatgpt.com/library?file_id=libfile_e93bf73bdf1c819192a57ccfe08b2c6c&account_id=personal
Read lines 1–619; has_more=false. Terminal text is a supplied excerpt, not necessarily a complete serial file.

> TWAI_DIAG,attempts=15,successes=14,failure=TX_CALLBACK_FAILED,callback_drops=0,error_events=1,error_trace_drops=0,tx_queue_free=4
> TWAI_BUS_ERROR,t_us=1683367,flags=0x00000010,arb_lost=0,bit_err=0,form_err=0,stuff_err=0,ack_err=1
> SUMMARY,valid=14,optional_unsupported=0,errors=1,tpdo_seen=32,tpdo_logged=32,other=2
> REG_RESULT,D03-s,FAIL,Nonzero or missing CAN counter: TEC
> (venv) PS C:\j6params> Select-String -Path .\main\ch01.c -Pattern "CH15_RESULT"
> main\ch01.c:60:    printf("CH15_RESULT,entry=%u/5,parameters=%u/5,acquisition=%s,strict_tra
> I (190) app_init: ELF file SHA256:  7583b490b...
> CH_SUMMARY,logical=10,attempts=11,tx_success=10,valid=10,optional_aborts=0,first=9,recovered=1,ack_errors=1,other_failures=0,max_us=140006,reason=NONE
> CH15_RESULT,entry=5/5,parameters=5/5,acquisition=COMPLETE,strict_transport=FAIL,local_reason=NONE,transport_reason=NONE,motion=BLOCKED

## Pasted text(20261215-073207).txt

Source: https://chatgpt.com/library?file_id=libfile_433fda3503d8819186ec5ab0508c5b93&account_id=personal
Read lines 1–546; has_more=false. Terminal text is a supplied excerpt, not necessarily a complete serial file.

> TWAI_DIAG,attempts=20,successes=19,failure=TX_CALLBACK_FAILED,callback_drops=0,error_events=2,error_trace_drops=0,tx_queue_free=4
> TWAI_BUS_ERROR,t_us=7499338,flags=0x00000004,arb_lost=0,bit_err=0,form_err=1,stuff_err=0,ack_err=0
> TWAI_BUS_ERROR,t_us=7913262,flags=0x00000010,arb_lost=0,bit_err=0,form_err=0,stuff_err=0,ack_err=1
> I (190) app_init: ELF file SHA256:  2a9b17dee...

## Pasted text(20261215-103544).txt

Source: https://chatgpt.com/library?file_id=libfile_bba73cc7282c8191b48b13ce52f36c34&account_id=personal
Read lines 1–275; has_more=false. Terminal text is a supplied excerpt, not necessarily a complete serial file.

> CH_D03_RESULT,acquisition=COMPLETE,valid=18,optional_unsupported=0,map_check=MATCH
> CH_SUMMARY,logical=18,attempts=18,tx_success=18,valid=18,optional_aborts=0,first=18,recovered=0,ack_errors=0,other_failures=0,max_us=60000,reason=NONE
> RREG_RESULT,PDO4-verify,acquisition=COMPLETE,strict_transport=NO_TX_ERRORS_OBSERVED,motion=BLOCKED
> I (190) app_init: ELF file SHA256:  3b47def32...
> CH_D03_RESULT,acquisition=COMPLETE,valid=8,optional_unsupported=0,map_check=NOT_RUN
> CH_SUMMARY,logical=8,attempts=8,tx_success=8,valid=8,optional_aborts=0,first=8,recovered=0,ack_errors=0,other_failures=0,max_us=60003,reason=NONE
> RREG_RESULT,TPDO4-timers,acquisition=COMPLETE,strict_transport=NO_TX_ERRORS_OBSERVED,motion=BLOCKED
> I (191) app_init: ELF file SHA256:  3b47def32...
> CH_STOP,CH12_NO_FRESH_HEARTBEAT
> CH_D03_RESULT,acquisition=INCOMPLETE,valid=0,optional_unsupported=0,map_check=NOT_RUN
> CH_SUMMARY,logical=0,attempts=0,tx_success=0,valid=0,optional_aborts=0,first=0,recovered=0,ack_errors=0,other_failures=0,max_us=0,reason=CH12_NO_FRESH_HEARTBEAT
> RREG_RESULT,D03-mode-display,acquisition=INCOMPLETE,strict_transport=NOT_QUALIFIED,motion=BLOCKED

## Pasted text(20261215-094323).txt

Source: https://chatgpt.com/library?file_id=libfile_6208c46cc7e881919516db430d398585&account_id=personal
Read lines 1–699; has_more=false. Terminal text is a supplied excerpt, not necessarily a complete serial file.

> CH_D03_RESULT,acquisition=COMPLETE,valid=9,optional_unsupported=0,map_check=NOT_RUN
> CH_SUMMARY,logical=9,attempts=9,tx_success=9,valid=9,optional_aborts=0,first=9,recovered=0,ack_errors=0,other_failures=0,max_us=60018,reason=NONE
> RREG_RESULT,D03-v,acquisition=COMPLETE,strict_transport=NO_TX_ERRORS_OBSERVED,motion=BLOCKED
> I (192) app_init: ELF file SHA256:  63930eae5...
> CH_D03_RESULT,acquisition=COMPLETE,valid=8,optional_unsupported=0,map_check=NOT_RUN
> CH_SUMMARY,logical=8,attempts=8,tx_success=8,valid=8,optional_aborts=0,first=8,recovered=0,ack_errors=0,other_failures=0,max_us=60021,reason=NONE
> RREG_RESULT,D03-extra,acquisition=COMPLETE,strict_transport=NO_TX_ERRORS_OBSERVED,motion=BLOCKED
> I (192) app_init: ELF file SHA256:  63930eae5...
> CH_D03_RESULT,acquisition=COMPLETE,valid=14,optional_unsupported=0,map_check=NOT_RUN
> CH_SUMMARY,logical=14,attempts=15,tx_success=14,valid=14,optional_aborts=0,first=13,recovered=1,ack_errors=1,other_failures=0,max_us=140011,reason=NONE
> RREG_RESULT,D03-p,acquisition=COMPLETE,strict_transport=FAIL,motion=BLOCKED

## Pasted text(20261215-084617).txt

Source: https://chatgpt.com/library?file_id=libfile_a747788cd6f8819181e37873e291f040&account_id=personal
Read lines 1–219; has_more=false. Terminal text is a supplied excerpt, not necessarily a complete serial file.



## Pasted text(20261215-110857).txt

Source: https://chatgpt.com/library?file_id=libfile_5ec74bdf509081919b477bb73435e105&account_id=personal
Read lines 1–206; has_more=false. Terminal text is a supplied excerpt, not necessarily a complete serial file.

> I (191) app_init: ELF file SHA256:  3b47def32...
> CH_STOP,PREOP_BASELINE_MISMATCH
> CH_D03_RESULT,acquisition=INCOMPLETE,valid=6,optional_unsupported=0,map_check=NOT_RUN
> CH_SUMMARY,logical=6,attempts=6,tx_success=6,valid=6,optional_aborts=0,first=6,recovered=0,ack_errors=0,other_failures=0,max_us=60000,reason=PREOP_BASELINE_MISMATCH
> RREG_RESULT,PDO4-verify,acquisition=INCOMPLETE,strict_transport=NOT_QUALIFIED,motion=BLOCKED

## Pasted text(20261215-094700).txt

Source: https://chatgpt.com/library?file_id=libfile_da2b86715f2c8191988283fd002f6334&account_id=personal
Read lines 1–390; has_more=false. Terminal text is a supplied excerpt, not necessarily a complete serial file.

> CH_D03_RESULT,acquisition=COMPLETE,valid=9,optional_unsupported=0,map_check=NOT_RUN
> CH_SUMMARY,logical=9,attempts=9,tx_success=9,valid=9,optional_aborts=0,first=9,recovered=0,ack_errors=0,other_failures=0,max_us=60018,reason=NONE
> RREG_RESULT,D03-v,acquisition=COMPLETE,strict_transport=NO_TX_ERRORS_OBSERVED,motion=BLOCKED
> I (192) app_init: ELF file SHA256:  63930eae5...
> CH_D03_RESULT,acquisition=COMPLETE,valid=8,optional_unsupported=0,map_check=NOT_RUN
> CH_SUMMARY,logical=8,attempts=8,tx_success=8,valid=8,optional_aborts=0,first=8,recovered=0,ack_errors=0,other_failures=0,max_us=60021,reason=NONE
> RREG_RESULT,D03-extra,acquisition=COMPLETE,strict_transport=NO_TX_ERRORS_OBSERVED,motion=BLOCKED
> I (192) app_init: ELF file SHA256:  63930eae5...
> CH_D03_RESULT,acquisition=COMPLETE,valid=14,optional_unsupported=0,map_check=NOT_RUN
> CH_SUMMARY,logical=14,attempts=15,tx_success=14,valid=14,optional_aborts=0,first=13,recovered=1,ack_errors=1,other_failures=0,max_us=140011,reason=NONE
> RREG_RESULT,D03-p,acquisition=COMPLETE,strict_transport=FAIL,motion=BLOCKED

## Pasted text(20261215-095048).txt

Source: https://chatgpt.com/library?file_id=libfile_88b3f05887dc81919e7f13dc6a75fd52&account_id=personal
Read lines 1–414; has_more=false. Terminal text is a supplied excerpt, not necessarily a complete serial file.

> CH_D03_RESULT,acquisition=COMPLETE,valid=14,optional_unsupported=0,map_check=NOT_RUN
> CH_SUMMARY,logical=14,attempts=15,tx_success=14,valid=14,optional_aborts=0,first=13,recovered=1,ack_errors=1,other_failures=0,max_us=140011,reason=NONE
> RREG_RESULT,D03-p,acquisition=COMPLETE,strict_transport=FAIL,motion=BLOCKED
> CH_STOP,SDO_RESPONSE_TIMEOUT
> CH_D03_RESULT,acquisition=INCOMPLETE,valid=29,optional_unsupported=0,map_check=NOT_RUN
> CH_SUMMARY,logical=30,attempts=30,tx_success=30,valid=29,optional_aborts=0,first=29,recovered=0,ack_errors=0,other_failures=0,max_us=60022,reason=SDO_RESPONSE_TIMEOUT
> RREG_RESULT,D03-s,acquisition=INCOMPLETE,strict_transport=NOT_QUALIFIED,motion=BLOCKED

## Pasted text(20261215-100837).txt

Source: https://chatgpt.com/library?file_id=libfile_bdc1ae0741988191a1ecbb970d0d506a&account_id=personal
Read lines 1–170; has_more=false. Terminal text is a supplied excerpt, not necessarily a complete serial file.

> CH_STOP,SDO_RESPONSE_TIMEOUT
> CH_D03_RESULT,acquisition=INCOMPLETE,valid=29,optional_unsupported=0,map_check=NOT_RUN
> CH_SUMMARY,logical=30,attempts=30,tx_success=30,valid=29,optional_aborts=0,first=29,recovered=0,ack_errors=0,other_failures=0,max_us=60022,reason=SDO_RESPONSE_TIMEOUT
> RREG_RESULT,D03-s,acquisition=INCOMPLETE,strict_transport=NOT_QUALIFIED,motion=BLOCKED
> CH_D03_RESULT,acquisition=COMPLETE,valid=11,optional_unsupported=0,map_check=MISMATCH
> CH_SUMMARY,logical=11,attempts=11,tx_success=11,valid=11,optional_aborts=0,first=11,recovered=0,ack_errors=0,other_failures=0,max_us=60017,reason=NONE
> RREG_RESULT,D03-r,acquisition=COMPLETE,strict_transport=NO_TX_ERRORS_OBSERVED,motion=BLOCKED

## Pasted text(20261215-110514).txt

Source: https://chatgpt.com/library?file_id=libfile_1a66b516300081918be952df8b72aaaf&account_id=personal
Read lines 1–485; has_more=false. Terminal text is a supplied excerpt, not necessarily a complete serial file.

> CH_D03_RESULT,acquisition=COMPLETE,valid=11,optional_unsupported=0,map_check=MISMATCH
> CH_SUMMARY,logical=11,attempts=12,tx_success=11,valid=11,optional_aborts=0,first=10,recovered=1,ack_errors=1,other_failures=0,max_us=140011,reason=NONE
> RREG_RESULT,D03-r,acquisition=COMPLETE,strict_transport=FAIL,motion=BLOCKED
> I (192) app_init: ELF file SHA256:  b434d7d81...
> RESTORE_BEFORE,type=255
> CH_STOP,CH13_WRITE_COMPLETION_UNCONFIRMED_NO_REPLAY
> CH_SUMMARY,logical=36,attempts=36,tx_success=36,valid=36,optional_aborts=0,first=36,recovered=0,ack_errors=0,other_failures=1,max_us=60006,reason=CH13_WRITE_COMPLETION_UNCONFIRMED_NO_REPLAY
> RESTORE_RESULT,STOPPED,reason=CH13_WRITE_COMPLETION_UNCONFIRMED_NO_REPLAY,motion=BLOCKED,no_automatic_restart=1

## Pasted text(20261215-103349).txt

Source: https://chatgpt.com/library?file_id=libfile_9cbb47e6b9e881918e4b59c535fb3a51&account_id=personal
Read lines 1–395; has_more=false. Terminal text is a supplied excerpt, not necessarily a complete serial file.

> I (191) app_init: ELF file SHA256:  3b47def32...
> CH_D03_RESULT,acquisition=COMPLETE,valid=18,optional_unsupported=0,map_check=MATCH
> CH_SUMMARY,logical=18,attempts=18,tx_success=18,valid=18,optional_aborts=0,first=18,recovered=0,ack_errors=0,other_failures=0,max_us=60000,reason=NONE
> RREG_RESULT,PDO4-verify,acquisition=COMPLETE,strict_transport=NO_TX_ERRORS_OBSERVED,motion=BLOCKED
> I (190) app_init: ELF file SHA256:  3b47def32...
> CH_D03_RESULT,acquisition=COMPLETE,valid=8,optional_unsupported=0,map_check=NOT_RUN
> CH_SUMMARY,logical=8,attempts=8,tx_success=8,valid=8,optional_aborts=0,first=8,recovered=0,ack_errors=0,other_failures=0,max_us=60003,reason=NONE
> RREG_RESULT,TPDO4-timers,acquisition=COMPLETE,strict_transport=NO_TX_ERRORS_OBSERVED,motion=BLOCKED

## Pasted text(20261215-085447).txt

Source: https://chatgpt.com/library?file_id=libfile_8e80968b0e94819190f5e7ecc55e34cc&account_id=personal
Read lines 1–95; has_more=false. Terminal text is a supplied excerpt, not necessarily a complete serial file.



## Pasted text(20261215-071111).txt

Source: https://chatgpt.com/library?file_id=libfile_f1ce4a63666481919508922396908f4c&account_id=personal
Read lines 1–59; has_more=false. Terminal text is a supplied excerpt, not necessarily a complete serial file.


