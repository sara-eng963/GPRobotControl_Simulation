# J6 coverage against Sara’s original inventory

Inventory pinned to `0a7918807e034129e9f0c3e9170582d4cfef2864`. All 132 original entries retained; no historical verdict overwritten. A PASS applies only to the scope named here. A later failure does not erase a different earlier bounded PASS.

Counts: Batch 1=28; Batch 2=38; Batch 3=41; Batch 4=25. The old runbook’s 115-entry historical table describes an earlier revision, not this JSON.

## Batch 1

| ID | J6 assessment | Evidence / limit |
|---|---|---|
| PROD-identity | PASS — one bounded run | Same 17-request DPROD run, not four separate experiments. Startup 10/11; heartbeat 1000ms differs from 100ms. |
| PROD-startup | REVIEW | Same 17-request DPROD run, not four separate experiments. Startup 10/11; heartbeat 1000ms differs from 100ms. |
| PROD-feedback | PASS — one bounded run | Same 17-request DPROD run, not four separate experiments. Startup 10/11; heartbeat 1000ms differs from 100ms. |
| PROD-heartbeat | PASS — one bounded run | Same 17-request DPROD run, not four separate experiments. Startup 10/11; heartbeat 1000ms differs from 100ms. |
| D01 | PASS — initialization scope | Standalone D01 J6 audit: no applicationTX; does not validate motor link |
| D05-d | FAIL / historical values available | 3/23 strict campaign acquired; historical 23 objects across separate diagnostics are not contiguous PASS |
| D03-cold | PARTIAL / provenance REVIEW | Cold-labelled snapshots and recovered 17known reads; actual full cold provenance not independently certified |
| D02 | FAIL | Postrepair 4/5,32/33,24/25 ACK; statusonly 7/8 BIT; prior failures retained |
| D03-r | PASS — historical acquisition only | Original 11/11 clean map acquisition; later repaired type 255; PREOPrestore type 1; DPROD reconfirmation |
| D03-a | PASS — historical acquisition only | Original all-PDO acquisition clean; functionalPDO behavior not certified |
| D03-p | PARTIAL original / equivalent values acquired | Original v 8/9/currentACK; originalp 8/9 attempted currentACK; CH10-V9/9 after recoveredACK and CH11-P14/14 clean. Individual original selector verdicts not established. |
| D03-v | PARTIAL original / equivalent values acquired | Original v 8/9/currentACK; originalp 8/9 attempted currentACK; CH10-V9/9 after recoveredACK and CH11-P14/14 clean. Individual original selector verdicts not established. |
| D03-1 | PARTIAL original / equivalent values acquired | Original v 8/9/currentACK; originalp 8/9 attempted currentACK; CH10-V9/9 after recoveredACK and CH11-P14/14 clean. Individual original selector verdicts not established. |
| D03-2 | PARTIAL original / equivalent values acquired | Original v 8/9/currentACK; originalp 8/9 attempted currentACK; CH10-V9/9 after recoveredACK and CH11-P14/14 clean. Individual original selector verdicts not established. |
| D03-3 | PARTIAL original / equivalent values acquired | Original v 8/9/currentACK; originalp 8/9 attempted currentACK; CH10-V9/9 after recoveredACK and CH11-P14/14 clean. Individual original selector verdicts not established. |
| D03-4 | PARTIAL original / equivalent values acquired | Original v 8/9/currentACK; originalp 8/9 attempted currentACK; CH10-V9/9 after recoveredACK and CH11-P14/14 clean. Individual original selector verdicts not established. |
| D03-5 | PARTIAL original / equivalent values acquired | Original v 8/9/currentACK; originalp 8/9 attempted currentACK; CH10-V9/9 after recoveredACK and CH11-P14/14 clean. Individual original selector verdicts not established. |
| D03-6 | PARTIAL original / equivalent values acquired | Original v 8/9/currentACK; originalp 8/9 attempted currentACK; CH10-V9/9 after recoveredACK and CH11-P14/14 clean. Individual original selector verdicts not established. |
| D03-7 | PARTIAL original / equivalent values acquired | Original v 8/9/currentACK; originalp 8/9 attempted currentACK; CH10-V9/9 after recoveredACK and CH11-P14/14 clean. Individual original selector verdicts not established. |
| D03-8 | PASS — historical acquisition only | TPDO4 inhibit raw 0 width 2 |
| D03-9 | PASS — historical acquisition only | TPDO4 eventtimer raw 0 width 2, supplemental excerpt same run |
| D03-extra | PASS — historical acquisition only | Original 8/8 clean; physical interpretation remains review |
| D06-c | FAIL original / later recovery PARTIAL | Original setup1/2 and0/16 samples; separate late recovery7/16 samples,45 valid uploads, five ACKs and budget stop. Different pacing; no calibration or original PASS. |
| D03-s | INCOMPLETE / FAIL | Historical 29/35 acquired then 2620 timeout; latest 14/15 ends 2600ACK |
| D03-mode | INCOMPLETE / FAIL | 6061 response timeout with successfulTX, operational and PREOP observations; no abort |
| D03-limit | INCOMPLETE / FAIL | 2620 response timeout; no maximum limit established |
| D04 | FAIL latest / historical observation REVIEW | Latest 4/5setup thenACK; older 10s window had noTPDO4 and latch 02; preserve both |
| 2A-UI | PARTIAL / MANUAL REVIEW | VendorUI baseline historical; exact label/unique identity/scales/physical limits incomplete |

## Batch 2

| ID | J6 assessment | Evidence / limit |
|---|---|---|
| 2A-entry | BLOCKED / NOT QUALIFIED | Historical snapshots do not establish a fresh complete original 23-object entry on currentJ6; J2profile permissions not inherited |
| D04B | PARTIAL / equivalent evidence; original acceptance not promoted | Equivalent RPDO4 type 1 restoration ACK+readback verified; not whole original D04B procedure |
| D04C | PARTIAL / equivalent evidence; original acceptance not promoted | Producer 100ms verified historically; latest 1000ms. No current commissioned-profilePASS |
| D04-fast | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D04D | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D04E | PARTIAL / equivalent evidence; original acceptance not promoted | 120s postrepair passivePASS; no original post-NMT-STOP acceptance demonstrated |
| D04F | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D04G | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D04H | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| 2B-entry | BLOCKED / NOT QUALIFIED | Historical snapshots do not establish a fresh complete original 23-object entry on currentJ6; J2profile permissions not inherited |
| D04I | PARTIAL / equivalent evidence; original acceptance not promoted | Original J6-adapted baseline failed 3/7, repeat 7reads+failedNMT; CH12 functional 23known+2silent probes, recoveredACK, PREOP verified |
| D04J | PARTIAL / equivalent evidence; original acceptance not promoted | Requestedmode 7 write/readback recorded; actual 6061 unverified; CH13 first runACK and continuation timeout |
| D04K | PARTIAL / equivalent evidence; original acceptance not promoted | CH13 continuation 45known+2writes, profile functionally verified; oneACKrecovery, J6consumer 1000ms differs fromJ2 |
| D03-abort | PARTIAL / equivalent evidence; original acceptance not promoted | Invalididentitysubindex 1018:05 silence observed, no explicitunsupportedabort; original characterization incomplete |
| D03-modes | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D03-recover | PARTIAL / equivalent evidence; original acceptance not promoted | CH08 invalid 1018:05 timeout+quarantine+known readback; oneACKrecovery; exact state differs fromJ2 |
| D04L | PARTIAL / equivalent evidence; original acceptance not promoted | Original 8/9 noHB thenACK; CH14train 12/30 beforeACK. Unplanned pure withdrawal observed~1.020–1.093s, not complete original chain |
| D04M | PARTIAL / equivalent evidence; original acceptance not promoted | Original stable 04 alarm 0020 readback 4/4 clean; CH14M bitFAIL and recovered diagnostic runs retained; physical stopping unmeasured |
| D04N | PARTIAL / equivalent evidence; original acceptance not promoted | Original 2/8 beforeHB thenACK; CH14N clean 24reads+30HB equivalent once; other trains failed. J6adapted 1000ms, not latest full original J2planning expansion |
| 2C-entry | BLOCKED / NOT QUALIFIED | Historical snapshots do not establish a fresh complete original 23-object entry on currentJ6; J2profile permissions not inherited |
| D05-p | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D05-r | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D05-t | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D05-k | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D05-a | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D05-o | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D05-g | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D05-s | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D05-m | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D05-v | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-i | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-c | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-n | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-v | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-A | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-a | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-p | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| 2A-PERSISTENCE | PARTIAL / equivalent evidence; original acceptance not promoted | Actual power interruption then type 255 observed after earlier type 1; save/persistence matrix and all reset types not certified |

## Batch 3

| ID | J6 assessment | Evidence / limit |
|---|---|---|
| DREG3R-entry | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| DREG3R-paired | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| DREG3R-stress | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D07-r | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D07-x | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D07-y | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D07-z | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-t | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-b | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-z | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-u | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-AS | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-AT | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-AF | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-AR | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-K | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-KA | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-KP | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-KT | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-G | PARTIAL equivalent watchdog observations | CH14 no-SDO versusSDO withdrawal observations, interrupted control; no exact internalexpiry or physicalstop proof |
| D08-GP | PARTIAL equivalent watchdog observations | CH14 no-SDO versusSDO withdrawal observations, interrupted control; no exact internalexpiry or physicalstop proof |
| D08-RH | BLOCKED / NOT QUALIFIED | No complete original J6 acceptance evidence identified; do not inherit J2 PASS |
| D08-x | Equivalent diagnostic PASS; original row not independently certified | DECC-X expected noACK withD9 andTEC8; not normalexternaltransportPASS |
| D08-y | PASS — isolated self-reception | 12000/12000 selftestloopback; remoteACK path untested |
| D08-o | BLOCKED / NOT QUALIFIED | Normalexternalpeer fixture not available historically; no secondESP32 assumed |
| D08-e | BLOCKED / NOT QUALIFIED | Normalexternalpeer fixture not available historically; no secondESP32 assumed |
| D08-l | BLOCKED / NOT QUALIFIED | Normalexternalpeer fixture not available historically; no secondESP32 assumed |
| D08-f | BLOCKED / NOT QUALIFIED | Normalexternalpeer fixture not available historically; no secondESP32 assumed |
| D08-offline-s | PASS — offline firmware scope | OneDREG3O campaign 8cases 144internalcriteria; counts per pinned parser, no physicalCAN |
| D08-offline-h | PASS — offline firmware scope | OneDREG3O campaign 8cases 144internalcriteria; counts per pinned parser, no physicalCAN |
| D08-offline-q | PASS — offline firmware scope | OneDREG3O campaign 8cases 144internalcriteria; counts per pinned parser, no physicalCAN |
| D08-offline-j | PASS — offline firmware scope | OneDREG3O campaign 8cases 144internalcriteria; counts per pinned parser, no physicalCAN |
| D08-offline-r | PASS — offline firmware scope | OneDREG3O campaign 8cases 144internalcriteria; counts per pinned parser, no physicalCAN |
| D05-offline-x | PASS — offline firmware scope | OneDREG3O campaign 8cases 144internalcriteria; counts per pinned parser, no physicalCAN |
| D05-offline-y | PASS — offline firmware scope | OneDREG3O campaign 8cases 144internalcriteria; counts per pinned parser, no physicalCAN |
| D05-offline-w | PASS — offline firmware scope | OneDREG3O campaign 8cases 144internalcriteria; counts per pinned parser, no physicalCAN |
| HOST-test_d 06_profile.py | PASS — offline host scope | Original four host scripts reportedPASS inWSL; full childlogs unavailable; no physicalCAN |
| HOST-test_d 06_move.py | PASS — offline host scope | Original four host scripts reportedPASS inWSL; full childlogs unavailable; no physicalCAN |
| HOST-test_timed_arbitration.py | PASS — offline host scope | Original four host scripts reportedPASS inWSL; full childlogs unavailable; no physicalCAN |
| HOST-test_wl_integration.py | PASS — offline host scope | Original four host scripts reportedPASS inWSL; full childlogs unavailable; no physicalCAN |
| D13.01 | MANUAL / NOT INDEPENDENTLY VERIFIED | Operator cutoff/inhibition confirmations historical; movingstop and safety-rated shutdown not established |

## Batch 4

| ID | J6 assessment | Evidence / limit |
|---|---|---|
| DREG4P | FAIL | EntryPASS;22/16000workload then 6078ACK; fencefail 0 |
| DREG4K | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| DREG4W | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| DREG4V-reversal | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| DREG4V-continuous | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| DREG4V-live | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| D08-W | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| D08-W100 | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| D08-WV | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| D08-WC | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| D08-WL | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| D08-WA | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| D06-m | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| D07-m | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| D08-m | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| D09 | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| D10 | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| D11 | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| D12 | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| PHYSICAL-CALIBRATION | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| PHYSICAL-NORMAL-STOP | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| PHYSICAL-500HZ-POSITION | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| PHYSICAL-RESTART-INHIBIT | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| PHYSICAL-FAULT-STOP | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |
| SIX-AXIS | BLOCKED / NOT QUALIFIED | No J6 motion/active-mode/group qualification; software locks and independent unit calibration remain; no J2 motion permissions inherited |

See [regression_coverage.csv](regression_coverage.csv) for every original acceptance criterion, original inventory mode, per-row references and next gate.
