# J6 DREG4P hardware result — 2026-12-15

Related: [build/preflight review](J6_DREG4P_BUILD_REVIEW_2026-12-15.md), [transport investigation](J6_TRANSPORT_INVESTIGATION_2026-12-15.md). Intended Sara source 0a7918807e034129e9f0c3e9170582d4cfef2864 in separate worktree. Actual local HEAD/ELF hash/cache output and measured supply/termination not supplied with this excerpt. Banner confirms joint6/node6 and fence enabled. Prior build passed. No claim of physical safety or complete raw log archive.

## Operator console excerpt (verbatim terminal result; repeated READY lines omitted)
```text
REG4P_READY,joint=6,node=6
REG4P_RESULT,ENTRY,PASS,reason=NONE
D2D_TX_FENCE,enabled=1,before=37,after=37,fail=0
D2D_ERROR_SUMMARY,events=1,trace_drops=0
D2D_BUS_ERROR,t_us=19585517,flags=00000010,arb_lost=0,bit_err=0,form_err=0,stuff_err=0,ack_err=1
D2D_ARB,recovered=0,last_us=0
REG4P_RESULT,W_FEEDBACK_ORDER,FAIL,groups=2,reads=22,max_read_us=347,max_group_us=2814
REG4P_LAST_TX,stage=4,id=606,index=6078
REG4P_END,STOPPED,tec=8,rec=0,errors=1,drops=0,arb=0,quiet=1,reason=REG4_TIMED_TX
No motion release; read-only traffic only, no controller heartbeat TX.
I (19908) main_task: Returned from app_main()
```

## Interpretation
- Entry PASS establishes accepted read-only disabled snapshot, stable heartbeat and supported widths for the required entry objects at this instant, not physical torque inhibition. Actual entry values not printed.
- Workload 22/16000 valid: two complete eight-read groups plus six reads of group3; next 6078 (actual current) upload failed. The previous two groups included valid 6078 and 6079 responses, so an unsupported 6078 object is not supported as the failure explanation. No response value or calibrated current/voltage inferred.
- In pinned [timed backend](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/0a7918807e034129e9f0c3e9170582d4cfef2864/Firmware/ESP32/Tests/ESP32_Motor_Testing/main/d2d_timed.c), stage4 is matched path unsuccessful callback after fence checks; event flag10 and TEC8 are consistent with ACK failure. 37 pre/post fences include failed TX; they are not 37 successful transfers. No fence failure, arbitration recovery or error-trace drops. quiet=1 indicates successful local TWAI disable, not independently verified bus silence or physical stop.
- Max observed individual read 347us (22 workload samples); completed group max2814us (2 groups); both are software-observed. Sara J2 16000 reads max422us and 2000 groups max2934us, clean run. Different sample counts, no speed ranking or 500Hz qualification. DREG4P has 8ms individual read deadline, not a 2ms group deadline.
- Same ACK error mechanism now observed using standard shared backend, independent CH backend, and timed shared backend. All use ESP32 TWAI and same physical setup, so common driver/peripheral/electrical or motor-side causes remain possible. TX buffer fence or backend replacement alone not a demonstrated cure. Do not add ACK retries to production path.
- Verdict: entry PASS; workload FAIL/INCOMPLETE; strict transport FAIL; motion BLOCKED.

## Next distinct discriminator — D08-Y isolated self-reception stress
Reviewed [Sara D08.c](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/0a7918807e034129e9f0c3e9170582d4cfef2864/Firmware/ESP32/Tests/ESP32_Motor_Testing/main/D08.c) y_loopback_test and selector. Test 12000 frames with actual timed TX/RX callbacks, exact echo checks and error counters: first 4000 at 2ms, next 4000 at 1ms, final 4000 back-to-back with periodic yield. 8ms per-frame deadline, self-test/loopback, no remote ACK requirement. Different from one DACKL probe on connected J6. No actuator needed.
**Mandatory:** all motor power OFF and motor CAN physically disconnected; no actuator or other active node attached; correctly terminated isolated ESP32/transceiver bus. Deenergize before wiring changes. If cannot establish isolated terminated setup, test BLOCKED. Never run synthetic loopback with connected motor.
Separate build in Sara worktree:
```powershell
idf.py -B build_isolated_j6 -DTEST=D08 -DTEST_JOINT=6 -DTEST_NODE=6 -DD2D_TX_IDLE_FENCE=ON -DTWAI_DIAG_SAMPLE_PERMILL=0 -DTWAI_DIAG_TX_FENCE=OFF -p COM3 build flash monitor
```
Select lowercase y then uppercase Y at isolation confirmation (Enter after each). Verify correct firmware/banner. Expect D08_Y_END PASS, completed12000 expected12000, TEC/REC/errors/drops0, quiet1, fence fail0, trace drops0, arbitration recovered0. Preserve complete log; no retry on fail. A clean run supports local path under self-test workload but does not exclude normal-mode ACK detection or connected-bus faults; a fail isolates a reproducible fault without motor but does not uniquely attribute to silicon, driver, transceiver or termination. Consider two-board D08-O only if both ESP32/transceiver sets and isolated termination are available, after review. No further unchanged powered trials, configuration writes, heartbeat restoration, CH14P or motion until transport review. Offline common scheduling/containment work may proceed. Test NOT RUN at this commit.
