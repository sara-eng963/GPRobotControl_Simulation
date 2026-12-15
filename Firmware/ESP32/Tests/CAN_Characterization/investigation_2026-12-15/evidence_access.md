# Evidence access, provenance and duplicate handling

## Inspected sources

| Source | Revision / scope |
|---|---|
| testing/j 4 repository | e 42e 71268bf 3dff 6aadf 4b 08d 874a 450755216ce; characterization results, J4/J5/J6 audits and J4 terminal excerpts |
| Sara original source/inventory |0a 7918807e 034129e 9f 0c 3e 9170582d 4cfef 2864; runbook,132-entry JSON, runner/parser, standard and timed transports, D02/D04/D06/DPROD and production master integration |
| Sara transport/system audits | Same pinned source, including J2 repaired wiring, clean stress, later moving ACK failure and ISR assertion |
| Official ESP-IDF6.1.1 |051e 4c 4eb 20346e 043cdd 47bc 388fde 75ff 8af 63; source-level review, not installed target build |
| Saved local SDK export | [TWAI_SDK_Review.txt](https://chatgpt.com/library?file_id=libfile_2bb5be359da081919dfc4d24b0b3f09b&account_id=personal); relevant installed source sections and LL/HAL definitions |
| Manufacturer source | [AVATAR M series Robot Joint Module_CANOPEN Mannual_v 1_6(1).pdf](https://chatgpt.com/library?file_id=libfile_0c6259feeb5c819190fb29cf3845c5d5&account_id=personal), all 32 pages read as text; actual unit firmware correspondence not certified |
| Electrical design | [Testing Electrical GP design.pdf](https://chatgpt.com/library?file_id=libfile_6bc468813bd88191b68e4deb90c103c9&account_id=personal); selected-module list: SN65HVD230, CAT5, two 120-ohm resistors. Drawing extraction does not establish the actual installed wiring. |
| Current operator statement |15-Dec: SN65HVD230 module,3.3V, disconnected CAN link reconnected. This establishes reported setup/repair, not independent voltage, continuity or waveform measurements. |

The Linux cloud workspace has no mounted copy of the user's Windows C: drive. Repository searches found no complete regression-results/session.serial collection for the requested runs. This means **not accessible here**, not missing on the user's PC. The one tracked older ESP32_A serial text file is unrelated to these J6 regressions and is not used to qualify them.

No new hardware or original regression tests were run. Later branch heads were not substituted for the requested baseline. Hashes in evidence_catalog.json authenticate inspected repository documents; a documentation commit hash is not the original tested firmware hash.

## Saved terminal captures independently cross-checked

See [saved_capture_crosscheck.md](saved_capture_crosscheck.md) for source links and selected result lines. All listed saved-file reads returned has_more=false. They are user-supplied terminal exports, not necessarily uninterrupted raw serial recordings.

| Capture timestamp,15-Dec | New evidence / treatment |
|---|---|
|073207| Standard-backend fenced TR02:19/20, ACK plus earlier form event; extended passive image ELF2a 9b 17dee. Corroborates transport record. |
|083946,084617| Installed SDK source excerpts; not motor trials. |
|085447| Build/component output; not an additional runtime PASS. |
|092842| Earlier D03-s 14/15 prefix plus CH15 full result:10valid/11attempts, one recovered ACK, ELF7583b 490b. CH15 numerical evidence is in the existing full-evidence record. |
|094323| RREG v 1 campaign: v 9/9, extra 8/8, p 14valid/15attempts with one recovered ACK; ELF63930eae 5. One campaign, three cases. |
|094700| Repeats the same v/extra/p sequence/timestamps. Not three additional cases. |
|095048| Repeated p prefix, blocked handshakes, then a new s snapshot:29valid/30TX and response timeout. |
|100837| Repeated s prefix/blocked handshake, then new clean r 11/11, map mismatch type 255. |
|103349| PRE-OP v 2.1: clean 18/18 verification and 8/8 timers, ELF3b 47def 32. |
|103544| Repeats those two clean results, then a new mode-display entry failure with zeroTX. Not two new clean trials. |
|110514| Postrepair r 11valid/12attempts with recovered ACK, then a separate restoration write completion unconfirmed; do not replay that write from this evidence. |
|110857| Six clean baseline reads, PREOP_BASELINE_MISMATCH before writing. |
|111618| Directly confirms clean PRE-OP restoration:36/36 first-attempt reads plus one separate write ACK/readback; ELF10448db 5b. |
|071111| Historical source/instruction text; not an additional measured experiment. |

The direct capture readings corroborate these original records; they do not convert missing full build/session provenance into known facts. DPROD and the latest postrepair D02/D06/D04 are still assessed from repository transcriptions rather than a newly located continuous raw monitor file.

## Duplicate rules

- DPROD clean-transport, mapping-confirmation and full-assessment documents describe one 17-request run.
- D06-c summary and detailed failure describe one run; use the detailed record.
- D04E traffic-return partial and final repaired-link totals describe one observation.
- Apparent identical D04E excerpts are not counted as separate runs without restart/provenance evidence. The repeated-silence summary is a grouped historical record, not a newly verified count of raw sessions.
- J4 partial/corrected post-configuration evidence is retained with correction context. Setup/UI notes are not automatically physical communication trials.
- J6 selector 9 timer supplemental text and full CH14N-B repeat trace extend their original rows; they are not new trials.
- RREG campaigns group cases; partial excerpts copied into later uploads do not increase acquisition totals.
- Source-design/build/preparation documents are catalogued but not treated as runtime acceptance. Pre-dispatch BLOCKED remains distinct from an executed FAIL.
- The experiment CSV is an evidence ledger, including grouped campaigns and blocked observations. Its number of rows is not a denominator for reliability, a count of all physical experiments ever performed, or a pooled cross-joint success rate.

## Windows artifacts still inaccessible

For each directory, recover existing files only; do not rerun a motor just to fill metadata. Build-only folders may legitimately have no serial evidence.

| Windows location | Evidence available here | Missing original artifacts / importance |
|---|---|---|
| C:\j 6params | CH15 full result and saved 092842 terminal | Original source/host fingerprints, report/session bytes, ELF/bin/config; establishes exact diagnostic build |
| C:\j 6rreg | v/extra/p/s/r terminal exports and result docs | Per-case report JSON, session.serial/log, runner/source hashes; reliable deduplication and full timestamps |
| C:\j 6preop | verification/timer exports; mode/limit and handshake summaries | Complete reset/READY traces, exact runner/firmware variants and terminal timeout traffic |
| C:\j 6restore | Postrepair write-unconfirmed terminal and prior result records | Exact pre-repair restore variant, write/ACK/error sequence, ELF/config; never infer a successful write from an attempted one |
| C:\j 6restorepreop |398-line clean restoration capture | Original raw serial/build/config/hash set; direct terminal result itself is corroborated |
| C:\j 6strict | Postrepair strict summary 4/5 | Boot/config, actual source, full request/RX/error timeline and physical power history |
| C:\j 6strictfence |32/33 summary and fence counters | Actual generated config/timing helper, full trace and binary metadata |
| C:\j 6strict 750 | Runtime 750/fence and full-sequence transcription 24/25 | Original capture/config/register/clock data; confirms whether timing was truly changed |
| C:\j 6status 750 |8-request transcription,7/8BIT | Local status-only source delta and full ELF/config; exact reproducible variation |
| C:\j 6prod |17ordered SDO and 11startup-check transcriptions | Continuous monitor/build/source metadata; clean path comparison beyond short summary |
| C:\j 6reg | D05-d/D03-s/D06-c/finalD04 result docs | All campaign report/session files; D06 path J6_node 6_20261215T120137Z, finalD04 J6_node 6_20261215T122818Z |
| C:\j 6offline | Eight-case offline firmware summary | Original DREG3O.log, report and build fingerprint;144criteria currently verified by pinned parser expectations, not a full raw recount |
| Main repository / Sara_Motor_Regression Windows worktrees | Pinned remote source snapshots | Actual local HEAD, dirty/untracked sources, stashes, build fingerprints and full local regression-results |
| Sara J2 raw results | Detailed pinned audits | Original panic backtrace/ELF, J2 electrical measurements and timestamped repaired/failed sessions |

Missing across comparisons: measured per-run supply/ripple, exact board/module revision, Rs circuit, cable/stub geometry, termination placement, isolated reference wiring, actual motor power/reset history, realized timing registers and on-wire evidence. The current operator statement closes module/supply-label/repair identity only.

## External references checked 15 December 2026

- [ESP-IDF6.1.1 guide](https://docs.espressif.com/projects/esp-idf/en/v6.1.1/esp32/api-reference/peripherals/twai.html): asynchronous ownership, modes and retries.
- [ESP-IDF6.1.1 release/source](https://github.com/espressif/esp-idf/releases/tag/v6.1.1): source pinned independently of the installed machine.
- [Espressif issue 19068](https://github.com/espressif/esp-idf/issues/19068) and [PR19375](https://github.com/espressif/esp-idf/pull/19375): specific lifecycle lead; open proposal, not a validated local fix. No applicable release note was found that establishes a cure for this captured ACK signature.
- [ESP32 v 3.1 errata](https://docs.espressif.com/projects/esp-chip-errata/en/latest/esp32/_tags/v3-1.html), including [negative phase error](https://docs.espressif.com/projects/esp-chip-errata/en/latest/esp32/03-errata-description/esp32/twai-negative-phase-error.html).
- [TI SN65HVD230 datasheet](https://www.ti.com/lit/ds/symlink/sn65hvd230.pdf): exact transceiver conditions, modes and physical design.
- [Kvaser CAN error handling](https://kvaser.com/lesson/can-error-handling/): hardware ACK and error handling.
- [Manufacturer M-series download listing](https://avatarroboticparts.com/download/m/): documentation/EDS availability; exact supplied manual was read from saved files rather than substituting another product's online pinout.

## Late branch update checked before saving

The branch advanced to1b24c41e57e8e49c49e5a4d6001a40f3f3919a76 while this review was running. Both added stationary-recovery candidate/build records were read and preserved. They report a separate build and synthetic checks, with physical acquisition still pending. They add no new J6 runtime PASS and do not change the historical coverage assessment. This investigation neither executed nor authorized that candidate. The primary evidence ledger remains pinned to the earlier snapshot; the documentation commit is based on the newer head so the concurrent additions are retained.

A further concurrent update,bb9bdd2f6759f2cf674532a1c2b2fb0e236c2289, recorded a separate D06-c recovery run at C:\j6stationary\regression-results\J6_node6_STATIONARY_20261215T131520894240Z. Its result record was read:7/16 complete samples, five ACK errors and strictFAIL. The full initial gate, binary fingerprint, first three ACK locations and continuous capture remain inaccessible. This new partial result is included once and does not replace the original strict failure.
