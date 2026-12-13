# Paired characterization workbench (J6)
Original source revision: cbe733b164a70cb8f66f78c61a1e0d7a276f5b6c. Existing shared firmware untouched. One selection per boot; original test must be run and logged before matching retry test. An existing original result may be reused if configuration, reference and provenance are documented. Operator-supplied pair label is not proof of the original run. Preserve complete console logs, local and shared SHA, ELF, motor state and wiring, and original result. Never rerun a fault automatically.

| Menu | Original | Retry counterpart |
|---|---|---|
| 1 | D02 initial comparison | CH01-A 20 reads (not same count) |
| 2 | D02 r then c | CH01-B 222 reads, same initial gate |
| 3 | D03 cold | CH03-COLD |
| 4 | D03 s | CH02-S |
| 5 | D03 r | CH04-R |
| 6 | D03 a | CH04-A |
| 7 | D03 v | CH06-V (first seven supplemental objects) |
| 8 | D03 extra | CH06-EXTRA |
| 9 | D04 | CH05 same operator-entered timeouts/duration |

D03 copies original object order, widths, optional explicit unsupported abort rules, PDO mapping checks. D04 reproduces setup and freshness latch observation; it does not manufacture TPDO4 traffic. No controlled loss/return manipulation is authorized. D05/D06 counterparts and all write/motion tests deferred. Read-only scope; no arbitrary register input. Additional CH guards: expected operational heartbeat, status0414, CW0002 when read, alarm0; CH may stop earlier than original. One ACK recovery demonstrated in earlier CH01; new generalized transport is a source candidate, not compiled or hardware qualified yet.

Normal spacing now targets 100ms from logical start as D02/D03 do; 50ms reply observation and 70ms post-failure guard may extend it. D04 setup is slower than original. Logging, queue size, timestamps and stricter guards differ; this is a matched-object diagnostic comparison, not a pure one-variable timing experiment. Same five-ACK stop budget for all trials, so 222-read trial may stop early; do not increase budget just to obtain completion. No retry after application timeout or bit error. Optional abort is not a valid value. D04 acquisition completion is not watchdog acceptance. No safety or production qualification.

Build once in this directory: idf.py build. After original test, flash workbench, select paired menu item and enter original label/result. For a different original experiment reflash original project first, then workbench. Keep motor power/configuration unchanged wherever safe; deenergize before wiring changes. Review after each run. Save original and retry logs as separate files. Existing CH01 snapshot is preserved in git history.
