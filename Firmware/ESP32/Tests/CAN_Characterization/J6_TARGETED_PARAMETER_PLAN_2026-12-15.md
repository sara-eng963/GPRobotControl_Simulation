# J6 targeted parameter plan — 2026-12-15

Related [parameter evidence matrix](J6_PARAMETER_EVIDENCE_MATRIX_2026-12-15.md), [D05-d failure](J6_D05D_REGRESSION_RESULT_2026-12-15.md). No hardware run or code edits. Reviewed Sara pinned 0a7918807e034129e9f0c3e9170582d4cfef2864 main/D03.c lines31–86,303–330,410–483,499–517.

## Coverage
D03-s existing full read-only snapshot contains all five missing values: 260A:00 gear numerator width2, 260B:00 gear denominator width2, 6081:00 profile speed width4, 6083:00 profile acceleration width4, 261C:00 synchronization setting width2. D03-p includes speed/acceleration but also repeats feedback and entry checks; D03-v/individual supplemental selectors cover feedback rather than all five gaps. D03-s also covers 1018 identity, 1005 SYNC ID, 60F9:01/:02 speed gains, 261D current limit, 261F/2620 limits. No J2 expected timeout continuation inherited.

## First action: offline evidence retrieval
Search original characterization and Sara worktree textual logs for node6-specific successful OBJECT/DISCOVERY records for missing and provisionally sourced objects. Keep filename, line number, exact content and run identity; verify CH_OBJECT lines against associated node6 run banner and transaction outcome; do not treat source/test defaults, TX requests, or J4/J5 data as J6 readbacks. If unavailable preserve unknowns. User's local regression-results/J6_node6_20261215T090440Z has reported partial discovery; keep full report/raw serial directory. No CAN traffic.

## Future targeted acquisition (design only)
If remaining gaps genuinely require hardware, use existing strict D03 acquisition implementation with minimal reviewed read-only selector/allowlist; retain actual node, entry checks, exact object widths, all original transport guards and first-fault stop, no retries, no skip-on-error, no J2 exceptions. Existing D03-s remains unchanged. Do not create a new selector until raw log review and transport gate decision. Prioritize five missing values then identity/limits/mode. No writes/NMT/heartbeat restoration/SYNC/enable/motion. Normal-ACK transport remains failed/open; powered acquisition blocked pending transport review and a meaningful discriminator/correction. No statement that code exists or passed tests. No production or Sara branch changes.
