# J4 CAN hardware verification

Initialized 2026-12-12. Actuator: ATAR M6030G947, nameplate rating reported 24 V; exact catalogue, serial, node ID, bitrate, terminal voltage, COM port and bench safeguards pending confirmation. Do not reuse J2 or unassigned Unit A results.

Authoritative firmware: hardware/esp32-bringup. Initial inspected revision: 70a6a17c9b9dd9c6797c219684e6bc4b3427cc4d. No firmware has been flashed or tested for J4 yet. Build only from authoritative revision; this branch records results only.

Tracker: https://docs.google.com/spreadsheets/d/1qWkT1-qarhgvgO4xDyINfiQd4TCtGEFTHb7IwXttxQk/edit#gid=404

## Test register

| Test | Objective / scope | Status | Evidence |
|---|---|---|---|
| D01 | Controller bring-up, application TX disabled | NOT RUN | — |
| D02 | Read-only SDO, 111 position and 111 status reads | NOT RUN | — |
| D03 | Runtime-selected OD and PDO snapshot | NOT RUN | — |
| D04 | Passive heartbeat / feedback | NOT RUN | — |
| D04B–D04N | Guarded supplementary diagnostics; inspect individual prerequisites | NOT RUN | — |
| D05 | Profile retention diagnostic restricted to M8025B node 2 | BLOCKED | Source restriction; Sara change request needed |
| D06 | Bounded position moves; profile unapproved | BLOCKED | Approval required |
| D07–D08 | Advanced single-node profiles unapproved | BLOCKED | Approval required |
| D09–D10 | Multi-actuator profiles unapproved; outside standalone J4 scope | BLOCKED | Team qualification |
| D11–D12 | Advanced profiles unapproved | BLOCKED | Approval required |

## Open findings
- CMake TEST_NODE defaults to 2; explicitly select confirmed node for D02 and D04B–N; verify individual test gates. D03/D04 runtime selection.
- D05 explicitly restricted to M8025B node 2. Request Sara provide reviewed J4-compatible diagnostic without changing acceptance criteria. D06–D12 approval remains locked; no local modification or bypass.
- Manual v1.6 p16 SDO response table says 600+n, examples p17 use 580+n; verify actual J4 frames. p18 speed example label and hex payload differ; verify units before motion. Brake variant p10 and startup modes p14 require confirmation.
- No physical evidence yet. All tracker command checks initialized NOT RUN, including system-level checks retained for traceability but not attributable to standalone J4.

## Evidence policy
Append dated runs with exact tested commit, hardware setup, expected/observed results, raw CAN frames and decoded values, disposition, discrepancies, and corrective actions. Preserve failed runs. No motion until approved supply, fixture, brake, independent stop, limits and all prerequisites are established.
