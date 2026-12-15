# Validation of this investigation

## Checks completed

- Read the requested tester evidence snapshot and Sara's pinned source/inventory separately. Later Sara branch updates were not substituted for the requested baseline.
- Reviewed the application/backend/CMake execution paths and relevant official SDK source; corroborated local SDK callback/ownership ordering against the saved source export.
- Independently read the saved terminal captures listed in evidence_access.md. Confirmed clean restoration counters and selected recovery/timeout results; excluded repeated prefixes as new trials.
- Compiled and executed the unmodified official timing-calculation function in a host harness with equivalent parameter structures and ESP32 constraints. Requests0/750 produce75%;800 produces80%;875 produces85% with changed SJW, assuming80 MHz source. This is not target or waveform validation.
- Compared the reference HAL SHA256 with the original hash recorded in the diagnostic preparation; they match. Reference source hashes are in source_fingerprints.json.
- Verified that all132 original inventory entries and their original fields are preserved in the coverage CSV:28/38/41/25 by batch.
- Checked unique evidence IDs, required matrix columns, source paths at their correct pinned revisions, and local report links. Unknown physical/build metadata remain explicit.
- Confirmed changes are confined to new investigation documentation/data; historical results, firmware and other branches are unchanged.

## Not performed

No firmware build, flashing, serial access, CAN traffic, motor parameter change, state transition, scope measurement or physical experiment. Completed host/ESP32 regression suites were not repeated merely to reproduce historical PASSs. No driver patch or production transport correction is implemented or validated here.

The original Windows directories, continuous serial/build artifacts and physical measurements identified in evidence_access.md remain unavailable. The report is an assessment of accessible evidence with a conditional remaining sequence, not a root-cause certificate or motion release.

Late update: the separate stationary-recovery result atbb9bdd2 was added as one partial-evidence row; original inventory acceptance criteria remain unchanged. No new measurement was executed by this investigation.
