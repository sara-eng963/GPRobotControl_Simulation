# Validation E018 and virtual F/T clock repair

Applied on top of the existing uncommitted E061 scheduling repair. No commit or
push was performed. MATLAB startup, UDP 5005 and physical firmware are unchanged.

The first `JOINT_VELOCITY` result rejected a taught path through the existing
joint-speed validation gate. That check remains enabled.

The fatal `0x4E018` is CM4 progress supervision during validation. The saved
timing CSV records a 54,022 us wall-clock flash operation. The host model serviced
CM4 IPC only after flash work, whereas physical CM4 has separate IPC and storage
tasks. Its reply loop also answered every retransmission of the same challenge.
The consumer allows one reply per challenge and a 30 ms CM7-clock round trip.
The original log cannot distinguish the exact rejecting peer check; both defects
were reproduced independently. Host wall-clock duration is not subtracted from
CM7 tick time to infer a measured round trip.

The host now models CM4 with a separate bounded IPC task, above the flash worker's
priority. It completes actual IPC work before replying, sends one response per
challenge, checks session/version, and retains one pending response if the mailbox
is full. Flash commit/readback/cancellation retain their original owner and
acknowledgement. IPC progress does not acknowledge storage completion. Genuine
peer expiry, replay and restart rejection remain enforced by the unchanged
production validator.

The subsequent `invalid_receive_timestamp` was a separate receiver failure. The
old decoder required kernel realtime ancillary timestamps and CLOCK_REALTIME;
the log did not record which timestamp precondition failed. A deterministic
test reproduced rejection of a valid packet when realtime sampling was unavailable.

The receiver now uses CLOCK_MONOTONIC exclusively. It remembers a monotonic sample
from immediately before the last receive that found the socket empty. A later
queued packet cannot have arrived before that sample, so using it as the arrival
bound can only make the computed age older. Dequeuing a stale backlog cannot
freshen it. The bound is stored at full 64-bit width; a long outage cannot appear
fresh after the protocol's 32-bit timestamp wraps. Normal acquisition uncertainty
is conservatively bounded by the polling interval. The 150 ms watchdog is
unchanged. Monotonic clock reversal, malformed/replayed input and genuine loss
still latch faults. `[VFT FIRST]` reports the original age bound before mutation.

Tests and evidence are retained in `/tmp/e018-repair-evidence/`:

* Before repair: three retransmitted statuses produced three replies; valid
  monotonic input failed on realtime-clock access; an 80-tick checkpoint delay
  reproduced the real integrated `0x4E018` fault.
* After repair: the same delayed-checkpoint scenario completed validation,
  preview, production, pause/resume, replay and E-stop handling.
* Peer tests passed for single replies, bounded batches, full-mailbox retry,
  session/version rejection, genuine RTT expiry, replay and duplicate HELLO.
* Receiver tests passed for 50 Hz input, force/release, sender shutdown, stale
  queued packets, fault latching, malformed/oversized/reordered input, invalid
  ranges, clock wrap/reversal and outages longer than one 32-bit age wrap.
* The focused run initially passed 10/12 tests. Both recovery behaviors passed
  but their old test expected the legacy executable's commit log marker. The
  assertion now counts the two implementations' verified-commit markers and
  still requires exactly one commit. Both cancellation and program-failure
  recovery then passed in the 5/5 recheck, together with active guidance,
  receiver tests and the rejection audit. Final zero-wrench/restart-denial
  integration passed separately after the diagnostic update.
* P04/P05 production checks and all 12 P04 plus three P05 compiled mutations
  passed. CM7/CM4 Debug and Release builds passed.

No manual WSLg graphical session or physical hardware verification is claimed.
The tests used real WSL, production Supervisor/CAN/CM4 composition and HMI UDP.

The repair is already in the current working tree. Restart normally:

```bash
cd /home/sara/freertos-pc-test
./scripts/run_robot_simulation.sh
```

For a tree containing only the preceding E061 repair, apply the new incremental
patch once (do not reapply it to the already modified tree):

```bash
PATCH="$HOME/Downloads/e018-cm4-clock-repair.patch"
git apply --check "$PATCH" && git apply "$PATCH"
```

Targeted verification, with other simulation instances stopped:

```bash
cmake -S . -B build/robot-simulation
cmake --build build/robot-simulation --parallel 4 --target robot_simulation \
  test_robot_peer_service test_virtual_ft_receiver_clock
ctest --test-dir build/robot-simulation \
  -R '^(robot_peer_service_protocol|virtual_ft_receiver_monotonic|robot_slow_checkpoint_sequence|robot_flash_(cancel|program_fail)|robot_production_virtual_ft)$' \
  --output-on-failure
```
