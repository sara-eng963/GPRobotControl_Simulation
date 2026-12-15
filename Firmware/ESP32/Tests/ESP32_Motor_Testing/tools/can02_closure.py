"""Offline CAN-02 closure batch; no CAN or serial access."""
import argparse
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
BASE = "72b774da98deb74fd4c955e5e61c3eb662e6fc5e"
PREFIX = "Firmware/ESP32/Tests/ESP32_Motor_Testing/"
NON_HOST_CHANGES = ("IMPLEMENTATION_CHECKPOINT.md", "AVATAR_CAN_FSM.md",
                    "tools/production_probe.py", "tools/test_regression_runner.py",
                    "tools/can02_closure.py")

def run(cmd, cwd, **kw):
    try:
        return subprocess.run(cmd, cwd=cwd, check=False, **kw)
    except OSError as exc:
        print(f"CAN02_RUN_ERROR,{cmd[0]},{exc}", flush=True)
        return None

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--full-host", action="store_true")
    parser.add_argument("--build-dir", default="build/can01-baseline")
    args = parser.parse_args()
    result = run(["git", "rev-parse", "--show-toplevel"], HERE,
                 text=True, capture_output=True)
    if result is None or result.returncode:
        print("CAN02_END,BLOCKED,reason=REPOSITORY_UNAVAILABLE")
        return 2
    root = Path(result.stdout.strip())
    head = run(["git", "rev-parse", "HEAD"], root, text=True, capture_output=True)
    dirty = run(["git", "status", "--porcelain", "--untracked-files=no"], root,
                text=True, capture_output=True)
    branch = run(["git", "branch", "--show-current"], root,
                 text=True, capture_output=True)
    changed = run(["git", "diff", "--quiet", BASE, "HEAD", "--", ".",
                   *[":(exclude)" + PREFIX + p for p in NON_HOST_CHANGES]], root)
    clean = (head is not None and head.returncode == 0 and dirty is not None
             and dirty.returncode == 0 and not dirty.stdout.strip()
             and branch is not None and branch.returncode == 0
             and branch.stdout.strip() == "hardware/motor-regression")
    print("CAN02_BEGIN,head=" + (head.stdout.strip() if head and head.returncode == 0 else "UNKNOWN"), flush=True)
    rows = [("SOURCE", "PASS" if clean else "BLOCKED", "expected branch and clean tracked files")]
    same_host = clean and changed is not None and changed.returncode == 0
    if args.full_host and clean:
        build = run(["cmake", "--build", args.build_dir, "-j4"], root)
        ctest = run(["ctest", "--test-dir", args.build_dir, "--output-on-failure",
                     "-j4", "--no-tests=error"], root) if build and build.returncode == 0 else None
        rows.append(("HOST", "PASS" if ctest and ctest.returncode == 0 else "FAIL", "fresh host build and CTest"))
    elif same_host:
        rows.append(("HOST", "PASS_REPORTED", "67/67 in 77.32s; local HEAD omitted; host tree unchanged from requested 72b774d"))
    else:
        rows.append(("HOST", "BLOCKED", "source changed or provenance unavailable; use --full-host"))
    py = run([sys.executable, "-m", "unittest", "-v", "test_regression_runner"], HERE)
    rows.append(("PYTHON", "PASS" if py and py.returncode == 0 else "FAIL", "regression and evidence fixtures"))
    rows.extend((
        ("NMT_WATCHDOG", "VERIFIED_REGISTER", "J1 D04I/L/M/N N10; J2 D05-K/A/O D04H"),
        ("DISABLE_SETTLE_REFERENCE", "VERIFIED_REGISTER", "J1 F corrected S01-S04 ordering; production adoption pending"),
        ("CACHE", "VERIFIED_REGISTER", "J1 P06 + clean retention; J2 PRE-OP staging"),
        ("SYNC_CACHE", "VERIFIED_REGISTER", "J1 F both markers and restore; J2 AS/AT/AF; not motion proof"),
        ("MODE_DISPLAY_CAPABILITY", "UNAVAILABLE_OBSERVED", "J1/J2 6061 silent; physical BOOT no longer requests it"),
        ("ACTUAL_MODE", "VENDOR_CONFIRMED_REPORTED", "Operator reports AVATAR approves 6060 readback; original reply not supplied; no repeat 6061"),
        ("ENABLE_STATE", "VERIFIED_REGISTER", "J1 F C07/C10-C14 including healthy Operational full-enable disable"),
        ("RECOVERY_PENDING_TARGET", "UNSUPPORTED_LOCKOUT_POLICY", "R01 B-E retention; F clearance unproven; R02 violated disabled invariant; automatic recovery excluded"),
        ("FAULT_LOCKOUT", "PENDING_VERIFICATION", "sticky CAN gate and physical supervisor latch implemented; fresh host/integration evidence required"),
        ("SYNC_POLICY", "BLOCKED", "J1 F 261C 0->1 retained after alarm/disable; restore verified; supported recovery policy pending"),
    ))
    for name, verdict, detail in rows:
        print(f"CAN02_CHECK,{name},{verdict},{detail}")
    failed = any(v == "FAIL" for _, v, _ in rows)
    print("CAN02_END,FAIL" if failed else "CAN02_END,BLOCKED", flush=True)
    print("No motion authorization. CAN-01 remains CLOSED. See AVATAR_CAN_FSM.md section 6.")
    return 1 if failed else 2

if __name__ == "__main__":
    sys.exit(main())
