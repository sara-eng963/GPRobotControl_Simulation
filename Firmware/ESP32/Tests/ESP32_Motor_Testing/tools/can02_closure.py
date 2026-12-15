"""Offline CAN-02 restricted software verification; no CAN or serial access."""
import argparse
import json
import re
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
REQUIRED_HOST = {
    "canopen_master_test", "joint_drive_boot_test",
    "stm32_state_machine_alignment", "p04_integrated_production_scenarios",
    "stm32_portable_protocol_regressions", "canopen_bounded_rx_test",
    "avatar_m_canopen_test", "can_backend_test",
    "p05_virtual_end_to_end", "state_machine_test",
}
MIN_HOST = 67
MIN_PYTHON = 64

def run(cmd, cwd, **kw):
    try:
        return subprocess.run(cmd, cwd=cwd, check=False, **kw)
    except OSError as exc:
        print(f"CAN02_RUN_ERROR,{cmd[0]},{exc}", flush=True)
        return None

def ok(result):
    return result is not None and result.returncode == 0

def host_inventory(text):
    try:
        tests = json.loads(text)["tests"]
        names = {t["name"] for t in tests}
        disabled = any(p.get("name") == "DISABLED" and p.get("value") is True
                       for t in tests for p in t.get("properties", []))
        if len(names) != len(tests) or disabled or len(names) < MIN_HOST:
            return 0
        return len(names) if REQUIRED_HOST <= names else 0
    except (ValueError, KeyError, TypeError):
        return 0

def host_passed(output, count):
    return (count >= MIN_HOST and
            re.search(r"100% tests passed, 0 tests failed out of\s+" + str(count) + r"\b", output) is not None and
            re.search(r"\*\*\*(?:Skipped|Not Run|Disabled)", output, re.I) is None)

def python_passed(output):
    match = re.search(r"Ran (\d+) tests? in", output)
    return (match is not None and int(match.group(1)) >= MIN_PYTHON and
            re.search(r"(?m)^OK\s*$", output) is not None)

def restricted_verdict(source, fresh_host, python):
    if not source or fresh_host is None:
        return "BLOCKED", 2
    if not fresh_host or not python:
        return "FAIL", 1
    return "RESTRICTED_SOFTWARE_PASS", 0

def source_clean(root):
    head = run(["git", "rev-parse", "HEAD"], root, text=True, capture_output=True)
    dirty = run(["git", "status", "--porcelain", "--untracked-files=no"], root,
                text=True, capture_output=True)
    branch = run(["git", "branch", "--show-current"], root,
                 text=True, capture_output=True)
    clean = (ok(head) and ok(dirty) and not dirty.stdout.strip() and ok(branch)
             and branch.stdout.strip() == "hardware/motor-regression")
    return clean, head.stdout.strip() if ok(head) else "UNKNOWN"

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--full-host", action="store_true")
    parser.add_argument("--build-dir", default="build/can01-baseline")
    args = parser.parse_args()
    result = run(["git", "rev-parse", "--show-toplevel"], HERE,
                 text=True, capture_output=True)
    if not ok(result):
        print("CAN02_END,BLOCKED,reason=REPOSITORY_UNAVAILABLE")
        return 2
    root = Path(result.stdout.strip())
    clean, head = source_clean(root)
    print("CAN02_BEGIN,head=" + head, flush=True)
    fresh_host = None
    count = 0
    if args.full_host and clean:
        build = run(["cmake", "--build", args.build_dir, "-j4"], root)
        inventory = run(["ctest", "--test-dir", args.build_dir, "--show-only=json-v1"], root,
                        text=True, capture_output=True) if ok(build) else None
        count = host_inventory(inventory.stdout) if ok(inventory) else 0
        test = run(["ctest", "--test-dir", args.build_dir, "--output-on-failure",
                    "-j4", "--no-tests=error"], root, text=True,
                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT) if count else None
        if test is not None:
            print(test.stdout, end="", flush=True)
        fresh_host = bool(ok(test) and host_passed(test.stdout, count))
    py = run([sys.executable, "-m", "unittest", "-v", "test_regression_runner",
              "test_can02_closure"], HERE, text=True,
             stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if py is not None:
        print(py.stdout, end="", flush=True)
    python = bool(ok(py) and python_passed(py.stdout))
    still_clean, final_head = source_clean(root)
    clean = clean and still_clean and head == final_head
    verdict, code = restricted_verdict(clean, fresh_host, python)
    rows = [
        ("SOURCE", "PASS" if clean else "BLOCKED", "same clean branch/HEAD before and after"),
        ("HOST", "PASS" if fresh_host else "BLOCKED" if fresh_host is None else "FAIL",
         f"fresh build and full CTest, inventory={count}"),
        ("PYTHON", "PASS" if python else "FAIL", "regression and closure classifier"),
        ("NMT_WATCHDOG", "VERIFIED_REGISTER", "J1/J2 prior evidence"),
        ("ACTUAL_MODE", "VENDOR_CONFIRMED_REPORTED", "6060 approved per operator; no 6061 replay"),
        ("BOOT_RESTRICTED", "PASS" if fresh_host else "PENDING", "read-only phase/operation guard and reference observation; S04 and mode7 offline predicates"),
        ("RECOVERY_PENDING_TARGET", "UNSUPPORTED_LOCKOUT_POLICY", "R01 retention; R02 unexpected logical enable"),
        ("FAULT_LOCKOUT", "PASS" if fresh_host else "PENDING", "master and actual Supervisor mock regression"),
        ("SYNC_POLICY", "RESTRICTED_LOCKOUT", "require cold 261C=0 observation; block physical SYNC/recovery under hold"),
        ("PHYSICAL_BOOT", "BLOCKED", "active neutral-cache and enable commissioning not released"),
        ("PHYSICAL_RESTART", "UNQUALIFIED", "pending-buffer clearance and independent stop not proven"),
        ("FULL_CAN02", "BLOCKED", "restricted verification is not a full motion-capable commissioning release"),
    ]
    for name, status, detail in rows:
        print(f"CAN02_CHECK,{name},{status},{detail}")
    print("CAN02_END," + verdict, flush=True)
    print("No motion authorization. CAN-01 remains CLOSED. Review AVATAR_CAN_FSM.md.")
    return code

if __name__ == "__main__":
    sys.exit(main())
