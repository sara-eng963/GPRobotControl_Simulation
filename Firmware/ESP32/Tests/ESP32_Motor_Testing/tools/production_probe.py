"""Assessment of selected-node production master reads."""
import re

from campaign_io import FAULT_PREFIXES, build_and_capture
from motor_profiles import PROFILES

CASES = ("PROD-identity", "PROD-startup", "PROD-feedback", "PROD-heartbeat")
IDENTITY_KEYS = [(0x1018, sub) for sub in range(1, 5)]
STARTUP_KEYS = [(0x1017, 0), (0x1005, 0), (0x1403, 1), (0x1403, 2),
                (0x1603, 0), (0x1603, 1), (0x1803, 1), (0x1803, 2),
                (0x1A03, 0), (0x1A03, 1), (0x1A03, 2), (0x260E, 0), (0x261C, 0)]
FEEDBACK_KEYS = [(0x6041, 0), (0x6064, 0)]


def startup_contract(node):
    # Check expectations independently of the firmware's emitted values.
    values = ((2, 100), (4, 0x80), (4, 0x500 + node), (1, 1),
              (1, 1), (4, 0x607A0020), (4, 0x480 + node), (1, 255),
              (1, 2), (4, 0x60640020), (4, 0x60410010), (2, 0), (2, 0))
    return dict(zip(STARTUP_KEYS, values))


def assess_production(lines, joint, node, model):
    def records(prefix):
        return [line for line in lines if line.startswith(prefix)]

    clean = all(records(prefix) == [prefix + value] for prefix, value in (
        ("State: ", "0"), ("TEC: ", "0"), ("REC: ", "0"), ("Bus errors: ", "0"),
        ("RX drops: ", "0"), ("TX blocked: ", "NO")))
    diag = records("TWAI_DIAG,")
    exact_tx = (len(diag) == 1 and re.fullmatch(
        rf"TWAI_DIAG,attempts={len(IDENTITY_KEYS)+len(STARTUP_KEYS)+len(FEEDBACK_KEYS)},successes={len(IDENTITY_KEYS)+len(STARTUP_KEYS)+len(FEEDBACK_KEYS)},failure=NONE,callback_drops=0,error_events=0,error_trace_drops=0,tx_queue_free=\d+",
        diag[0]))
    if (not clean or not exact_tx or any(line.startswith(FAULT_PREFIXES) for line in lines)
            or records("PROD_BEGIN,") != [f"PROD_BEGIN,joint={joint},node={node}"]
            or records("PROD_END,") != ["PROD_END,COMPLETE"]):
        return dict.fromkeys(CASES, ("FAIL", "Production capture interrupted or missing clean terminal diagnostics"))

    def parse(prefix, suffix):
        pattern = re.compile(prefix + r"([0-9A-F]{4}),(\d+),([124]),([0-9A-F]{8})" + suffix)
        values = {}
        for line in records(prefix):
            match = pattern.fullmatch(line)
            if not match:
                return {}
            key = int(match[1], 16), int(match[2])
            if key in values:
                return {}
            values[key] = int(match[3]), int(match[4], 16)
        return values

    seen = parse("PROD_SDO,", r",2,(?:[0-9]|[1-9]\d|1\d\d|200),1")
    expected = parse("PROD_EXPECT,", "")
    if list(seen) != IDENTITY_KEYS + STARTUP_KEYS + FEEDBACK_KEYS or list(expected) != STARTUP_KEYS:
        return dict.fromkeys(CASES, ("FAIL", "Missing, duplicate or uncorrelated production SDO evidence"))

    if expected != startup_contract(node):
        return dict.fromkeys(CASES, ("FAIL", "Emitted startup expectation differs from reviewed contract"))

    profile = PROFILES[joint]
    identities = tuple(seen[key][1] for key in IDENTITY_KEYS)
    avatar = all(seen[key][0] == 4 for key in IDENTITY_KEYS) and identities[:2] == (0x331, 1)
    bound = profile.is_j2_reference(node, model)
    identity_ok = avatar and (not bound or identities == profile.identity)
    differences = [f"{idx:04X}:{sub:02X} expected {expected[idx, sub]}, observed {seen[idx, sub]}"
                   for idx, sub in STARTUP_KEYS if seen[idx, sub] != expected[idx, sub]]
    widths_match = all(seen[key][0] == expected[key][0] for key in STARTUP_KEYS)
    heartbeat = records("PROD_HEARTBEAT,")
    pattern = r"PROD_HEARTBEAT,seen=1,state=(4|5|127),controller_tx=0"
    return {
        CASES[0]: ("PASS", "AVATAR identity uploads match the selected profile") if identity_ok else
                  ("FAIL", "AVATAR vendor/product or reviewed unit identity mismatch"),
        CASES[1]: (("REVIEW" if widths_match else "FAIL"), "; ".join(differences)) if differences else
                  ("PASS", "All 13 live objects match the conservative pre-SYNC commissioning candidate"),
        CASES[2]: ("PASS", "Correlated statusword and actual-position uploads") if
                  (seen[FEEDBACK_KEYS[0]][0], seen[FEEDBACK_KEYS[1]][0]) == (2, 4) else
                  ("FAIL", "Wrong statusword or position upload width"),
        CASES[3]: ("PASS", heartbeat[0]) if len(heartbeat) == 1 and re.fullmatch(pattern, heartbeat[0]) else
                  ("FAIL", "No live known-state heartbeat with controller-heartbeat TX suppressed"),
    }


def run_production(args, root, folder):
    lines = build_and_capture(args, root, folder, "DPROD",
                              f"PROD_READY,joint={args.joint},node={args.node}", "r", "PROD_END,")
    return assess_production(lines, args.joint, args.node, args.model)
