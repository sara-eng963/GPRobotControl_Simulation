import csv
import os
import pathlib
import re
import socket
import struct
import subprocess
import sys
import tempfile
import time

if len(sys.argv) not in (4, 5) or (len(sys.argv) == 5 and sys.argv[4] != 'external_fault'):
    raise SystemExit(
        "usage: test_robot_simulation.py "
        "<sil-kit-registry> <motor-bank> <supervisor> [external_fault]"
    )

registry_bin = str(pathlib.Path(sys.argv[1]).resolve())
motor_bin = str(pathlib.Path(sys.argv[2]).resolve())
supervisor_bin = str(pathlib.Path(sys.argv[3]).resolve())
external_fault = len(sys.argv) == 5

logs = {
    "registry": tempfile.TemporaryFile(mode="w+"),
    "motors": tempfile.TemporaryFile(mode="w+"),
    "supervisor": tempfile.TemporaryFile(mode="w+"),
}

work = tempfile.TemporaryDirectory(prefix="robot-integration-")
processes = {}


def start(name, command):
    processes[name] = subprocess.Popen(
        command,
        cwd=work.name,
        env={**os.environ,"MATLAB_IP":"127.0.0.1",
             "SIM_FLASH_IMAGE":str(pathlib.Path(work.name)/"nor.bin"),
             "SIM_TRACE_FILE":str(pathlib.Path(work.name)/"simulation_trace.csv")},
        stdout=logs[name],
        stderr=subprocess.STDOUT,
    )


def require_alive(name):
    process = processes[name]
    if process.poll() is not None:
        logs[name].seek(0)
        raise RuntimeError(
            f"{name} exited with {process.returncode}:\n{logs[name].read()[-4000:]}"
        )


def stop_all():
    for process in reversed(list(processes.values())):
        if process.poll() is None:
            process.terminate()

    deadline = time.time() + 5.0

    for process in reversed(list(processes.values())):
        if process.poll() is not None:
            continue

        timeout = max(0.0, deadline - time.time())

        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=2.0)


def dump_log(name):
    log = logs[name]
    log.seek(0)
    text = log.read()
    print(f"\n===== {name} log =====")
    print(text[-5000:])
    return text


start(
    "registry",
    [
        registry_bin,
        "--listen-uri",
        "silkit://localhost:8500",
    ],
)

time.sleep(0.75)
require_alive("registry")

start(
    "motors",
    [motor_bin],
)

time.sleep(1.0)
require_alive("motors")

start(
    "supervisor",
    [supervisor_bin],
)

status_socket = socket.socket(
    socket.AF_INET,
    socket.SOCK_DGRAM,
)
status_socket.bind(
    ("127.0.0.1", 5012)
)
status_socket.settimeout(0.2)
matlab_socket=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
matlab_socket.bind(("127.0.0.1",5005))
matlab_socket.settimeout(2)

command_socket = socket.socket(
    socket.AF_INET,
    socket.SOCK_DGRAM,
)

sequence = 0


def send(command, *arguments):
    global sequence

    sequence += 1

    encoded = [
        struct.unpack(
            "!I",
            struct.pack("!f", value),
        )[0]
        if isinstance(value, float)
        else value
        for value in arguments
    ]

    command_socket.sendto(
        struct.pack(
            "!8I",
            0x484D4933,
            3,
            command,
            sequence,
            *(encoded + [0] * 4)[:4],
        ),
        ("127.0.0.1", 5010),
    )


def wait_for(predicate, seconds=10):
    end = time.time() + seconds
    last = None

    while time.time() < end:
        require_alive("registry")
        require_alive("motors")
        require_alive("supervisor")

        try:
            words = struct.unpack(
                "!57I",
                status_socket.recv(300),
            )

            last = words

            if predicate(words):
                return words

        except socket.timeout:
            pass

    raise RuntimeError(
        (
            "timeout",
            last
            and (
                last[3],
                last[14:26],
                last[26:34],
            ),
        )
    )


def observe_latched(state, label, estop_asserted=False):
    """Check every received status, not just a matching packet.
    Word 55 is UDP receipt evidence, NOT a Supervisor acceptance ACK.
    """
    receipt_deadline = time.monotonic() + 5.0
    observed_until = None
    samples = 0
    last_status = None
    while time.monotonic() < (observed_until or receipt_deadline):
        for name in processes:
            require_alive(name)
        try:
            words = struct.unpack("!57I", status_socket.recv(300))
        except socket.timeout:
            continue
        assert words[:2] == (0x53544D33, 3), "invalid status ABI"
        if last_status is not None:
            assert words[2] > last_status, "non-increasing status sequence"
        last_status = words[2]
        assert words[3] == state, (label, "latch lost", words[3])
        assert words[20] == 0, (label, "Record enabled in stopped state")
        if words[55] >= sequence and bool(words[5]) == estop_asserted:
            if observed_until is None:
                observed_until = time.monotonic() + 0.5
            samples += 1
    assert observed_until is not None and samples >= 3, (
        label, "missing receipt or live status evidence", samples)
    print(label, "PASS", flush=True)


def as_float(word):
    return struct.unpack(
        "!f",
        struct.pack("!I", word),
    )[0]


passed = False

try:
    words = wait_for(
        lambda w: w[3] == 2,
        20,
    )

    print(
        "IDLE",
        [as_float(value) for value in words[34:37]],
        flush=True,
    )

    send(1)
    words = wait_for(
        lambda w: w[3] == 3 and w[20],
    )
    print("TEACH", flush=True)

    send(4)
    words = wait_for(
        lambda w: w[45] == 1,
    )
    print("REC1", flush=True)

    xyz = [
        as_float(value)
        for value in words[34:37]
    ]

    xyz[0] += 0.01

    guidance_deadline = time.time() + 10.0

    while True:
        send(
            0x80000001,
            *xyz,
        )

        try:
            words = wait_for(
                lambda w:
                    abs(as_float(w[34]) - xyz[0]) < 0.0003,
                0.25,
            )
            break
        except RuntimeError:
            if time.time() >= guidance_deadline:
                raise
            # Re-send the same teaching request so TPDO4 feedback continues
            # to update while the virtual actuator follower converges.

    print("GUIDED", flush=True)

    send(4)
    words = wait_for(
        lambda w: w[21],
    )
    print("REC2", flush=True)

    send(5)
    words = wait_for(
        lambda w: w[3] == 2,
        15,
    )
    print(
        "VALIDATION",
        words[23:25],
        flush=True,
    )

    if words[23] != 2:
        raise RuntimeError(
            "invalid path"
        )

    send(5)
    words = wait_for(
        lambda w:
            w[31] == 1 and
            w[3] == 2,
        20,
    )
    print(
        "PREVIEW DONE",
        flush=True,
    )

    send(9)
    words = wait_for(
        lambda w: w[3] == 6,
        10,
    )
    print(
        "PRODUCTION ENTER",
        flush=True,
    )

    send(10)
    wait_for(
        lambda w: w[3] == 9,
    )
    print("PAUSE", flush=True)

    send(10)
    time.sleep(0.1)
    wait_for(
        lambda w: w[3] == 9,
    )
    print(
        "DUPLICATE PAUSE REMAINS PAUSED",
        flush=True,
    )

    send(11)
    wait_for(
        lambda w: w[3] == 6,
    )
    print("RESUME", flush=True)

    wait_for(
        lambda w: w[3] == 2,
        25,
    )
    print(
        "PRODUCTION DONE",
        flush=True,
    )

    # The real Supervisor must release a partially consumed stream on HOME,
    # and automatically prepare it again for the next production execution.
    send(9)
    # The previous completed execution can leave a progress value of 1.0
    # visible during the transition into the next PATH_EXECUTION. UDP
    # receipt alone does not establish consumption of this stream. Wait
    # for strictly interior progress with ample remaining samples before
    # issuing HOME; the release log below still proves actual consumption.
    abort_status = wait_for(
        lambda w: w[3] == 6 and w[55] >= sequence
                  and 0.10 <= as_float(w[33]) <= 0.50,
        10,
    )
    print(f"HOME ABORT requested at progress={as_float(abort_status[33]):.6f}",
          flush=True)
    send(13)
    wait_for(lambda w: w[3] == 2 and w[55] >= sequence, 15)
    print("EXECUTION HOME ABORT DONE", flush=True)

    send(9)
    wait_for(lambda w: w[3] == 6 and w[55] >= sequence and w[32] == 0, 10)
    wait_for(lambda w: w[3] == 2 and w[55] >= sequence, 25)
    print("REPEATED PRODUCTION AFTER ABORT DONE", flush=True)

    # Each invocation owns a fresh runtime session. The production restart
    # contract prohibits in-session reauthorization after either fault.
    if external_fault:
        send(0x80000003, 1)
        wait_for(lambda w: w[3] == 11 and w[55] >= sequence)
        observe_latched(11, "EXTERNAL FAULT LATCHED")
        send(0x80000003, 0)
        observe_latched(11, "CLEAR ALONE DOES NOT RECOVER")
        stopped_state = 11
    else:
        send(0x80000002)
        wait_for(lambda w: w[3] == 12 and w[5] == 1 and w[55] >= sequence)
        observe_latched(12, "ESTOP LATCHED", estop_asserted=True)
        send(0x80000002)
        observe_latched(12, "RELEASE REMAINS LATCHED")
        stopped_state = 12

    send(12)
    observe_latched(stopped_state, "RESET REMAINS INHIBITED")
    send(13)
    observe_latched(stopped_state, "HOME REMAINS INHIBITED")
    send(9)
    observe_latched(stopped_state, "REPLAY REMAINS INHIBITED")
    print("PASS: production restart remains inhibited after",
          "external fault" if external_fault else "ESTOP", flush=True)

    # Existing decimated trace is independent of the UDP receipt field.
    # Check observable safe outputs and absence of a Homing/Idle transition.
    with (pathlib.Path(work.name) / "simulation_trace.csv").open() as trace:
        rows = list(csv.DictReader(trace))
    expected_state = "FAULT" if external_fault else "EMERGENCY_STOP"
    first_stop = next(i for i, row in enumerate(rows)
                      if row["state"] == expected_state)
    stopped = rows[first_stop:]
    assert len(stopped) >= 3, "insufficient stopped trace"
    assert all(row["state"] == expected_state and int(row["fault_code"]) != 0
               and row["wire_feed"] == "0" and row["reset_ack"] == "0"
               for row in stopped), "unsafe output or lost restart latch in trace"

    image=pathlib.Path(work.name)/"nor.bin"
    assert image.is_file() and image.stat().st_size==4808704, "missing durable NOR image"
    telemetry=struct.unpack("!57I",matlab_socket.recv(400))
    assert telemetry[:2]==(0x53544D33,3), "MATLAB telemetry ABI mismatch"
    print("MATLAB UDP telemetry received",flush=True)
    passed = True

except Exception as error:
    print(
        "FAIL:",
        error,
        flush=True,
    )

finally:
    stop_all()

    registry_text = dump_log(
        "registry"
    )

    motor_text = dump_log(
        "motors"
    )

    supervisor_text = dump_log(
        "supervisor"
    )

    for log in logs.values():
        log.close()
    status_socket.close()
    matlab_socket.close()
    command_socket.close()
    work.cleanup()

if not passed:
    raise SystemExit(1)

if "wire_feed=ON" not in supervisor_text:
    raise SystemExit(
        "FAIL: production never enabled wire feed"
    )

if "AVATAR SIL Kit motor bank ready" not in motor_text:
    raise SystemExit(
        "FAIL: SIL Kit motor bank did not report ready"
    )

if "[ROBOT_FLASH] committed+reloaded" not in supervisor_text:
    raise SystemExit("FAIL: missing real QSPI commit/reload")
if "[ROBOT_PLAYBACK]" not in supervisor_text:
    raise SystemExit("FAIL: no CM4 CRC-verified playback epoch")

releases=re.findall(r"released epoch=(\d+) consumed=(\d+) total=(\d+)",supervisor_text)
assert sum(int(n)==int(total) and int(n)>0 for _,n,total in releases)>=2, releases
print("PLAYBACK RELEASES (epoch, consumed, total):", releases, flush=True)
assert any(0<int(n)<int(total) for _,n,total in releases), (
    "missing partial-stream release", releases
)
