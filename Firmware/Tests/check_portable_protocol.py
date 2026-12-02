#!/usr/bin/env python3
"""Verify exact host/target protocol parity and run target protocol fixtures."""
from pathlib import Path
import os
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
FW = ROOT / "Firmware/STM32H745"
COMMON = FW / "Common"
APP = FW / "CM7/Application/Intercore"
CM4_APP = FW / "CM4/Application/Intercore"
SM = FW / "CM7/Application/StateMachine"


def tokens(text):
    text = re.sub(r"/\*.*?\*/|//[^\n]*", "", text, flags=re.S)
    return re.findall(r'[A-Za-z_]\w*|0[xX][0-9a-fA-F]+|[0-9]+|[^\s]', text)


def main():
    # These state declarations are dependencies of the canonical services.
    for name in ("state_machine_types.h", "States/state_teaching.h",
                 "States/state_path_validation.h"):
        canonical = ROOT / "StateMachine" / name
        target = SM / name
        relative = Path(os.path.relpath(canonical, target.parent)).as_posix()
        assert tokens(target.read_text()) == tokens(f'#include "{relative}"'), (
            f"Shared service state declaration drift: {name}")
        assert canonical.is_file() and (target.parent / relative).resolve() == canonical.resolve()
        print("PASS: canonical service state declaration:", name, flush=True)
    for name, directory in [
        ("hmi_lifecycle.h", CM4_APP),
        ("hmi_lifecycle.c", CM4_APP),
        ("ipc_mailbox.h", COMMON / "Inc"),
        ("trajectory_stream.h", COMMON / "Inc"),
        ("validation_storage_wire.h", COMMON / "Inc"),
        ("ipc_mailbox_freertos.c", COMMON / "Src"),
        ("trajectory_stream.c", COMMON / "Src"),
        ("validation_storage_bridge.h", APP),
        ("validation_storage_bridge.c", APP),
        ("trajectory_storage_service.h", APP),
        ("trajectory_storage_service.c", APP),
    ]:
        canonical = ROOT / "Intercore" / name
        target = directory / name
        expected = tokens(canonical.read_text())
        actual = tokens(target.read_text())
        if directory in (COMMON / "Inc", COMMON / "Src", CM4_APP) or name in (
                "validation_storage_bridge.h", "validation_storage_bridge.c",
                "trajectory_storage_service.h", "trajectory_storage_service.c"):
            # Shared units must contain exactly one include of the canonical
            # file, with no extra declarations or implementation.
            relative = Path(os.path.relpath(canonical, target.parent)).as_posix()
            assert actual == tokens(f'#include "{relative}"'), (
                f"Shared protocol wrapper drift: {name}")
            assert (target.parent / relative).resolve() == canonical.resolve()
            print("PASS: canonical host/target protocol source:", name, flush=True)
        else:
            assert expected == actual, f"Protocol token drift beyond identifier renames: {name}"
            print("PASS: host/target token parity:", name, flush=True)
    # The stream adapter uses production PathExecution declarations.
    # The old root implementation is retired; only its include path remains.
    canonical = APP / "trajectory_stream_path_port.h"
    header = ROOT / "Intercore/trajectory_stream_path_port.h"
    relative = Path(os.path.relpath(canonical, header.parent)).as_posix()
    assert canonical.is_file() and (header.parent / relative).resolve() == canonical.resolve()
    assert tokens(header.read_text()) == tokens(f'#include "{relative}"')
    assert not (ROOT / "Intercore/trajectory_stream_path_port.c").exists()
    print("PASS: canonical production trajectory path adapter", flush=True)
    with tempfile.TemporaryDirectory(prefix="firmware-protocol-") as tmp:
        tmp = Path(tmp)
        sources = [COMMON / "Src/trajectory_stream.c",
                   APP / "validation_storage_bridge.c",
                   APP / "trajectory_storage_service.c",
                   APP / "trajectory_stream_path_port.c"]
        for name in ("trajectory_stream", "validation_storage_bridge",
                     "trajectory_storage_service", "trajectory_stream_path_port"):
            fixture = (ROOT / "Intercore/Tests" / ("test_" + name + ".c")).read_text()
            fixture = fixture.replace('#include "../', '#include "')
            src = tmp / (name + ".c")
            src.write_text(fixture)
            exe = tmp / name
            subprocess.run(["cc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                "-pthread", "-I" + str(COMMON / "Inc"), "-I" + str(APP),
                str(src)] + [str(p) for p in sources] + ["-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True, timeout=30)
            print("PASS: target protocol fixture:", name, flush=True)


if __name__ == "__main__":
    main()
