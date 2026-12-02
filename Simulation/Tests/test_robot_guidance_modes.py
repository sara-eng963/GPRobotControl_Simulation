"""The retired partial guidance modes must fail before network or NOR setup."""
import itertools
import os
import pathlib
import subprocess
import sys
import tempfile

binary = str(pathlib.Path(sys.argv[1]).resolve())
keys = ("HAND_GUIDING_DRY_RUN", "HAND_GUIDING_SIM_MOTION",
        "HAND_GUIDING_VIRTUAL_FT")
with tempfile.TemporaryDirectory(prefix="robot-guidance-modes-") as work:
    for values in itertools.product("01", repeat=3):
        if len(set(values)) == 1:
            continue  # Valid modes are covered by the live integration tests.
        result = subprocess.run([binary], cwd=work,
            env={**os.environ, **dict(zip(keys, values))},
            capture_output=True, text=True, timeout=3)
        assert result.returncode == 1, (values, result)
        assert "unsupported guidance mode" in result.stderr, (values, result.stderr)
        assert not list(pathlib.Path(work).iterdir()), "startup created artifacts"
        print("PASS: rejects partial guidance configuration", values)
