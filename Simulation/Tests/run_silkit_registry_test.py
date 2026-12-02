"""Run one existing SIL Kit fixture against a private, bounded registry."""
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time


def run(registry_bin, fixture_bin):
    # Request an unused loopback port; the registry must successfully bind it.
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as reservation:
        reservation.bind(("127.0.0.1", 0))
        port = reservation.getsockname()[1]
    uri = f"silkit://127.0.0.1:{port}"
    with tempfile.TemporaryDirectory(prefix="silkit-fixture-") as work, \
            tempfile.TemporaryFile(mode="w+") as log:
        registry = subprocess.Popen(
            [registry_bin, "--listen-uri", uri], cwd=work,
            stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
        result = 1
        try:
            deadline = time.monotonic() + 8
            while True:
                if registry.poll() is not None:
                    raise RuntimeError(f"Registry exited: {registry.returncode}")
                try:
                    with socket.create_connection(("127.0.0.1", port), timeout=0.2):
                        pass
                    break
                except OSError:
                    if time.monotonic() >= deadline:
                        raise RuntimeError("Registry did not become ready")
                    time.sleep(0.1)
            if registry.poll() is not None:
                raise RuntimeError("Registry exited before fixture startup")
            fixture = subprocess.run(
                [fixture_bin], cwd=work, timeout=75,
                env={**os.environ, "SILKIT_REGISTRY_URI": uri},
                stdin=subprocess.DEVNULL)
            result = fixture.returncode
            if registry.poll() is not None:
                raise RuntimeError("Registry exited during fixture execution")
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
            print(f"SIL Kit fixture failed: {error}", file=sys.stderr)
            result = 1
        finally:
            if registry.poll() is None:
                registry.terminate()
                try:
                    registry.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    registry.kill()
                    registry.wait()
            if result != 0:
                log.seek(0)
                print(log.read(), file=sys.stderr)
        return result if result >= 0 else 1


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit("usage: run_silkit_registry_test.py <registry> <fixture>")
    sys.exit(run(*(str(Path(arg).resolve()) for arg in sys.argv[1:])))
