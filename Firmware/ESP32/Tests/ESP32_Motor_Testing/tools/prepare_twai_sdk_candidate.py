"""Prepare isolated v6.1.1 TWAI driver concurrency experiment.
Never modifies IDF_PATH. The upstream PR is unmerged; this is D02-only.
"""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import subprocess

EXPECTED = "ae528af92a480c812958c883e15e7b15ff578288"
def git_blob(data):
    return hashlib.sha1(b"blob " + str(len(data)).encode() + b"\0" + data).hexdigest()

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--idf", type=Path, default=os.environ.get("IDF_PATH"))
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    if not a.idf:
        p.error("IDF_PATH missing")
    source = Path(a.idf).resolve() / "components" / "esp_driver_twai"
    output = a.output.resolve()
    if output.name != "esp_driver_twai" or output.exists() or output.is_relative_to(Path(a.idf).resolve()):
        p.error("Use a new esp_driver_twai directory outside IDF_PATH")
    original = (source / "esp_twai_onchip.c").read_bytes().replace(b"\r\n", b"\n")
    if git_blob(original) != EXPECTED:
        p.error("Installed esp_twai_onchip.c differs from pinned upstream v6.1.1; do not force patch")
    patch = Path(__file__).with_name("twai_sdk_race_v611.patch").resolve()
    shutil.copytree(source, output)
    try:
        (output / "esp_twai_onchip.c").write_bytes(original)
        subprocess.run(["git", "apply", "--check", str(patch)], cwd=output, check=True)
        subprocess.run(["git", "apply", str(patch)], cwd=output, check=True)
        (output / "studio_twai_race_candidate.marker").write_text(EXPECTED + "\n")
    except BaseException:
        shutil.rmtree(output)
        raise
    print("TWAI SDK candidate prepared:", output)
    print("Patched SHA256:", hashlib.sha256((output / "esp_twai_onchip.c").read_bytes()).hexdigest())
if __name__ == "__main__":
    main()
