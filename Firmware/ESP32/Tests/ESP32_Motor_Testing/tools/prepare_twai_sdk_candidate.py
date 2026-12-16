"""Prepare isolated v6.1.1 TWAI driver concurrency experiment.
Never modifies IDF_PATH. The upstream PR is unmerged; this is D02-only.
"""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import re

EXPECTED = "ae528af92a480c812958c883e15e7b15ff578288"
def git_blob(data):
    return hashlib.sha1(b"blob " + str(len(data)).encode() + b"\0" + data).hexdigest()

def apply_pinned_patch(original, patch):
    # Apply exact unique contexts rather than rely on git's working-directory
    # prefix behavior inside a nested, potentially ignored build directory.
    text = original.decode("utf-8")
    hunks = re.split(r"^@@ .*?@@.*\n", patch, flags=re.MULTILINE)[1:]
    if len(hunks) != 12:
        raise ValueError("Unexpected upstream patch hunk count")
    for hunk in hunks:
        lines = hunk.splitlines()
        if any(line and line[0] not in " +-" for line in lines):
            raise ValueError("Unsupported patch record")
        old = "\n".join(line[1:] for line in lines if line.startswith((" ", "-")))
        new = "\n".join(line[1:] for line in lines if line.startswith((" ", "+")))
        if not old or text.count(old) != 1 or old == new:
            raise ValueError("Upstream patch context is not unique")
        text = text.replace(old, new, 1)
    return text.encode("utf-8")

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
    patch = Path(__file__).with_name("twai_sdk_race_v611.patch").read_text(encoding="utf-8")
    patched = apply_pinned_patch(original, patch)
    if patched == original:
        p.error("SDK candidate patch had no effect")
    shutil.copytree(source, output)
    try:
        (output / "esp_twai_onchip.c").write_bytes(patched)
        (output / "studio_twai_race_candidate.marker").write_text(EXPECTED + "\n")
    except BaseException:
        shutil.rmtree(output)
        raise
    print("TWAI SDK candidate prepared:", output)
    print("Patched SHA256:", hashlib.sha256((output / "esp_twai_onchip.c").read_bytes()).hexdigest())
if __name__ == "__main__":
    main()
