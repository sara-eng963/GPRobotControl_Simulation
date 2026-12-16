"""Presentation-only interpretation of the AVATAR manual dictionary."""

import json
from importlib.resources import files

DICTIONARY = json.loads(
    files(__package__).joinpath("avatar_object_dictionary.json").read_text(encoding="utf-8")
)


def _bits(address, value, mode):
    obj = DICTIONARY["objects"][address]
    labels = []
    for bit, label in obj["bits"].items():
        if value & (1 << int(bit)):
            if address == "0x6041" and bit == "10":
                label = {1: "Target position reached indication",
                         3: "Target speed reached indication"}.get(mode, label)
            labels.append(f"Bit {bit}: {label}")
    for bit, meanings in obj.get("bit_fields", {}).items():
        # The manual's bit 6 distinction concerns position mode.
        if mode == 1:
            labels.append(f"Bit {bit} = {(value >> int(bit)) & 1}: "
                          + meanings[str((value >> int(bit)) & 1)])
    unknown = [str(bit) for bit in obj["undefined_bits"] if value & (1 << bit)]
    if unknown:
        labels.append("Undefined bits set: " + ", ".join(unknown))
    return "; ".join(labels) or "No defined indication bits set"


def detection_meanings(result):
    """The labels describe raw bits; they are not a drive-state or safety verdict."""
    objects = DICTIONARY["objects"]
    heartbeat = DICTIONARY["heartbeat"]["values"].get(str(result.nmt))
    nmt = {4: "Stopped", 5: "Operational", 127: "Pre-operational"}.get(result.nmt, "Unknown")
    if heartbeat:
        nmt += " (AVATAR: " + heartbeat["label"] + ")"
    return {
        "node": f"CAN node {result.node}",
        "nmt": nmt,
        "configured_node": "Device address; matches detected node" if
            result.node == result.configured_node else "Configured address differs from observed heartbeat address",
        "save_flag": {0: "Parameter not saved", 1: "Save in progress", 2: "Storage completed"}[result.save_flag],
        "controlword": _bits("0x6040", result.controlword, result.mode),
        "statusword": _bits("0x6041", result.statusword, result.mode),
        "mode": objects["0x6060"]["values"].get(str(result.mode), "Not defined in manual"),
    }
