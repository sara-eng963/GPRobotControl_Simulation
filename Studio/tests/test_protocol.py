import pytest

from robot_studio.communication.protocol import (
    DeviceError, ProtocolError, detect_command, parse_detection,
)


def test_valid_detection():
    result = parse_detection("STUDIO,1,42,OK,3,5,3,2,1044,1", 42)
    assert (result.node, result.configured_node, result.statusword) == (3, 3, 0x0414)
    assert detect_command(42) == "DETECT,42"


@pytest.mark.parametrize("line", [
    "STUDIO,2,42,OK,3,5,3,2,1044,1",
    "STUDIO,1,43,OK,3,5,3,2,1044,1",
    "STUDIO,1,42,OK,3,5,1,2,1044,1",
    "STUDIO,1,42,OK,0,5,0,2,1044,1",
    "STUDIO,1,42,OK,127,5,127,2,1044,1",
    "STUDIO,1,42,OK,3,0,3,2,1044,1",
    "STUDIO,1,42,OK,3,5,3,65536,1044,1",
    "STUDIO,1,42,OK,3,5,3,2,1044",
    "STUDIO,1,42,OK,3,5,3,2,1044,1,0",
])
def test_invalid_detection(line):
    with pytest.raises(ProtocolError):
        parse_detection(line, 42)


def test_device_error():
    with pytest.raises(DeviceError, match="SDO_TIMEOUT"):
        parse_detection("STUDIO,1,42,ERR,SDO_TIMEOUT", 42)
