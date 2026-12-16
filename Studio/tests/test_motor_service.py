import pytest

from robot_studio.communication.protocol import ProtocolError
from robot_studio.modules.motor_testing.service import MotorService


class FakeTransport:
    def __init__(self, ready="STUDIO_READY,1"):
        self.lines = [ready]
        self.sent = []

    def send_line(self, line):
        self.sent.append(line)
        request = line.split(",")[1]
        self.lines.append(f"STUDIO,1,{request},OK,3,5,3,2,1044,1")

    def read_line(self, deadline):
        if not self.lines:
            raise TimeoutError
        return self.lines.pop(0)


def test_requires_handshake():
    transport = FakeTransport()
    with pytest.raises(ProtocolError):
        MotorService(transport).detect()
    assert transport.sent == []


def test_repeatable_detection():
    transport = FakeTransport()
    service = MotorService(transport)
    service.handshake()
    assert service.detect().node == 3
    assert service.detect().configured_node == 3
    assert len(transport.sent) == 2
    assert all(line.startswith("DETECT,") for line in transport.sent)


def test_wrong_firmware():
    transport = FakeTransport("STUDIO_READY,2")
    with pytest.raises(ProtocolError):
        MotorService(transport).handshake()
    assert transport.sent == []
