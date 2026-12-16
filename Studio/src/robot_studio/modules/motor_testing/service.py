"""Motor operations only; shared connection owns transport and handshake."""
from ...communication.protocol import (
    detect_command, parse_detection, apply_node_command, parse_applied,
    save_node_command, parse_saved, verify_node_command, parse_verified,
)


class MotorService:
    def __init__(self, connection):
        self.connection = connection

    def detect(self):
        return self.connection.request(detect_command, parse_detection, 8)

    def apply_node(self, expected, target):
        return self.connection.request(
            lambda rid: apply_node_command(rid, expected, target),
            lambda line, rid: parse_applied(line, rid, target), 15)

    def save_node(self, target):
        return self.connection.request(
            lambda rid: save_node_command(rid, target),
            lambda line, rid: parse_saved(line, rid, target), 15)

    def verify_node(self):
        return self.connection.request(verify_node_command, parse_verified, 8)
