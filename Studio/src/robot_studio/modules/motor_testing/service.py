"""Motor Testing operations; connection management is shared."""

from ...communication.protocol import detect_command, parse_detection


class MotorService:
    def __init__(self, connection):
        self.connection = connection

    def detect(self):
        return self.connection.request(detect_command, parse_detection, 8)
