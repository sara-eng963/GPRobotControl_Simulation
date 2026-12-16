"""Mode Testing uses the existing shared serial connection."""
from ...communication.protocol import initialize_command, parse_initialized


class ModeTestingService:
    def __init__(self, connection):
        self.connection = connection

    def initialize(self, node, settings):
        return self.connection.request(
            lambda rid: initialize_command(rid, node, settings),
            lambda line, rid: parse_initialized(line, rid, node, settings), 85)
