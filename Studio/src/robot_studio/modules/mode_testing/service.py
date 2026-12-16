"""Mode Testing uses the existing shared serial connection."""
from ...communication.protocol import initialize_command, parse_initialized, mode_command, parse_mode_state


class ModeTestingService:
    def __init__(self, connection):
        self.connection = connection

    def initialize(self, node, settings, pending_clearance_confirmed=False):
        return self.connection.request(
            lambda rid: initialize_command(rid, node, settings, pending_clearance_confirmed),
            lambda line, rid: parse_initialized(line, rid, node, settings), 85)

    def operation(self, name, mode=None, settling=None):
        timeout = (35 if mode == 7 else 15) if name == "PREPARE" else 5
        return self.connection.request(
            lambda rid: mode_command(rid, name, mode, settling), parse_mode_state,
            timeout)
