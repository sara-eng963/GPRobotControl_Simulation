"""Mode Testing uses the existing shared serial connection."""
from ...communication.protocol import initialize_command, parse_initialized, mode_command, parse_mode_state, motion_preflight_command


class ModeTestingService:
    def __init__(self, connection):
        self.connection = connection

    def initialize(self, node, settings):
        return self.connection.request(
            lambda rid: initialize_command(rid, node, settings),
            lambda line, rid: parse_initialized(line, rid, node, settings), 85)

    def operation(self, name, mode=None, settling=None):
        if name == "PREPARE" and mode == 7:
            profile = settling
            return self.connection.request(
                lambda rid: motion_preflight_command(rid, profile), parse_mode_state,
                profile.duration_ms/1000 + 10)
        return self.connection.request(
            lambda rid: mode_command(rid, name, mode, settling), parse_mode_state,
            15 if name == "PREPARE" else 5)
