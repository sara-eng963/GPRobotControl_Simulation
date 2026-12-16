"""Pure desktop authorization state; no Qt or serial I/O.

Firmware remains the authority. Status polling can revoke authorization,
but cannot create a verified initialization or successful preparation.
"""
from dataclasses import dataclass
from ...communication.supply_profile import SUPPLY_PROFILES

@dataclass
class ModeSession:
    state: int = 0
    verified_settings: object = None
    prepared_args: tuple | None = None

    def reset(self):
        self.state = 0
        self.verified_settings = None
        self.prepared_args = None

    def initialized(self, settings):
        self.state = 1
        self.verified_settings = settings
        self.prepared_args = None

    def observe(self, result):
        self.state = result.state
        if self.state in (0, 6):
            self.verified_settings = None
        if self.state != 2 or (self.prepared_args and self.prepared_args[0] != result.mode):
            self.prepared_args = None

    def prepared(self, result, args):
        self.prepared_args = None
        if (self.verified_settings is not None and result.state == 2
                and args and args[0] == result.mode):
            self.prepared_args = tuple(args)

    def invalidate_preparation(self):
        self.prepared_args = None

    def prepare_blocker(self, node, available, settings, args):
        if not available:
            return "Operation pending or disconnected"
        if node is None:
            return "Detect motor first"
        if self.state in (3, 4):
            return "Motor operation in progress"
        if self.verified_settings is None:
            return "Initialize motor first"
        if settings != self.verified_settings:
            return "Common settings changed; initialize again"
        if not SUPPLY_PROFILES[settings.nominal_voltage].regression_motion_qualified:
            return "Supply profile supports isolated initialization; motion profile not qualified"
        if self.state not in (1, 2, 5, 7):
            return "Initialize motor first"
        if not args or args[0] not in (1, 3, 7):
            return "Unsupported mode"
        return None

    def can_start(self, node, available, settings, args):
        return (self.prepare_blocker(node, available, settings, args) is None
                and self.state == 2 and self.prepared_args == tuple(args))
