"""Desktop mirror of motor_supply_profile.h; voltage is raw 0x6079 / 327.
Bench bands are not model identity or vendor operating limits.
"""
from dataclasses import dataclass

@dataclass(frozen=True)
class SupplyProfile:
    nominal: int
    min_decivolts: int
    max_decivolts: int
    regression_motion_qualified: bool

SUPPLY_PROFILES = {
    36: SupplyProfile(36, 324, 396, True),
    24: SupplyProfile(24, 216, 264, False),
}

def supply_matches(nominal, raw):
    profile = SUPPLY_PROFILES.get(nominal)
    return bool(profile and 0 <= raw <= 65535 and
                profile.min_decivolts * 327 <= raw * 10 <= profile.max_decivolts * 327)

def observed_supply_band(raw):
    return next((nominal for nominal in SUPPLY_PROFILES if supply_matches(nominal, raw)), None)
