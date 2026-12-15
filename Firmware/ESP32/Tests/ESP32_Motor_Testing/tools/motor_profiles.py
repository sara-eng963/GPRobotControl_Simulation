"""Per-unit qualification data. Unknown measurements stay unset."""

from dataclasses import asdict, dataclass
import math


@dataclass(frozen=True)
class MotorProfile:
    joint: int
    family: str
    variant: str | None = None
    known_node: int | None = None
    supply_range_v: tuple[float, float] | None = None
    rated_current_a: float | None = None
    reduction: int | None = None
    max_motor_rpm: int | None = None
    identity: tuple[int, int, int, int] | None = None
    # Calibrated limits are independent measurements for each physical fixture.
    calibrated_travel_raw: tuple[int, int] | None = None

    def matches_nameplate(self, nameplate):
        accepted = {self.family, self.variant}
        if self.joint in (1, 3):
            accepted.add("M8010B")
        if self.joint == 2:
            accepted.add("M8025B")
            accepted.discard("M8025")
        return nameplate.upper() in accepted

    def is_j2_reference(self, node, nameplate):
        return self.joint == 2 and node == self.known_node and self.matches_nameplate(nameplate)

    def record(self, nameplate, volts):
        if not nameplate or not math.isfinite(volts) or volts <= 0:
            raise ValueError("A nameplate and positive measured supply voltage are required")
        known_model = self.matches_nameplate(nameplate)
        if known_model and self.supply_range_v and not self.supply_range_v[0] <= volts <= self.supply_range_v[1]:
            raise ValueError(f"Measured supply outside the documented {self.supply_range_v} V range")
        return {"profile": asdict(self), "model": nameplate, "supply_v": volts,
                "nameplate_matches_profile": known_model}


# J1-J3 variants confirmed by operator on 15 Dec 2026; ratings from AVATAR
# 20260730 catalogue pp. 6 and 9. Nominal ratio is not physical calibration.
# max_motor_rpm is a catalogue motor ceiling, not an approved motion speed.
# J2 reference node/1018 observations apply only to that unit. J1/J3 identity
# and calibration stay unset; family aliases preserve historical evidence.
PROFILES = {
    1: MotorProfile(1, "M8010", "M8010BE17B100L", supply_range_v=(32.4, 39.6),
                    rated_current_a=3.5, reduction=101, max_motor_rpm=2000),
    2: MotorProfile(2, "M8025", "M8025BE25B100L", 2, (32.4, 39.6), 7.0, 101, 1500,
                    (0x331, 1, 0x100, 0x237)),
    3: MotorProfile(3, "M8010", "M8010BE17B100L", supply_range_v=(32.4, 39.6),
                    rated_current_a=3.5, reduction=101, max_motor_rpm=2000),
    4: MotorProfile(4, "M6030G9"),
    5: MotorProfile(5, "M6030G9"),
    6: MotorProfile(6, "M6030G9"),
}


def bench_details(args):
    """Collect measured prerequisites once per campaign."""
    if args.model is None:
        args.model = input("Actual actuator nameplate/model: ").strip()
    if args.supply_v is None:
        args.supply_v = float(input("Verified model-rated measured motor supply in volts: ").strip())
    return PROFILES[args.joint].record(args.model, args.supply_v)
