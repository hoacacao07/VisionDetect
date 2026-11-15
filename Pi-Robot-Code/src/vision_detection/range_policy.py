"""Pi-side interpretation of the three ESP32 ultrasonic readings.

No simulator truth or object identities are accepted. A missing echo remains
unknown. A short gap may use an explicitly marked, ageing previous measurement
at reduced speed; it never becomes an invented maximum-range measurement.
Directional geometry must be verified before relaxing side-only clearance.
"""

# File responsibilities and provenance: docs/CODE_SOURCES.md (project root).
# Beginner reading order, units and editable settings: docs/CODE_WALKTHROUGH.md.
import math

DEFAULT_RANGE_POLICY = dict(
    enabled=False,
    role="collision_monitor",
    emergency_gap_m=0.30,
    emergency_release_gap_m=0.45,
    directional_enabled=False,
    mount_geometry_verified=False,
    side_yaw_degrees=60.0,
    beam_half_angle_degrees=10.0,
    lateral_uncertainty_m=0.12,
    side_stop_gap_m=0.30,
    side_slow_gap_m=0.65,
    side_speed_limit_mps=0.08,
    missing_grace_s=0.12,
    maximum_history_age_s=0.25,
    assumed_object_approach_mps=2.0,
    uncertain_speed_limit_mps=0.05,
    recovery_clear_hold_s=0.25,
    maximum_brief_stop_s=0.60,
    resume_margin_m=0.15,
    crossing_prediction_s=2.0,
    minimum_crossing_lateral_speed_mps=0.15,
    minimum_fast_closing_speed_mps=0.50,
)


def range_policy_settings(values=None):
    """Merge role-specific defaults and reject invalid clearances, angles and history ages."""
    c = {**DEFAULT_RANGE_POLICY, **(values or {})}
    if c["role"] not in ("collision_monitor", "emergency_only"):
        raise ValueError(
            "range_policy.role must be collision_monitor or emergency_only"
        )
    for key, value in c.items():
        if key == "role":
            continue
        if key in ("enabled", "directional_enabled", "mount_geometry_verified"):
            if type(value) is not bool:
                raise ValueError(f"range_policy.{key} must be boolean")
        elif type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"range_policy.{key} must be positive and finite")
    if not c["missing_grace_s"] <= c["maximum_history_age_s"] <= 0.30:
        raise ValueError(
            "range_policy history must satisfy grace <= maximum age <= 0.30s"
        )
    if c["emergency_release_gap_m"] <= c["emergency_gap_m"]:
        raise ValueError("Emergency release gap must exceed emergency stop gap")
    if not c["side_stop_gap_m"] < c["side_slow_gap_m"]:
        raise ValueError("range_policy side stop must be smaller than side slow gap")
    if not 0 < c["beam_half_angle_degrees"] < c["side_yaw_degrees"] < 90:
        raise ValueError("range_policy requires 0 < beam half-angle < side yaw < 90")
    if max(c["side_speed_limit_mps"], c["uncertain_speed_limit_mps"]) > 0.10:
        raise ValueError("range_policy cautious speed limits must not exceed 0.10 m/s")
    return c


class RangeMemory:
    """Bounded history: closer readings take effect immediately, never averaged."""

    def __init__(self, config):
        """Store one bounded recent range per sensor; no reading is known initially."""
        self.config = config
        self.last = [None] * 3
        self.missing_since = [None] * 3

    def clear(self):
        """Discard every stored echo so a turn or stale input cannot reuse old geometry."""
        self.last = [None] * 3
        self.missing_since = [None] * 3

    def update(self, now, readings, speed, sample_time=None, permit_history=True):
        """Return effective ranges and their provenance at monotonic time now (seconds).

        readings are metres; NaN means unknown. Only collision-monitor mode may
        use a short, shrinking bound from a recent echo. The emergency-only role
        retains raw unknowns and relies on the independent ESP32 interlock.
        """
        c = self.config
        sample_time = now if sample_time is None else min(now, sample_time)
        if not permit_history:
            self.clear()
        result, statuses = [], []
        for i, value in enumerate(readings):
            if value is not None and math.isfinite(value) and value >= 0:
                # Use the telemetry receipt time, not the Pi polling time, so
                # repeated reads of one serial frame cannot refresh its age.
                self.last[i] = (sample_time, value) if permit_history else None
                self.missing_since[i] = None
                result.append(value)
                statuses.append("observed")
                continue
            if self.missing_since[i] is None:
                self.missing_since[i] = now
            previous = self.last[i]
            can_hold = (
                c["enabled"]
                and permit_history
                and previous is not None
                and now - self.missing_since[i] <= c["missing_grace_s"]
                and now - previous[0] <= c["maximum_history_age_s"]
            )
            if can_hold:
                age = max(0, now - previous[0])
                # Allow for robot travel AND an assumed approaching pedestrian.
                # This bound is a test assumption, not a certified human-speed limit.
                value = max(
                    0,
                    previous[1] - (abs(speed) + c["assumed_object_approach_mps"]) * age,
                )
                result.append(value)
                statuses.append("recent_measurement_bound")
            else:
                result.append(math.nan)
                statuses.append("unknown")
        return result, statuses


def directional_ranges(ranges, navigation, config, speed):
    """Return forward candidates and independent side stop/slow conditions.

    Without verified mounting all three ranges retain the original front rule.
    With verified outward-facing side beams, classify the WHOLE angular cone,
    not merely its centre ray. Uncertainty widens the robot's travel corridor.
    This straight-ahead classification must not be used to authorize pivots.
    """
    directional = (
        config["enabled"]
        and config["directional_enabled"]
        and config["mount_geometry_verified"]
    )
    if not directional:
        return list(ranges), False, False
    candidates = [ranges[1]]
    side_stop = side_slow = False
    angle = math.radians(config["side_yaw_degrees"] - config["beam_half_angle_degrees"])
    corridor = navigation["corridor_half_width_m"] + config["lateral_uncertainty_m"]
    for distance in (ranges[0], ranges[2]):
        if not math.isfinite(distance):
            continue  # Unknown is handled independently; never silently cleared.
        overlaps_corridor = distance * math.sin(angle) <= corridor
        if overlaps_corridor:
            # Nearest possible forward projection within the beam is conservative.
            far_angle = math.radians(
                min(90, config["side_yaw_degrees"] + config["beam_half_angle_degrees"])
            )
            candidates.append(max(0, distance * math.cos(far_angle)))
        else:
            side_stop |= distance <= config["side_stop_gap_m"]
            # Increase side caution modestly with forward reaction distance.
            side_slow |= (
                distance
                <= config["side_slow_gap_m"]
                + abs(speed) * navigation["reaction_time_s"]
            )
    return candidates, side_stop, side_slow
