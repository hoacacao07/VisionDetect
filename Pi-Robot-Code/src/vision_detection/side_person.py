"""Timed permission to pass a tracked person beside the forward corridor.

This relaxes restart hysteresis only. It never clears a stop-zone range, a
missing sensor or a central camera obstacle. Camera/range association is a
prototype geometric check, not proof that a sonar echo belongs to a person.
Future route following should replace the straight corridor with the planned
swept footprint and calibrated uncertainty/depth fusion.
"""

# File responsibilities and provenance: docs/CODE_SOURCES.md (project root).
# Beginner reading order, units and editable settings: docs/CODE_WALKTHROUGH.md.
import math

DEFAULT_SIDE_PERSON = dict(
    enabled=False,
    wait_s=3.0,
    passing_speed_mps=0.05,
    corridor_margin_m=0.20,
    prediction_horizon_s=2.0,
    maximum_observation_gap_s=0.5,
    range_match_tolerance_m=0.35,
    side_beam_yaw_degrees=60.0,
    bearing_tolerance_degrees=20.0,
    restart_margin_m=0.03,
)


def side_person_settings(values=None):
    """Editable assumptions, validated before motor control starts."""
    config = {**DEFAULT_SIDE_PERSON, **(values or {})}
    if type(config["enabled"]) is not bool:
        raise ValueError("side_person.enabled must be boolean")
    for key, value in config.items():
        if key != "enabled" and (
            type(value) not in (int, float) or not math.isfinite(value) or value <= 0
        ):
            raise ValueError(f"side_person.{key} must be positive and finite")
    if config["passing_speed_mps"] > 0.10:
        raise ValueError("side_person passing speed must not exceed 0.10 m/s")
    return config


class SidePersonWait:
    """Observe a side encounter before cautious passing; recheck corridor safety each tick."""

    def __init__(self, values=None):
        """Start with no side encounter; the wait timer begins only on valid observations."""
        self.config = side_person_settings(values)
        self.identities = None
        self.started = self.last_seen = None

    def update(self, now, observations, ranges, navigation, stopping_gap, inhibited):
        """Observations are (detection, metric position, bbox half-width) tuples.

        With emergency-only sonar, the encounter is keyed by occupied sides
        rather than fragile track IDs. Main-policy obstacles still inhibit
        passing. The legacy collision-monitor role additionally requires
        fresh centre/side echoes geometrically consistent with the people.
        """
        c = self.config
        if navigation.get("range_policy", {}).get("role") == "emergency_only":
            # A side encounter is defined by occupied side(s), not unstable
            # tracker IDs. Every tick still checks the actual swept corridor.
            sides = set()
            for detection, position, half_width in observations:
                if detection["label"] != "person" or position is None:
                    continue
                forward, left = position
                if not 0 < forward <= navigation["slow_gap_m"]:
                    continue
                edge = (
                    navigation["corridor_half_width_m"]
                    + half_width
                    + c["corridor_margin_m"]
                )
                if abs(left) <= edge:
                    continue  # Main camera policy handles corridor occupants.
                sides.add(1 if left > 0 else -1)
            if not c["enabled"] or inhibited or not sides:
                # Short detection gaps must not restart a three-second wait.
                if self.last_seen is not None and now - self.last_seen > 1.0:
                    self.identities = self.started = self.last_seen = None
                return False, False
            identity = tuple(sorted(sides))
            if (
                identity != self.identities
                or self.last_seen is None
                or now - self.last_seen > 1.0
            ):
                self.started = now
            self.identities, self.last_seen = identity, now
            return True, now - self.started >= c["wait_s"]
        candidates = []
        blocked = inhibited or not c["enabled"]
        for detection, position, half_width in observations:
            label = detection["label"]
            # No timed exception in the presence of vehicles, even at the side.
            if label in ("car", "truck", "bus", "motorcycle"):
                blocked = True
            if label != "person":
                continue
            if position is None:
                blocked = True
                continue
            forward, left = position
            if not 0 < forward <= navigation["slow_gap_m"]:
                continue
            motion = detection.get("motion") or {}
            velocity = motion.get("relative_velocity_mps") or {}
            lateral = velocity.get("left")
            identity = motion.get("track_id")
            edge = (
                navigation["corridor_half_width_m"]
                + half_width
                + c["corridor_margin_m"]
            )
            # Unknown motion, a lost track, or a possible crossing resets the wait.
            if (
                identity is None
                or lateral is None
                or not math.isfinite(lateral)
                or abs(left) <= edge
                or left * (left + lateral * c["prediction_horizon_s"]) <= 0
                or abs(left + lateral * c["prediction_horizon_s"]) <= edge
            ):
                blocked = True
                continue
            candidates.append((identity, forward, left))
        if not candidates or blocked:
            self.identities = self.started = self.last_seen = None
            return False, False
        identities = tuple(sorted(str(item[0]) for item in candidates))
        if (
            identities != self.identities
            or self.last_seen is None
            or now - self.last_seen > c["maximum_observation_gap_s"]
        ):
            self.started = now
        self.identities, self.last_seen = identities, now
        ready = now - self.started >= c["wait_s"]
        if navigation.get("range_policy", {}).get("role") == "emergency_only":
            # Camera-primary mode uses ultrasound only for the independent
            # emergency-stop condition, not for routine path confirmation.
            return True, ready
        if len(ranges) != 3 or not all(math.isfinite(r) for r in ranges):
            return True, False
        if ranges[1] <= navigation["resume_gap_m"]:
            return True, False
        for index, sign in ((0, 1), (2, -1)):
            distance = ranges[index]
            if distance <= stopping_gap + c["restart_margin_m"]:
                return True, False
            if distance <= navigation["resume_gap_m"]:
                # Sonar measures radial distance, not camera forward distance.
                matching = any(
                    sign * left > 0
                    and abs(
                        math.degrees(math.atan2(left, forward))
                        - sign * c["side_beam_yaw_degrees"]
                    )
                    <= c["bearing_tolerance_degrees"]
                    and abs(math.hypot(forward, left) - distance)
                    <= c["range_match_tolerance_m"]
                    for _, forward, left in candidates
                )
                if not matching:
                    return True, False
        return True, ready
