"""Reactive, gyro-bounded pivots using the existing two motor-side commands.

No steering servo, scene coordinates or route waypoints are used. Left wheels
reverse while right wheels advance for a left pivot; signs swap for a right
pivot. Three front sonars cannot establish rear/side clearance, so autonomous
backwards translation is deliberately absent. Physical use needs a verified
swept footprint; this is a limited reactive prototype, not complete navigation.
"""

# File responsibilities and provenance: docs/CODE_SOURCES.md (project root).
# Beginner reading order, units and editable settings: docs/CODE_WALKTHROUGH.md.

import math

DEFAULT_STEERING = dict(
    enabled=False,
    pivot_speed_mps=0.08,
    pivot_angle_degrees=40.0,
    minimum_observed_clearance_m=0.30,
    side_choice_margin_m=0.05,
    obstacle_wait_s=0.6,
    person_wait_s=2.0,
    stopped_speed_mps=0.03,
    settle_time_s=0.5,
    maximum_pivot_time_s=5.0,
    rotation_reset_threshold_dps=3.0,
)


def steering_settings(values=None):
    """Validate before touching devices; unknown/unsafe speeds are not guessed."""
    settings = {**DEFAULT_STEERING, **(values or {})}
    if type(settings["enabled"]) is not bool:
        raise ValueError("steering.enabled must be a boolean")
    for key, value in settings.items():
        if key != "enabled" and (
            type(value) not in (int, float) or not math.isfinite(value) or value <= 0
        ):
            raise ValueError(f"steering.{key} must be positive and finite")
    if settings["pivot_speed_mps"] > 0.15 or settings["pivot_angle_degrees"] > 90:
        raise ValueError(
            "Reactive pivots require speed <=0.15m/s and angle <=90 degrees"
        )
    return settings


class SkidSteer:
    """Stop, choose observed clearance, pivot by gyro angle, then reacquire vision."""

    def __init__(self, settings=None):
        """Initialize the optional pivot state machine; it begins idle with no turn authorized."""
        self.config = steering_settings(settings)
        self.phase = "idle"
        self.obstacle_since = None
        self.started = self.settled_at = None
        self.start_heading = 0.0
        self.direction = 1
        self.fault = None

    def cancel(self):
        """Fresh sensor faults cancel manoeuvres; recovery must start from rest."""
        self.phase = "idle"
        self.obstacle_since = None

    def targets(self, now, state, perception, decision, inhibited=False):
        """Return side targets plus decision overrides, or None for straight policy."""
        if not self.config["enabled"]:
            return None
        if inhibited:
            self.cancel()
            return None
        c = self.config
        ranges = state.ranges_m
        if not all(math.isfinite(v) for v in (*ranges, state.heading_deg)):
            was_turning = self.phase in ("pivot", "settle")
            self.cancel()
            return (
                (0.0, 0.0, dict(state="STOP", reason="pivot_sensor_unavailable"))
                if was_turning
                else None
            )
        if self.fault:
            return 0.0, 0.0, dict(state="STOP", reason=self.fault)
        if self.phase == "pivot":
            if min(ranges) < c["minimum_observed_clearance_m"]:
                self.fault = "pivot_clearance_lost"
                return 0.0, 0.0, dict(state="STOP", reason=self.fault)
            change = (state.heading_deg - self.start_heading + 180) % 360 - 180
            progress = self.direction * change
            if now - self.started >= c["maximum_pivot_time_s"]:
                self.fault = "pivot_timeout"
                return 0.0, 0.0, dict(state="STOP", reason=self.fault)
            if progress >= c["pivot_angle_degrees"]:
                self.phase, self.settled_at = "settle", now
            else:
                # Slow the final part of the pivot to reduce angular overshoot.
                fraction = max(
                    0.45, min(1.0, (c["pivot_angle_degrees"] - progress) / 15)
                )
                speed = c["pivot_speed_mps"] * fraction
                return (
                    -self.direction * speed,
                    self.direction * speed,
                    dict(
                        state="TURN_LEFT" if self.direction > 0 else "TURN_RIGHT",
                        reason="gyro_bounded_pivot",
                        turn_progress_degrees=round(progress, 1),
                    ),
                )
        if self.phase == "settle":
            # Never move on a frame captured facing the previous direction.
            if (
                now - self.settled_at < c["settle_time_s"]
                or perception["capture_time"] <= self.settled_at
                or abs(state.gyro_z_dps) > c["rotation_reset_threshold_dps"]
            ):
                return 0.0, 0.0, dict(state="STOP", reason="reacquiring_after_pivot")
            self.cancel()
            return 0.0, 0.0, dict(state="STOP", reason="pivot_complete")

        if decision.get("wait_for_person_or_vehicle"):
            # Human/vehicle waits are resolved by fresh clearance, never by a
            # time-triggered pivot. Existing in-progress pivots settle above.
            self.obstacle_since = None
            return None
        eligible = decision["reason"] in (
            "obstacle_in_stop_zone",
            "waiting_for_clearance",
            "central_object_range_unknown",
        )
        if not eligible:
            self.obstacle_since = None
            return None
        if self.obstacle_since is None:
            self.obstacle_since = now
        # A person is given extra time to leave. This uses actual detections,
        # never the scenario's pedestrian coordinates or phase label.
        person_seen = any(d["label"] == "person" for d in perception["detections"])
        wait = c["person_wait_s"] if person_seen else c["obstacle_wait_s"]
        side_speed = max(abs(state.left_speed_mps), abs(state.right_speed_mps))
        if now - self.obstacle_since < wait or side_speed > c["stopped_speed_mps"]:
            return 0.0, 0.0, dict(state="STOP", reason="braking_before_pivot")
        if min(ranges) < c["minimum_observed_clearance_m"]:
            return 0.0, 0.0, dict(state="STOP", reason="insufficient_pivot_clearance")
        # A small tie favours left, preventing noise from flipping direction.
        self.direction = -1 if ranges[2] > ranges[0] + c["side_choice_margin_m"] else 1
        self.phase, self.started, self.start_heading = "pivot", now, state.heading_deg
        speed = c["pivot_speed_mps"]
        return (
            -self.direction * speed,
            self.direction * speed,
            dict(
                state="TURN_LEFT" if self.direction > 0 else "TURN_RIGHT",
                reason="gyro_bounded_pivot",
                turn_progress_degrees=0.0,
            ),
        )
