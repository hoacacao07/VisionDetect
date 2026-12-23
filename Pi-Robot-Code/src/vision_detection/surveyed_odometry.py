"""Surveyed start, wheel travel and gyro heading for short supervised routes.

A fresh USB GPS fix remains a link-health requirement. It never snaps a wheel
estimate to a path or resets uncertainty. See docs/LOCALIZATION.md.
"""
import math
import sys
import time

from .mission_api import MissionMailbox
from .route_navigation import Pose, RouteMission, wrap


def validate_survey_settings(route, config):
    """Reject missing measurements, placeholders and relaxed limits."""
    if config.get("bounds_verified") is not True:
        raise ValueError("Verify loaded odometry drift bounds on site before using surveyed_odometry")
    for key in ("start_error_m", "wheel_drift_fraction", "drift_m_per_s",
                "turn_drift_m_per_rad"):
        value = config.get(key)
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"Measure a positive finite {key}")
    heading = config.get("initial_heading_degrees")
    if type(heading) not in (int, float) or not math.isfinite(heading):
        raise ValueError("Measure initial_heading_degrees")
    if not config["start_error_m"] < route["navigation"]["maximum_uncertainty_m"] <= 0.35:
        raise ValueError("Starting error must fit within the approved 0.35 m ceiling")


def drift(config, metres, seconds, radians):
    """Conservative additive error budget, including pauses and pivots."""
    return (metres * config["wheel_drift_fraction"]
            + seconds * config["drift_m_per_s"]
            + radians * config["turn_drift_m_per_rad"])


def check_trip(route, config, xy, heading, error, destination):
    """Reject orders already too long under nominal travel and turn times."""
    _, points, distance, seconds = route.plan_from_position(xy, destination, heading)
    turns = 0.0
    for a, b in zip(points, points[1:]):
        if a == b:
            continue
        angle = math.atan2(b[1] - a[1], b[0] - a[0])
        turns += abs(wrap(angle - heading))
        heading = angle
    expected = error + drift(config, distance, seconds, turns)
    if expected >= route.data["navigation"]["maximum_uncertainty_m"]:
        raise ValueError(f"Estimated position error {expected:.3f} m exceeds budget. Choose a closer surveyed stop.")
    return expected


class SurveyMission(RouteMission):
    """Enforce the same budget even if a client skips route preview."""

    def __init__(self, route, config):
        super().__init__(route)
        self.bounds = config

    def _begin_route(self, destination, pose, *, returning=False):
        # Recovery always tries the nearest checkpoint under live safety limits.
        if not returning:
            check_trip(self.map, self.bounds, (pose.x, pose.y), pose.yaw,
                       pose.uncertainty_m, destination)
        super()._begin_route(destination, pose, returning=returning)


class SurveyMailbox(MissionMailbox):
    def __init__(self, route, port, config):
        super().__init__(route, port)
        self.bounds = config

    def preview_route(self, checkpoint):
        with self.lock:
            result = super().preview_route(checkpoint)
            pose = self.status["mission"]["pose"]
            result["estimated_position_error_m"] = check_trip(
                self.map, self.bounds, (pose["x_m"], pose["y_m"]),
                pose["yaw_rad"], pose["uncertainty_m"], checkpoint)
            return result


class SurveyOdometry:
    """One physical placement per process, with no in-motion resets."""

    def __init__(self, route, config):
        self.route, self.config = route, config
        self.previous = self.pose = None
        self.max_age = 0.25

    def _check(self, sample):
        if (sample is None or sample.odometry_source != "photo_inferred_direction"
                or sample.photo_fault_mask
                or any(age is None or not -0.05 <= age <= self.max_age
                       for age in (sample.age_s, sample.wheel_feedback_age_s))
                or not all(math.isfinite(x) for x in (
                    sample.left_travel_m, sample.right_travel_m, sample.heading_deg,
                    sample.gyro_z_dps, sample.left_speed_mps, sample.right_speed_mps))):
            raise RuntimeError("Surveyed position lost. Inspect encoders and gyro before restarting.")

    def confirm(self, link):
        """Require a human at a measured mark before the API accepts orders."""
        validate_survey_settings(self.route.data, self.config)
        if not sys.stdin or not sys.stdin.isatty() or self.pose is not None:
            raise RuntimeError("Start surveyed delivery in an interactive terminal at a surveyed checkpoint.")
        choices = [k for k, v in self.route.nodes.items() if v.get("checkpoint", True)]
        heading = self.config["initial_heading_degrees"]
        print(f"Hold the robot still, centered on a surveyed mark facing {heading} degrees from map +X.")
        print("Surveyed start options:", ", ".join(choices))
        try:
            key = input("Type the exact checkpoint ID to confirm physical placement, or Enter to abort: ").strip()
        except EOFError as exc:
            raise RuntimeError("Start placement not confirmed") from exc
        if key not in choices:
            raise ValueError("Unknown or unconfirmed surveyed checkpoint")
        start = link.latest()
        self._check(start)
        time.sleep(0.55)
        sample = link.latest()
        self._check(sample)
        if (sample.esp_ms <= start.esp_ms or sample.wheel_pulses != start.wheel_pulses
                or len(sample.wheel_pulses) != 4
                or abs(sample.heading_deg - start.heading_deg) > 0.5
                or any(abs(v) > 0.001 for v in (sample.left_speed_mps, sample.right_speed_mps))):
            raise RuntimeError("Cannot anchor while moving or missing live wheel samples")
        self.previous = sample
        self.last_time = time.monotonic()
        self.pose = Pose(*self.route.nodes[key]["xy"], math.radians(heading),
                         sample.received_at, self.config["start_error_m"])

    def update(self, now, sample, fix):
        """Integrate signed side travel, and charge time even during GPS loss."""
        if self.pose is None:
            raise RuntimeError("Surveyed starting position required")
        self._check(sample)
        old = self.previous
        dt = now - self.last_time
        if (sample.esp_ms < old.esp_ms or not 0 <= dt <= self.max_age
                or sample.received_at - old.received_at > self.max_age):
            raise RuntimeError("Odometry interrupted. Re-establish surveyed start.")
        dl = sample.left_travel_m - old.left_travel_m
        dr = sample.right_travel_m - old.right_travel_m
        turn = wrap(math.radians(sample.heading_deg - old.heading_deg))
        mid = self.pose.yaw + turn / 2
        self.pose.x += (dl + dr) / 2 * math.cos(mid)
        self.pose.y += (dl + dr) / 2 * math.sin(mid)
        self.pose.yaw = wrap(self.pose.yaw + turn)
        self.pose.uncertainty_m += drift(self.config, (abs(dl) + abs(dr)) / 2, dt, abs(turn))
        self.previous, self.last_time = sample, now
        if not fix or not 0 <= now - fix["received_at"] <= self.route.data["navigation"]["maximum_fix_age_s"]:
            return None
        # RouteMission rejects excess uncertainty before dispatch and on each tick.
        self.pose.fix_time = fix["received_at"]
        return self.pose
