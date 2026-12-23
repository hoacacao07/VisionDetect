"""Shared Pi navigation policy: forward movement with slow/stop/resume decisions.

No simulator reference positions or object names are accepted here. This is a
reactive prototype, not route planning. No echo is UNKNOWN, never clear.
Recent measurements can bridge a bounded short gap with explicit age/margins.
"""

# File responsibilities and provenance: docs/CODE_SOURCES.md (project root).
# Beginner reading order, units and editable settings: docs/CODE_WALKTHROUGH.md.

import math
from .camera_model import focal_length_px
from .tracking import metric_position, front_zone_interval
from .side_person import SidePersonWait
from .range_policy import RangeMemory, range_policy_settings, directional_ranges
from .navigation_vision import navigation_position


class StopGoController:
    """Own stop/slow/restart state independently of rendering and device adapters."""

    def __init__(self, settings, distance_settings):
        """Keep policy configuration separate from camera geometry and runtime state."""
        self.settings = settings
        self.distance_settings = distance_settings
        self.clear_since = None
        self.stopped = True
        self.side_person = SidePersonWait(settings.get("side_person"))
        self.range_config = range_policy_settings(settings.get("range_policy"))
        self.range_memory = RangeMemory(self.range_config)
        self.stop_started = self.stop_cause = self.active_clear_hold = None
        self.emergency_latched = False

    def decide(
        self,
        timestamp,
        health,
        detections,
        ranges_m,
        width,
        height,
        speed_mps,
        range_sample_time=None,
        permit_range_history=True,
        emergency_interlock_confirmed=False,
    ):
        """Return a target forward speed and the reason; never command hardware here."""
        config = self.settings
        reason = None
        range_config = self.range_config
        emergency_only = range_config["role"] == "emergency_only"
        raw_ranges = list(ranges_m)
        ranges_m, range_status = self.range_memory.update(
            timestamp,
            raw_ranges,
            speed_mps,
            range_sample_time,
            permit_range_history and not emergency_only,
        )
        forward_ranges, side_stop, side_slow = directional_ranges(
            ranges_m, config, range_config, speed_mps
        )
        known = [v for v in forward_ranges if math.isfinite(v)]
        nearest = min(known) if known else None
        any_unknown = "unknown" in range_status
        history_used = "recent_measurement_bound" in range_status
        # All distances grow with speed. Keep the configured minimum stop gap.
        braking_margin = (
            max(0, speed_mps) ** 2 / (2 * config["braking_deceleration_mps2"])
            + max(0, speed_mps) * config["reaction_time_s"]
        )
        stopping_gap = config["stop_gap_m"] + braking_margin
        resume_gap = max(
            config["resume_gap_m"], stopping_gap + range_config["resume_margin_m"]
        )
        slow_gap = max(config["slow_gap_m"] + braking_margin, resume_gap)
        if not range_config["enabled"]:
            resume_gap, slow_gap = config["resume_gap_m"], config["slow_gap_m"]
        emergency_threshold = range_config["emergency_gap_m"] + braking_margin
        close_emergency_return = emergency_only and any(
            math.isfinite(v) and v <= emergency_threshold for v in ranges_m
        )
        if close_emergency_return:
            self.emergency_latched = True
        elif self.emergency_latched and all(
            math.isfinite(v) and v >= range_config["emergency_release_gap_m"]
            for v in ranges_m
        ):
            self.emergency_latched = False
        if emergency_only:
            # Echo absence is not a navigation obstacle in camera-primary mode.
            # Raw unknowns remain visible; a close measured return still stops.
            nearest = None
            side_stop = side_slow = False
        source = "front_range" if nearest is not None else "unavailable"
        if health.get("alert"):
            reason = "camera_blocked"
        elif health.get("status") == "checking_visibility":
            # Stop during debounce, before the confirmed warning appears.
            reason = "camera_visibility_uncertain"
        if not emergency_only and (any_unknown or nearest is None):
            reason = reason or "range_sensor_unavailable"
        if emergency_interlock_confirmed and not any(
            math.isfinite(v) and v < range_config["emergency_release_gap_m"]
            for v in ranges_m
        ):
            self.emergency_latched = False
        if emergency_only and (close_emergency_return or self.emergency_latched):
            reason = reason or "ultrasonic_emergency_stop"
        if side_stop:
            reason = reason or "side_obstacle_too_close"
        # A central object with an unknown/clipped base must not be ignored.
        assessments = []
        object_speed_cap = config["cruise_speed_mps"]
        observations = []
        visual_history_used = False
        camera_blocks_restart = False
        for index, detection in enumerate(detections):
            assessment = dict(
                observation_index=index,
                label=detection["label"],
                track_id=(detection.get("motion") or {}).get("track_id"),
                status="distance_uncertain",
            )
            assessments.append(assessment)
            if not detection.get("tracking_active", True):
                assessment["status"] = detection.get(
                    "navigation_relevance", "outside_monitoring_distance"
                )
                continue
            profile = detection.get("navigation_profile") or {}
            object_stop = (
                max(config["stop_gap_m"], profile.get("stop_gap_m", 0)) + braking_margin
            )
            object_slow = max(slow_gap, profile.get("slow_gap_m", 0) + braking_margin)
            object_resume = max(
                resume_gap, object_stop + range_config["resume_margin_m"]
            )
            position, visual_bound = navigation_position(
                detection,
                width,
                height,
                self.distance_settings,
                speed_mps,
                metric_position,
            )

            box = detection["bbox_xyxy"]
            if position is None:
                observations.append((detection, None, 0.0))
                # Fraction is the width of the central image band, centred at 50%.
                half_band = config.get("unknown_range_center_fraction", 0.2) / 2
                if box[0] < width * (0.5 + half_band) and box[2] > width * (
                    0.5 - half_band
                ):
                    reason = reason or "central_object_range_unknown"
                continue
            forward, left = position
            focal = focal_length_px(self.distance_settings, width)
            half_width = (box[2] - box[0]) * forward / (2 * focal)
            observations.append((detection, position, half_width))
            if (
                forward >= 0
                and abs(left) <= config["corridor_half_width_m"] + half_width
            ):
                visual_history_used |= (
                    detection.get("observation_status") == "prediction_only"
                )
                gap = max(0, forward - config["front_offset_m"])
                assessment.update(
                    status="ahead_distant",
                    estimated_gap_m=round(gap, 2),
                    stop_gap_m=round(object_stop, 2),
                )
                if gap <= object_stop:
                    assessment["status"] = "stop_zone"
                    reason = reason or "obstacle_in_stop_zone"
                elif gap < object_slow:
                    assessment["status"] = "slow_zone"
                    fraction = max(
                        config.get("minimum_slow_speed_fraction", 0.2),
                        min(
                            1,
                            (gap - object_stop) / max(0.01, object_slow - object_stop),
                        ),
                    )
                    object_speed_cap = min(
                        object_speed_cap, config["cruise_speed_mps"] * fraction
                    )
                camera_blocks_restart |= gap <= object_resume
                if nearest is None or gap < nearest:
                    nearest, source = gap, (
                        "camera_recent_bound"
                        if visual_bound
                        else "camera_ground_estimate"
                    )
            else:
                assessment["status"] = "outside_path"
            # Forecast relative trajectories against an expanded robot/object
            # footprint, not class membership. A fast approaching vehicle can
            # matter before reaching the current-distance stop zone.
            velocity = (detection.get("motion") or {}).get(
                "relative_velocity_mps"
            ) or {}
            vf, vl = velocity.get("forward", 0), velocity.get("left")
            if (
                range_config["enabled"]
                and all(v is not None and math.isfinite(v) for v in (vf, vl))
                and max(abs(vf), abs(vl))
                >= range_config["minimum_crossing_lateral_speed_mps"]
            ):
                entry, _ = front_zone_interval(
                    (forward, left),
                    (vf, vl),
                    dict(
                        near_m=0,
                        far_m=object_slow + config["front_offset_m"],
                        width_m=2
                        * (
                            config["corridor_half_width_m"]
                            + half_width
                            + range_config["lateral_uncertainty_m"]
                        ),
                        prediction_horizon_s=range_config["crossing_prediction_s"],
                    ),
                )
                approaching_now = vf <= -range_config[
                    "minimum_fast_closing_speed_mps"
                ] or (
                    abs(vl) >= range_config["minimum_crossing_lateral_speed_mps"]
                    and vl * left < 0
                )
                if entry is not None and (entry > 0 or approaching_now):
                    assessment.update(
                        status="predicted_path_collision", predicted_entry_s=entry
                    )
                    reason = reason or "crossing_object_in_path"
        if nearest is not None and nearest <= stopping_gap:
            reason = reason or "obstacle_in_stop_zone"
        side_wait, side_ready = self.side_person.update(
            timestamp,
            observations,
            ranges_m,
            config,
            stopping_gap,
            bool(reason) or camera_blocks_restart,
        )
        if side_wait and not side_ready:
            reason = reason or "observing_side_person"
        # Cars and people in the corridor must wait for clearance, not trigger
        # a reactive pivot just because a timer expired.
        wait_for_person_or_vehicle = any(
            d["label"] in ("person", "car", "truck", "bus", "motorcycle")
            for d in detections
        )
        # Hysteresis and a clear-time requirement prevent motor chatter. An
        # obstacle just outside the stop boundary must not trigger a restart.
        if reason:
            if not self.stopped:
                self.stop_started = timestamp
                self.stop_cause = reason
            elif self.stop_cause is None or reason != "range_sensor_unavailable":
                # A later missing echo must not downgrade a real obstacle stop
                # into a brief sensor-only stop with faster restart permission.
                self.stop_cause = reason
            self.stopped = True
            self.clear_since = self.active_clear_hold = None
        elif self.stopped:
            if (
                camera_blocks_restart or (nearest is not None and nearest <= resume_gap)
            ) and not side_ready:
                self.clear_since = None
                reason = "waiting_for_clearance"
            else:
                if self.clear_since is None:
                    self.clear_since = timestamp
                    brief_range_stop = (
                        range_config["enabled"]
                        and self.stop_cause == "range_sensor_unavailable"
                        and self.stop_started is not None
                        and timestamp - self.stop_started
                        <= range_config["maximum_brief_stop_s"]
                    )
                    self.active_clear_hold = (
                        min(
                            config["clear_hold_s"],
                            range_config["recovery_clear_hold_s"],
                        )
                        if brief_range_stop
                        else config["clear_hold_s"]
                    )
                if timestamp - self.clear_since < self.active_clear_hold:
                    reason = "confirming_clear_path"
                else:
                    self.stopped = False
                    self.stop_started = self.stop_cause = None
        target = 0.0 if self.stopped else config["cruise_speed_mps"]
        if target and nearest is not None and nearest < slow_gap:
            target *= max(
                config.get("minimum_slow_speed_fraction", 0.2),
                min(
                    1,
                    (nearest - config["stop_gap_m"])
                    / (slow_gap - config["stop_gap_m"]),
                ),
            )
        target = min(target, object_speed_cap)
        if target and side_ready:
            target = min(target, self.side_person.config["passing_speed_mps"])
            reason = "passing_side_person_cautiously"
        if target and side_slow:
            target = min(target, range_config["side_speed_limit_mps"])
            reason = "side_clearance_caution"
        if target and history_used:
            target = min(target, range_config["uncertain_speed_limit_mps"])
            reason = "brief_range_gap_caution"
        if target and visual_history_used:
            target = min(target, range_config["uncertain_speed_limit_mps"])
            reason = "brief_visual_gap_caution"
        # A speed cap is a caution, not a clear path. Keep any more specific
        # reason above and identify the nearest in-path object when possible.
        if not reason and 0 < target < config["cruise_speed_mps"]:
            slow_objects = [a for a in assessments if a["status"] == "slow_zone"]
            if slow_objects:
                closest = min(slow_objects, key=lambda a: a["estimated_gap_m"])
                reason = f"slowing_for_{closest['label']}"
            else:
                reason = "slowing_for_obstacle"
        return dict(
            object_assessments=assessments,
            visual_history_used=visual_history_used,
            ultrasonic_role=range_config["role"],
            ultrasonic_emergency_threshold_m=round(emergency_threshold, 3),
            ultrasonic_unknown=any_unknown,
            range_status=range_status,
            effective_ranges_m=[
                round(v, 3) if math.isfinite(v) else None for v in ranges_m
            ],
            range_history_used=history_used,
            directional_ranges_active=(
                range_config["enabled"]
                and range_config["directional_enabled"]
                and range_config["mount_geometry_verified"]
            ),
            resume_threshold_m=round(resume_gap, 3),
            slow_threshold_m=round(slow_gap, 3),
            side_person_wait_active=side_wait,
            side_person_passing_allowed=side_ready,
            wait_for_person_or_vehicle=wait_for_person_or_vehicle,
            state=(
                "STOP"
                if target == 0
                else "SLOW" if target < config["cruise_speed_mps"] else "MOVE"
            ),
            target_speed_mps=round(target, 3),
            reason=reason or "path_clear",
            nearest_gap_m=round(nearest, 3) if nearest is not None else None,
            limiting_source=source,
            stopping_threshold_m=round(stopping_gap, 3),
        )
