"""ROBOT DECISION STEP: freshness + stop/go + optional bounded skid-steer pivots.

Pure Python with no camera, serial or model imports, so every STOP path can be
unit-tested. robot_runtime.py calls step() once per control tick and sends the
returned applied_motor_speed_mps to the ESP32 every tick, including zero.

Stale critical inputs force STOP. NaN means unknown, never clear. A short
range gap may use an explicitly labelled, age-bounded previous measurement at
reduced speed in collision-monitor mode. In the default emergency-only sonar
role, missing echoes remain unknown diagnostics; close returns still brake
locally on the ESP32. Stale camera/link/gyro inputs remain stopping faults.

Robot speed is derived from travel: photo pulses when calibrated, otherwise an
explicit command estimate. Single-channel direction and wheel slip remain uncertain.
The stop/slow distance uses that estimate raised by sensors.speed_estimate_margin,
which adds allowance but cannot bound unmeasured slip, load changes or stopping distance.
"""

# File responsibilities and provenance: docs/CODE_SOURCES.md (project root).
# Beginner reading order, units and editable settings: docs/CODE_WALKTHROUGH.md.

import math
from .longitudinal_control import StopGoController
from .motion_limits import limited_speed
from .skid_steer import SkidSteer


def _finite(value):
    """Accept a usable numeric measurement; None and NaN remain unknown."""
    return value is not None and math.isfinite(value)


def safety_overrides(now, started, link_state, perception, sensors, control):
    """Reasons that force STOP regardless of the policy, most important first."""
    reasons = []
    if link_state is None or link_state.age_s > sensors["maximum_telemetry_age_s"]:
        reasons.append("esp32_telemetry_stale")
    else:
        if getattr(link_state, "emergency_mask", 0):
            reasons.append("esp32_ultrasonic_emergency_stop")
        emergency_age = getattr(link_state, "emergency_status_age_s", None)
        if (
            emergency_age is not None
            and emergency_age > sensors["maximum_telemetry_age_s"]
        ):
            reasons.append("esp32_emergency_status_stale")
        if getattr(link_state, "photo_fault_mask", 0):
            reasons.append("photo_feedback_fault")
        if not _finite(link_state.speed_mps):
            reasons.append("speed_estimate_unavailable")
        if not _finite(link_state.gyro_z_dps):
            reasons.append("gyro_unavailable")
    if perception is None:
        reasons.append("waiting_for_first_frame")
    else:
        if now - perception["capture_time"] > control["maximum_vision_age_s"]:
            reasons.append("waiting_for_fresh_vision")
        if not perception["odometry_ok"]:
            reasons.append("odometry_unavailable_for_frame")
    if now - started > control["maximum_session_s"]:
        reasons.append("session_time_limit")
    return reasons


class RobotController:
    """Owns policy state and the ramped motor command between ticks."""

    def __init__(
        self,
        navigation,
        distance_settings,
        sensors,
        control,
        default_size,
        steering=None,
    ):
        """default_size is (width, height) used before the first camera frame."""
        self.policy = StopGoController(navigation, distance_settings)
        self.sensors = sensors
        self.control = control
        self.default_size = default_size
        self.motor_command = 0.0
        self.left_command = self.right_command = 0.0
        self.steering = SkidSteer(steering)

    def step(
        self,
        now,
        started,
        dt,
        link_state,
        perception,
        motors_enabled,
        route_intent=None,
    ):
        """Return the decision dict; applied_motor_speed_mps is what to send."""
        telemetry_fresh = (
            link_state is not None
            and link_state.age_s <= self.sensors["maximum_telemetry_age_s"]
        )
        # Ranges arrive already NaN-masked when older than maximum_range_age_s.
        ranges = list(link_state.ranges_m) if telemetry_fresh else [math.nan] * 3
        ego_speed = (
            link_state.speed_mps
            if telemetry_fresh and _finite(link_state.speed_mps)
            else 0.0
        )
        if perception is not None:
            health, detections = perception["health"], perception["detections"]
            width, height = perception["width"], perception["height"]
        else:
            health, detections = dict(status="starting", alert=False), []
            width, height = self.default_size

        overrides = safety_overrides(
            now, started, link_state, perception, self.sensors, self.control
        )
        rotating = bool(perception and perception.get("rotating")) or bool(
            telemetry_fresh
            and _finite(link_state.gyro_z_dps)
            and abs(link_state.gyro_z_dps) > self.sensors["rotation_gyro_threshold_dps"]
        )
        # Never reuse a range measured looking in a different direction, or
        # across a stale ESP32 link/camera/feedback fault.
        # Conservative: the real speed may exceed the open-loop estimate.
        braking_speed = ego_speed * (1 + self.sensors["speed_estimate_margin"])
        decision = self.policy.decide(
            now,
            health,
            detections,
            ranges,
            width,
            height,
            braking_speed,
            range_sample_time=now - link_state.age_s if telemetry_fresh else now,
            permit_range_history=not overrides and not rotating,
            emergency_interlock_confirmed=(
                telemetry_fresh
                and getattr(link_state, "emergency_status_age_s", None) is not None
                and link_state.emergency_status_age_s
                <= self.sensors["maximum_telemetry_age_s"]
            ),
        )
        # A clear camera does not prove a tripped sonar has recovered. Require
        # a fresh, positive clearance on each triggered channel. The ESP32
        # independently verifies the full clear interval before unlatching.
        emergency_mask = getattr(link_state, "emergency_mask", 0)
        release_gap = self.policy.range_config["emergency_release_gap_m"]
        # Report which sensor is holding the brakes, even when a clear camera
        # would otherwise allow a restart. Missing echoes on untripped channels
        # are expected outdoors and cannot release a different channel.
        missing_echo = [
            name for index, name in enumerate(("left", "center", "right"))
            if emergency_mask & (1 << index) and not _finite(ranges[index])
        ]
        request_release = (
            motors_enabled
            and overrides == ["esp32_ultrasonic_emergency_stop"]
            and getattr(link_state, "emergency_status_age_s", None) is not None
            and not missing_echo
            and all(value >= release_gap for value in ranges if _finite(value))
            and decision["state"] in ("MOVE", "SLOW")
            and not decision.get("visual_history_used")
            and not rotating
        )
        if overrides:
            decision.update(state="STOP", target_speed_mps=0.0, reason=overrides[0])
            if missing_echo and telemetry_fresh:
                decision["reason"] = "emergency_stop_waiting_for_" + "_and_".join(missing_echo) + "_echo"
            # A restart must again satisfy the policy's clear-hold time.
            if overrides != ["esp32_ultrasonic_emergency_stop"]:
                self.policy.stopped, self.policy.clear_since = True, None
                self.policy.range_memory.clear()
                self.policy.stop_cause, self.policy.stop_started = overrides[0], None
                self.policy.active_clear_hold = None
            # When only the local interlock holds us, keep independently checking
            # camera clearance; otherwise resetting every tick prevents release.

        target = decision["target_speed_mps"] if motors_enabled else 0.0
        left_target = right_target = target
        pivot = self.steering.targets(
            now,
            link_state,
            perception,
            decision,
            inhibited=route_intent is not None
            or bool(overrides)
            or not motors_enabled
            or bool(health.get("alert"))
            or health.get("status") == "checking_visibility",
        )
        if pivot is not None:
            left_target, right_target, changes = pivot
            decision.update(changes, target_speed_mps=0.0)
            self.policy.stopped, self.policy.clear_since = True, None
        if route_intent is not None:
            # Mission commands request motion; they never remove a camera,
            # freshness, obstacle or ESP32 stop. Disable competing reactive
            # pivots when a route owns steering. Scaling both sides together
            # retains curvature when the obstacle policy requests a slowdown.
            left_target = right_target = 0.0
            requested = (route_intent["left_mps"], route_intent["right_mps"])
            permitted = (
                not overrides
                and motors_enabled
                and target > 0
                and not health.get("alert")
                and health.get("status") != "checking_visibility"
            )
            valid = all(_finite(value) for value in requested)
            turning = route_intent.get("turning")
            if permitted and turning and decision["state"] == "SLOW":
                # A skid-steer pivot sweeps the chassis sideways. Wait until
                # the straight-ahead policy has released its caution state.
                permitted = False
                decision.update(state="STOP", reason="waiting_for_clearance_to_turn")
            if permitted and valid:
                maximum = max(abs(value) for value in requested)
                cap = target  # Already bounded by the shared obstacle policy.
                scale = min(1.0, cap / maximum) if maximum else 0.0
                left_target, right_target = (value * scale for value in requested)
            decision["route_intent"] = dict(route_intent)
            if (
                not any((left_target, right_target))
                and not overrides
                and decision["state"] != "STOP"
                and target > 0
            ):
                decision.update(state="STOP", reason=route_intent["reason"])
            elif permitted and valid and turning:
                decision.update(state="TURN", reason=route_intent["reason"])
            decision["target_speed_mps"] = (left_target + right_target) / 2
        # The ESP32 already braked immediately. Drop any residual ramp so an
        # R release and the C command sent in this same tick cannot restart
        # the wheels before the Pi sees a cleared emergency mask.
        if emergency_mask or not motors_enabled:
            self.left_command = self.right_command = 0.0
        commands = []
        for current, wanted in (
            (self.left_command, left_target),
            (self.right_command, right_target),
        ):
            # Cross zero before reversing a motor side; no instantaneous reversal.
            if current * wanted < 0:
                wanted = 0.0
            accelerating = abs(wanted) > abs(current) and current * wanted >= 0
            rate = self.control[
                (
                    "maximum_acceleration_mps2"
                    if accelerating
                    else "maximum_deceleration_mps2"
                )
            ]
            commands.append(limited_speed(current, wanted, max(0.0, dt), rate, rate))
        self.left_command, self.right_command = commands
        self.motor_command = sum(commands) / 2
        vision_age = now - perception["capture_time"] if perception else None
        decision.update(
            safety_overrides=overrides,
            emergency_missing_echo=missing_echo,
            request_emergency_release=bool(request_release),
            applied_motor_speed_mps=round(self.motor_command, 3),
            applied_left_mps=round(self.left_command, 3),
            applied_right_mps=round(self.right_command, 3),
            target_left_mps=round(left_target, 3),
            target_right_mps=round(right_target, 3),
            steering_phase=self.steering.phase,
            motors_enabled=motors_enabled,
            vision_age_s=round(vision_age, 3) if vision_age is not None else None,
            front_ranges_m=[r if math.isfinite(r) else None for r in ranges],
            estimated_speed_mps=round(ego_speed, 3),
            # Presentation receives nullable feedback, never the zero fallback
            # used for a missing braking-speed estimate. A command is not proof
            # that the wheels moved; retain the source for an honest dashboard.
            telemetry_fresh=telemetry_fresh,
            esp32_emergency_mask=getattr(link_state, "emergency_mask", 0),
            odometry_source=getattr(link_state, "odometry_source", "unknown"),
            estimated_left_speed_mps=(
                round(link_state.left_speed_mps, 3)
                if telemetry_fresh
                and _finite(link_state.left_speed_mps)
                and not getattr(link_state, "photo_fault_mask", 0)
                else None
            ),
            estimated_right_speed_mps=(
                round(link_state.right_speed_mps, 3)
                if telemetry_fresh
                and _finite(link_state.right_speed_mps)
                and not getattr(link_state, "photo_fault_mask", 0)
                else None
            ),
        )
        return decision
