"""Validate this robot's actual parts and explicit physical-drive readiness.

Unknown photo-interrupter geometry never becomes measured odometry. Verification
flags record checks performed by the owner; changing a flag does not perform a
measurement. Simulation bypasses physical readiness, not the control policy.
"""

# File responsibilities and provenance: docs/CODE_SOURCES.md (project root).
# Beginner reading order, units and editable settings: docs/CODE_WALKTHROUGH.md.

import json
import math
from pathlib import Path
from .settings import PROJECT_DIRECTORY

DEFAULT_HARDWARE_PATH = PROJECT_DIRECTORY / "config/hardware.json"


def load_hardware_profile(path=DEFAULT_HARDWARE_PATH):
    """Reject modes this firmware does not implement instead of silently guessing."""
    profile = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    sensor = profile["ultrasonic"]
    if (sensor["model"], sensor["mode"], sensor["jumper"], sensor["quantity"]) != (
        "US-100",
        "trigger_echo",
        "removed",
        3,
    ):
        raise ValueError(
            "This firmware supports three US-100 sensors in trigger_echo mode, jumper removed."
        )
    if sensor["supply_v"] != 3.3 or sensor["logic_v"] != 3.3:
        raise ValueError("The documented US-100 wiring uses 3.3V supply and logic.")
    feedback = profile["wheel_feedback"]
    if type(feedback["enabled"]) is not bool:
        raise ValueError("wheel_feedback.enabled must be a boolean")
    if feedback["enabled"]:
        pulses = feedback["pulses_per_wheel_revolution"]
        if (
            type(pulses) not in (int, float)
            or not math.isfinite(pulses)
            or pulses <= 0
            or feedback["signal_voltage_verified"] is not True
        ):
            raise ValueError(
                "Photo feedback requires calibrated positive pulses_per_wheel_revolution and verified signal voltage"
            )
        if feedback["odometry_source"] != "photo_inferred_direction":
            raise ValueError(
                "Single-channel photo feedback uses photo_inferred_direction odometry"
            )
    elif feedback["odometry_source"] != "command_estimate":
        raise ValueError("Disabled photo feedback must use command_estimate")
    power = profile["power"]
    if power["motor_driver"]["five_volt_regulator_jumper"] != "removed":
        raise ValueError(
            "With 6V VS, the L298N board needs its 5V-EN jumper removed and a separate 5V logic supply."
        )
    for name in ("rails_measured_under_load", "motor_model_calibrated"):
        if type(power[name]) is not bool:
            raise ValueError(f"power.{name} must be a boolean")
    if type(profile["camera"]["lens_and_crop_verified"]) is not bool:
        raise ValueError("camera.lens_and_crop_verified must be a boolean")
    for rail in ("pi_regulator", "motor_regulator", "peripheral_regulator"):
        for flag in ("continuous_output_verified", "input_voltage_rating_verified"):
            if type(power[rail][flag]) is not bool:
                raise ValueError(f"power.{rail}.{flag} must be a boolean")
    return profile


def check_physical_drive_readiness(profile):
    """Refuse physical --drive until measured power and motor calibration are recorded."""
    missing = []
    if not profile["power"]["rails_measured_under_load"]:
        missing.append("power.rails_measured_under_load")
    if not profile["power"]["motor_model_calibrated"]:
        missing.append("power.motor_model_calibrated")
    if not profile["camera"]["lens_and_crop_verified"]:
        missing.append("camera.lens_and_crop_verified")
    for rail in ("pi_regulator", "motor_regulator", "peripheral_regulator"):
        for flag in ("continuous_output_verified", "input_voltage_rating_verified"):
            if profile["power"][rail][flag] is not True:
                missing.append(f"power.{rail}.{flag}")
    for name, value in (
        (
            "power.battery.maximum_charged_voltage_v",
            profile["power"]["battery"]["maximum_charged_voltage_v"],
        ),
        ("power.fuse_rating_a", profile["power"]["fuse_rating_a"]),
    ):
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            missing.append(name)
    if missing:
        raise ValueError(
            "Physical driving is not ready. Perform and record these checks in config/hardware.json: "
            + ", ".join(missing)
        )
