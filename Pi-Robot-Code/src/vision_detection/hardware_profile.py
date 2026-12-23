"""Validate this robot's actual parts and explicit physical-drive readiness.

Unknown optical encoder calibration never becomes measured odometry. Verification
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
                "optical feedback requires calibrated positive pulses_per_wheel_revolution and verified signal voltage"
            )
        if feedback["odometry_source"] != "photo_inferred_direction":
            raise ValueError(
                "Single-channel optical feedback uses photo_inferred_direction odometry"
            )
    elif feedback["odometry_source"] != "command_estimate":
        raise ValueError("Disabled photo feedback must use command_estimate")
    power = profile["power"]
    driver = power["motor_driver"]
    if (driver.get("model"), driver.get("quantity")) != (
        "DRV8876 single-motor modules, wired in dual-input PWM mode",
        4,
    ):
        raise ValueError("This braking profile requires four DRV8876 drivers in IN/IN PWM mode.")
    pi = power["pi_regulator"]
    accessories = power.get("usb_accessories", {})
    if (pi.get("quantity") != 1 or pi["output_v"] != 5 or pi["label_current_a"] != 5
            or accessories.get("source") != "pi_usb" or "peripheral_regulator" in power):
        raise ValueError("Use one verified 5 V / 5 A Pi supply with USB accessories. See WIRING.md.")
    if (driver["motor_supply_v"] != 6 or driver["control_logic_v"] != 3.3
            or driver["planned_sleep_v"] != 5
            or driver["seller_continuous_current_a"] != 1.1
            or driver["nominal_peak_current_limit_a"] != 2):
        raise ValueError("Unexpected DRV8876 board limits or signal levels. See WIRING.md.")
    for name in ("rails_measured_under_load", "motor_model_calibrated"):
        if type(power[name]) is not bool:
            raise ValueError(f"power.{name} must be a boolean")
    if type(profile["camera"]["lens_and_crop_verified"]) is not bool:
        raise ValueError("camera.lens_and_crop_verified must be a boolean")
    for rail in ("pi_regulator", "motor_regulator"):
        for flag in ("continuous_output_verified", "input_voltage_rating_verified"):
            if type(power[rail][flag]) is not bool:
                raise ValueError(f"power.{rail}.{flag} must be a boolean")
    # Published ratings are input parameters, never proof of a successful test.
    for key in ("capacity_ah", "nominal_voltage_v", "continuous_discharge_a"):
        if not positive(power["battery"].get(key)):
            raise ValueError("Invalid battery rating: " + key)
    if power["motor_regulator"]["output_v"] != 6:
        raise ValueError("This motor calibration requires a 6 V rail.")
    wheel = profile["planned_components"]["wheels"]
    loaded = wheel["loaded_diameter_mm"]
    if loaded is not None and not positive(loaded):
        raise ValueError("Loaded wheel diameter must be positive and finite.")
    return profile


def positive(value):
    """Reject booleans, missing readings and nonfinite measurements."""
    return type(value) in (float, int) and math.isfinite(value) and value > 0


def verify_encoder_header(profile):
    """Compare configured optical feedback against the reference header shipped to Pi."""
    import re
    header = PROJECT_DIRECTORY / "firmware/esp32_robot/include/photo_calibration.h"
    data = dict(re.findall(r"^#define (VISION_\w+) ([0-9.]+)f?$", header.read_text(encoding="utf-8"), re.M))
    fb = profile["wheel_feedback"]
    wheels = profile["planned_components"]["wheels"]
    expected = {
        "VISION_PHOTO_FEEDBACK_ENABLED": int(fb["enabled"]),
        "VISION_PHOTO_PULSES_PER_REVOLUTION": fb["pulses_per_wheel_revolution"] or 0,
        "VISION_WHEEL_DIAMETER_M": (wheels["loaded_diameter_mm"] or wheels["nominal_diameter_mm"]) / 1000,
    }
    if any(not math.isclose(float(data.get(k, "nan")), v, abs_tol=1e-8) for k, v in expected.items()):
        raise ValueError("Run tools/sync_photo_calibration.py and rebuild both packages.")


def check_physical_drive_readiness(profile):
    """Refuse physical --drive until measured power and motor calibration are recorded."""
    missing = []
    if not profile["power"]["rails_measured_under_load"]:
        missing.append("power.rails_measured_under_load")
    if not profile["power"]["motor_model_calibrated"]:
        missing.append("power.motor_model_calibrated")
    if not profile["camera"]["lens_and_crop_verified"]:
        missing.append("camera.lens_and_crop_verified")
    for rail in ("pi_regulator", "motor_regulator"):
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
    # A larger Ah number does not establish current capability or protection.
    power = profile["power"]
    battery = power["battery"]
    for flag in ("protection_verified", "emergency_stop_verified",
                 "restart_interlock_verified", "transients_verified"):
        if power.get(flag) is not True:
            missing.append("power." + flag)
    if battery.get("rating_verified") is not True:
        missing.append("power.battery.rating_verified")
    amps = power.get("measured_max_sustained_input_a")
    if not positive(amps) or amps > battery["continuous_discharge_a"]:
        missing.append("measured_max_sustained_input_a within battery rating")
    elif positive(power["fuse_rating_a"]) and amps >= power["fuse_rating_a"]:
        missing.append("main fuse and measured load review")
    for key in ("pi_regulator", "motor_regulator"):
        if not positive(power["branch_fuse_ratings_a"].get(key)):
            missing.append("branch_fuse_ratings_a." + key)
    # The USB peripherals and active cooler share a downstream budget within
    # the Pi supply. Do not add the peripherals to a second 5 V converter.
    pi = power["pi_regulator"]
    accessories = power["usb_accessories"]
    for key in ("esp32_3v3_budget_verified", "usb_data_and_backfeed_protection_verified"):
        if accessories.get(key) is not True:
            missing.append("power.usb_accessories." + key)
    total = pi.get("measured_total_peak_a")
    usb_peak = accessories.get("measured_usb_fan_peak_a")
    limit = accessories.get("verified_usb_fan_limit_a")
    if not positive(total) or total >= pi["label_current_a"]:
        missing.append("pi_regulator.measured_total_peak_a below 5 A")
    if limit not in (0.6, 1.6):
        missing.append("usb_accessories.verified_usb_fan_limit_a (0.6 or 1.6)")
    elif not positive(usb_peak) or usb_peak >= limit or (positive(total) and usb_peak >= total):
        missing.append("usb_accessories.measured_usb_fan_peak_a below confirmed limit and Pi total")

    # The ESP32 has no motor current ADC. Validate recorded worst-board
    # measurements and physical mode checks before permitting drive.
    driver = power["motor_driver"]
    for flag in ("all_four_pwm_in_in_verified", "all_four_brake_test_verified",
                 "current_limit_verified", "thermal_test_verified"):
        if driver.get(flag) is not True:
            missing.append("power.motor_driver." + flag)
    continuous = driver.get("measured_max_continuous_a")
    peak = driver.get("measured_max_peak_a")
    if not positive(continuous) or continuous > driver["seller_continuous_current_a"]:
        missing.append("motor_driver.measured_max_continuous_a within board rating")
    if (not positive(peak) or peak > driver["nominal_peak_current_limit_a"]
            or (positive(continuous) and continuous > peak)):
        missing.append("motor_driver.measured_max_peak_a within board limit")
    wheel = profile["planned_components"]["wheels"]
    if wheel.get("retention_and_load_verified") is not True:
        missing.append("wheels.retention_and_load_verified")
    if profile["wheel_feedback"]["enabled"] and not positive(wheel.get("loaded_diameter_mm")):
        missing.append("wheels.loaded_diameter_mm")
    if missing:
        raise ValueError(
            "Physical driving is not ready. Perform and record these checks in config/hardware.json: "
            + ", ".join(missing)
        )
