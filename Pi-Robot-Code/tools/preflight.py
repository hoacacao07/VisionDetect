"""Offline checks only. Never open USB, connect to an API, or power motors."""

import argparse
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from vision_detection.hardware_profile import (
    load_hardware_profile, check_physical_drive_readiness, verify_encoder_header,
)
from vision_detection.robot_config import load_robot_settings, check_robot_camera_calibration


def budget(profile, average_w, efficiency, usable):
    """Energy estimate for converter OUTPUT loads. There is no battery gauge."""
    power = profile["power"]
    pack = power["battery"]
    v = pack["nominal_voltage_v"]
    wh = v * pack["capacity_ah"]
    print(f'{pack["model"]} | {wh:.1f} Wh | {pack["continuous_discharge_a"]} A continuous (label)')
    available = wh * usable * efficiency
    print(f"At {usable:.0%} usable energy and {efficiency:.0%} efficiency, "
          f"{average_w:g} W average gives about {available / average_w * 60:.0f} minutes.")
    print(f"30 min at that load needs {average_w * 0.5:.1f} Wh of the estimated "
          f"{available:.1f} Wh delivered. Energy alone cannot verify current or temperature.")
    motor = profile["planned_components"]["motors"]
    if motor["stall_current_a"] is None:
        print("Motor stress estimate unavailable until motor current is measured.")
        return
    motor_a = motor["quantity"] * motor["stall_current_a"]
    total = motor_a * motor["operating_voltage_v"]
    total += power["pi_regulator"]["output_v"] * power["pi_regulator"]["label_current_a"]
    print("Stress estimate only: single 5 V supply at rated load plus all motors stalled without limiting.")
    print(f"Motor rail {motor_a:.1f} A, total {total:.1f} W. Never deliberately stall the motors.")
    for voltage in (v, 10.0):
        amps = total / (efficiency * voltage)
        print(f"  {voltage:g} V case: {amps:.2f} A battery draw, "
              f"{pack['continuous_discharge_a'] - amps:.2f} A to label limit.")
    print("10 V is a sensitivity case. Inrush, thermal limits and fuse coordination need review.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--average-w", type=float, default=50, help="Assumed total average load after conversion")
    parser.add_argument("--efficiency", type=float, default=0.85)
    parser.add_argument("--usable", type=float, default=0.8)
    parser.add_argument("--map", type=Path, default=ROOT/"config/expo_delivery_map.json")
    parser.add_argument("--budget-only", action="store_true")
    args = parser.parse_args()
    if not (math.isfinite(args.average_w) and args.average_w > 0
            and 0 < args.efficiency <= 1 and 0 < args.usable <= 1):
        parser.error("Use positive finite watts and fractions in (0,1].")
    profile = load_hardware_profile()
    budget(profile, args.average_w, args.efficiency, args.usable)
    if args.budget_only:
        return 0

    # Collect all outstanding work so one missing field cannot hide the rest.
    def read(path):
        return json.loads((ROOT / "config" / path).read_text(encoding="utf-8-sig"))

    issues = []
    for check in (check_physical_drive_readiness, verify_encoder_header):
        try:
            check(profile)
        except ValueError as exc:
            issues.append(str(exc))
    camera = read("cameras/robot.json")
    try:
        check_robot_camera_calibration(camera["distance"])
    except ValueError as exc:
        issues.append(str(exc))
    if not (ROOT / camera["detection"]["model"]).is_file():
        issues.append("Restore the detector weights from the original hardware ZIP.")
    delivery = read("delivery_hardware.json")
    route = json.loads(args.map.read_text(encoding="utf-8-sig"))
    # Mirror the physical runtime without opening any device.
    from vision_detection.physical_delivery import PhysicalDeliverySession
    robot = load_robot_settings()
    source = delivery.get("gnss_source", "waveshare")
    mode = delivery["localization"].get("mode", "gnss")
    print(f"Receiver {source}, navigation mode {mode}.")
    if source == "usb_gps":
        if delivery["usb_gps"].get("usb_data_and_power_verified") is not True:
            issues.append("Verify VK-162 USB power and data.")
    elif source == "waveshare":
        for key in ("enabled", "power_budget_verified", "usb_data_and_isolation_verified"):
            if profile["planned_components"]["lte_gnss"].get(key) is not True:
                issues.append("lte_gnss: " + key)
    if mode == "gnss" and source in ("usb_gps", "waveshare"):
        limit = route["navigation"]["maximum_uncertainty_m"]
        error = delivery[source]["assumed_uncertainty_m"]
        if type(error) not in (float, int) or not 0 < error <= limit:
            issues.append(f"GNSS uncertainty {error} m vs route allowance {limit} m.")
        if not route.get("gps_anchor"):
            issues.append("Missing surveyed GPS anchor.")
    elif mode == "surveyed_odometry":
        from vision_detection.surveyed_odometry import validate_survey_settings
        try:
            validate_survey_settings(route, delivery["localization"])
        except ValueError as exc:
            issues.append(str(exc))
    for key in ("initial_heading_verified", "localization_accuracy_verified", "surveyed_map_verified"):
        if delivery.get(key) is not True:
            issues.append("delivery_hardware.json: " + key)
    try:
        # Validation reads configuration only. Never call start().
        session = PhysicalDeliverySession(args.map,
                                          ROOT / "config/delivery_hardware.json")
        session.validate(camera, robot, motors_enabled=True)
    except ValueError as exc:
        if str(exc) not in issues:
            issues.append(str(exc))
    if not profile["wheel_feedback"]["enabled"]:
        issues.append("Optical feedback uncalibrated. Delivery requires measured wheel feedback.")
    if profile["steering"]["pivot_test_verified"] is not True:
        issues.append("Verify loaded pivot and clearance.")
    print(f"Website bridge expects robot API {delivery['robot_api_port']} and camera {robot['output']['api_port']}.")
    for issue in issues:
        print("HOLD -", issue)
    print("Delivery blocked." if issues else "Offline checks passed. Live interlocks still apply.")
    return int(bool(issues))


if __name__ == "__main__":
    sys.exit(main())
