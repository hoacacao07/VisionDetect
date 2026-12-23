"""Generate physical firmware calibration from the hardware manifest.

Run after measuring optical edges per wheel revolution and verifying output levels.
This does not flash the ESP32 or enable motor power. Simulation never calls it.
"""

from pathlib import Path
import sys

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "src"))
from vision_detection.hardware_profile import load_hardware_profile


def sync():
    """Generate wheel calibration headers from measured settings. Rebuild and flash separately."""
    profile = load_hardware_profile()
    photo = profile["wheel_feedback"]
    pulses = photo["pulses_per_wheel_revolution"] or 0
    wheel = profile["planned_components"]["wheels"]
    if photo["enabled"] and not wheel["loaded_diameter_mm"]:
        raise ValueError("Measure loaded diameter before enabling optical feedback.")
    diameter = (wheel["loaded_diameter_mm"] or wheel["nominal_diameter_mm"]) / 1000
    text = "// Generated from config/hardware.json. Never use simulated disc slots here.\n#pragma once\n"
    for name, value in (
        ("VISION_PHOTO_FEEDBACK_ENABLED", str(int(photo["enabled"]))),
        ("VISION_PHOTO_PULSES_PER_REVOLUTION", f"{float(pulses):.8f}f"),
        ("VISION_WHEEL_DIAMETER_M", f"{diameter:.8f}f"),
    ):
        text += f"#ifndef {name}\n#define {name} {value}\n#endif\n"
    target = PROJECT / "firmware/esp32_robot/include/photo_calibration.h"
    target.write_text(text, encoding="utf-8")
    # Keep the actual PlatformIO build in sync when both folders are present.
    firmware = PROJECT.parent / "ESP32-Firmware/include/photo_calibration.h"
    if firmware.parent.is_dir():
        firmware.write_bytes(target.read_bytes())
    else:
        print("Copy the generated header into ESP32-Firmware/include before rebuilding.")
    print(
        f"Updated {target}. Physical feedback enabled: {photo['enabled']}. No device flashed."
    )


if __name__ == "__main__":
    sync()
