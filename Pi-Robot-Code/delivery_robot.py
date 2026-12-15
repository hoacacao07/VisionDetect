"""Physical delivery entry point: Pi camera, ESP32, Waveshare and local app.

No Webots or fake-device imports. Default is a motor-disabled observation run.
Use the external Windows launcher for simulation, not this physical command.
See docs/DELIVERY_APP.md for calibration, app connection and component roles.
"""

import argparse
from pathlib import Path
import sys

PROJECT = Path(__file__).resolve().parent
sys.path.insert(0, str(PROJECT / "src"))
from vision_detection.settings import load_settings
from vision_detection.robot_config import load_robot_settings
from vision_detection.robot_runtime import run_robot
from vision_detection.physical_delivery import PhysicalDeliverySession


def main():
    """Explicit physical --drive opt-in; all existing readiness checks apply."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--drive",
        action="store_true",
        help="Allow motors after physical readiness/calibration checks",
    )
    parser.add_argument(
        "--camera-settings", type=Path, default=PROJECT / "config/cameras/robot.json"
    )
    parser.add_argument(
        "--map", type=Path, default=PROJECT / "config/expo_delivery_map.json"
    )
    parser.add_argument(
        "--hardware-settings",
        type=Path,
        default=PROJECT / "config/delivery_hardware.json",
    )
    args = parser.parse_args()
    try:
        # Load the physical route/modem configuration before opening devices.
        session = PhysicalDeliverySession(args.map, args.hardware_settings)
        run_robot(
            load_settings(args.camera_settings),
            load_robot_settings(),
            motors_enabled=args.drive,
            mission_adapter=session,
        )
    except KeyboardInterrupt:
        pass
    except (ValueError, RuntimeError, OSError) as error:
        print(f"Cannot start physical delivery: {error}", file=sys.stderr)
        raise SystemExit(1)


if __name__ == "__main__":
    main()
