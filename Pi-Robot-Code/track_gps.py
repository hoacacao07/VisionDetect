"""Display live GPS on the laptop without starting motor or camera control.

Run from Pi-Robot-Code after configuring the dedicated GPS serial device.
"""

import argparse
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "src"))
from vision_detection.mission_api import MissionMailbox, start_mission_server
from vision_detection.physical_delivery import Sim7600Reader, gnss_status
from vision_detection.usb_gps import UsbGpsReader
from vision_detection.route_navigation import RouteMap, RouteMission


class TrackingMailbox(MissionMailbox):
    """Allow dashboard heartbeats but never accept orders or plan routes."""

    def enqueue(self, value):
        if not isinstance(value, dict) or value.get("action") != "heartbeat":
            raise ValueError("GPS tracking only. Delivery controls are unavailable.")
        return super().enqueue(value)

    def preview_route(self, checkpoint):
        raise ValueError("GPS tracking only. No calibrated navigation position.")


def publish_tracking(mailbox, mission, fix, now, receiver):
    """Keep display coordinates entirely separate from the navigation pose."""
    connected = mailbox.tick(now, mission, None)
    gnss = gnss_status(fix, now, mission.config["maximum_fix_age_s"])
    gnss["source"] = receiver
    gnss["position_method"] = "GPS only"
    mailbox.publish(dict(
        ready=True, tracking_only=True, simulation=False,
        source="Physical Pi GPS tracker", connection_ok=connected,
        mission=mission.snapshot(None), gnss=gnss,
        localization_fault="tracking_only",
        navigation=dict(motors_enabled=False, telemetry_fresh=False,
                        reason="Motor controller disconnected", state="DISABLED"),
    ))


def read(name):
    return json.loads((ROOT / "config" / name).read_text(encoding="utf-8-sig"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--usb", dest="source", action="store_const", const="usb_gps")
    source.add_argument("--waveshare", dest="source", action="store_const", const="waveshare")
    parser.add_argument("--map", type=Path, default=ROOT/"config/expo_delivery_map.json")
    args = parser.parse_args()
    settings = read("delivery_hardware.json")
    selected = args.source or settings.get("gnss_source", "waveshare")
    if selected not in ("usb_gps", "waveshare"):
        parser.error("gnss_source must be usb_gps or waveshare")
    use_usb = selected == "usb_gps"
    receiver = "VK-162 USB GPS (NMEA)" if use_usb else "Waveshare SIM7600G-H"
    modem = settings[selected]
    port = modem.get("at_port")
    if not port or Path(port).resolve() == Path(read("robot_navigation.json")["serial"]["port"]).resolve():
        raise ValueError("Set the selected GPS receiver port in config/delivery_hardware.json.")
    route = RouteMap(json.loads(args.map.read_text(encoding="utf-8-sig")))
    if settings.get("surveyed_map_verified") is True and route.data.get("gps_anchor"):
        route.data["display_rotation_degrees"] = settings["localization"]["map_rotation_degrees"]
    limit = route.data["navigation"]["maximum_fix_age_s"]
    if not 0 < modem["poll_period_s"] < limit:
        raise ValueError("Invalid GNSS polling interval")
    uncertainty = modem["assumed_uncertainty_m"]
    if not math.isfinite(uncertainty) or uncertainty <= 0:
        raise ValueError("Invalid assumed GNSS uncertainty")
    reader_type = UsbGpsReader if use_usb else Sim7600Reader
    reader = reader_type(dict(modem, maximum_fix_age_s=limit))
    mission = RouteMission(route)
    mailbox = TrackingMailbox(route, port=settings["robot_api_port"], camera_port=0)
    server = start_mission_server(mailbox)
    try:
        reader.start()
        print(f"GPS tracking only on 127.0.0.1:{mailbox.port}. No motor or camera control.")
        while not reader.error:
            publish_tracking(mailbox, mission, reader.latest(), time.monotonic(), receiver)
            time.sleep(0.2)
        raise RuntimeError(reader.error)
    finally:
        reader.close()
        server.shutdown()
        server.server_close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError, RuntimeError) as exc:
        sys.exit(f"GPS tracking unavailable: {exc}")
