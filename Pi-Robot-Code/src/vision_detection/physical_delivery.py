"""Physical Pi adapter for the shared delivery mission and local app API.

Camera, YOLOE, ESP32 serial, emergency braking and motor ramps remain in
robot_runtime. This adapter adds USB GPS, optional AT GNSS, coordinate
conversion and mission requests. The hotspot carries IP/SSH traffic through
Raspberry Pi OS; it is not a second motor-control channel.
Project-authored integration. Modem format: Waveshare's SIM7600G-H wiki;
serial API: https://pyserial.readthedocs.io/en/latest/pyserial_api.html
"""

import json
from datetime import timezone
import math
import threading
import time
from pathlib import Path
from .surveyed_odometry import SurveyMailbox, SurveyMission, SurveyOdometry, validate_survey_settings
from .mission_api import MissionMailbox, start_mission_server
from .route_navigation import RouteMap, RouteMission, Pose, wrap
from .sim7600_gnss import fix_timestamp, parse_cgpsinfo


def safe_json(value):
    """Represent unknown sensor values as null, never nonstandard JSON NaN."""
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: safe_json(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [safe_json(item) for item in value]
    return value


def gnss_status(fix, now, maximum_age_s=2.5):
    """Expose the physical modem fix separately from fused wheel/gyro position."""
    # Stale or invalid fixes must never survive a dashboard refresh.
    if fix and not (
        0 <= now - fix["received_at"] <= maximum_age_s
        and -90 <= fix["latitude"] <= 90 and -180 <= fix["longitude"] <= 180
        and math.isfinite(fix["uncertainty_m"]) and fix["uncertainty_m"] > 0
    ):
        fix = None
    return dict(
        maximum_age_s=maximum_age_s,
        source="Waveshare SIM7600G-H GNSS",
        simulated=False,
        position_method="GNSS + wheel odometry + MPU-6050",
        fix_available=fix is not None,
        latitude=fix["latitude"] if fix else None,
        longitude=fix["longitude"] if fix else None,
        fix_age_s=max(0, now - fix["received_at"]) if fix else None,
        uncertainty_m=fix["uncertainty_m"] if fix else None,
    )


class Sim7600Reader:
    """Poll a dedicated modem AT USB port, separately from the ESP32 UART."""

    def __init__(self, config, serial_port=None, clock=time.monotonic):
        """Retain settings; start() opens the port after readiness checks."""
        self.config, self.clock = config, clock
        self.serial = serial_port
        self.fix, self.error = None, None
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.last_gnss_time = None

    def start(self):
        """Open only the explicitly configured modem; never guess ttyUSB0."""
        if self.serial is None:
            import serial

            self.serial = serial.Serial(
                self.config["at_port"],
                self.config["baud"],
                timeout=0.1,
                write_timeout=1,
            )
        self.serial.write(b"AT+CGPS=1\r")
        self.thread.start()

    def consume(self, line, received_at, utc_now=None):
        """Ignore echoes/OK; a no-fix response removes the current fix."""
        if not line.strip().startswith("+CGPSINFO:"):
            return
        try:
            fix = parse_cgpsinfo(line)
        except ValueError:
            return  # A corrupt response cannot refresh an earlier valid fix.
        with self.lock:
            if fix is None:
                self.fix = None
                return
            identity = fix_timestamp(fix["date"], fix["utc"])
            # A delayed sequence can still be strictly increasing. On live reads
            # compare against the synchronized Pi clock, including the first fix.
            if utc_now is not None:
                age = utc_now - identity.replace(tzinfo=timezone.utc).timestamp()
                if not -0.5 <= age <= self.config["maximum_fix_age_s"]:
                    self.fix = None
                    return
                received_at -= max(0.0, age)
            if self.last_gnss_time is not None and identity <= self.last_gnss_time:
                return  # Late and repeated samples never refresh the fix.
            self.last_gnss_time = identity
            self.fix = dict(
                fix,
                received_at=received_at,
                uncertainty_m=self.config["assumed_uncertainty_m"],
            )

    def run(self):
        """Bounded reads; runtime faults stop the delivery rather than hang it."""
        try:
            next_query = 0
            while not self.stop_event.is_set():
                now = self.clock()
                if now >= next_query:
                    self.serial.write(b"AT+CGPSINFO\r")
                    next_query = now + self.config["poll_period_s"]
                line = self.serial.readline(512).decode("ascii", errors="replace")
                self.consume(line, self.clock(), time.time())
        except Exception as error:
            self.error = error

    def latest(self):
        """Timestamp stays at measurement reception, not each dashboard poll."""
        with self.lock:
            return dict(self.fix) if self.fix else None

    def close(self):
        """Stop only this reader and release its own modem port."""
        self.stop_event.set()
        if self.thread.is_alive():
            self.thread.join(timeout=1.5)
        if self.serial:
            self.serial.close()


class PhysicalLocalizer:
    """Small campus tangent plane, wheel dead reckoning and gyro orientation.

    The user must survey the map anchor and establish initial heading. GNSS
    uncertainty is retained; decimal precision is not an accuracy guarantee.
    Wheel/gyro drift grows between fixes. This is not a SLAM or RTK system.
    """

    def __init__(self, route_map, config):
        """Start with no known position; a valid anchored GNSS fix is required."""
        self.map, self.config = route_map, config
        self.pose, self.last_travel, self.last_fix = None, None, None
        self.previous_time = None

    def update(self, now, telemetry, fix):
        """Telemetry is already timestamped by Esp32Link; never accept truth."""
        dt = max(0, now - self.previous_time) if self.previous_time is not None else 0
        self.previous_time = now
        yaw = None
        if telemetry and math.isfinite(telemetry.heading_deg):
            yaw = wrap(
                math.radians(
                    self.config["initial_heading_degrees"] + telemetry.heading_deg
                )
            )
            travel = telemetry.travel_m
            if self.pose and self.last_travel is not None and math.isfinite(travel):
                delta = travel - self.last_travel
                heading = self.pose.yaw + wrap(yaw - self.pose.yaw) / 2
                self.pose.x += delta * math.cos(heading)
                self.pose.y += delta * math.sin(heading)
                self.pose.yaw = yaw
                self.pose.uncertainty_m += (
                    abs(delta) * self.config["wheel_drift_fraction"]
                    + dt * self.config["drift_m_per_s"]
                )
            if math.isfinite(travel):
                self.last_travel = travel
        anchor = self.map.data.get("gps_anchor")
        # Keep the wheel reference internally during an outage, but never
        # authorize a delivery using the previous pose after an explicit no-fix.
        if not fix or not anchor or yaw is None or not math.isfinite(travel):
            return None
        limit = self.map.data["navigation"]["maximum_uncertainty_m"]
        if not math.isfinite(fix["uncertainty_m"]) or fix["uncertainty_m"] <= 0:
            return None
        if self.pose and fix:
            # An accuracy warning can change between fixes. It may increase
            # uncertainty immediately; only a genuinely new fix can reduce it.
            self.pose.uncertainty_m = max(self.pose.uncertainty_m, fix["uncertainty_m"])
        if self.last_fix is not None and fix["received_at"] < self.last_fix:
            return None
        if fix["received_at"] != self.last_fix:
            east = (
                (fix["longitude"] - anchor["longitude"])
                * 111320
                * math.cos(math.radians(anchor["latitude"]))
            )
            north = (fix["latitude"] - anchor["latitude"]) * 111320
            angle = math.radians(self.config["map_rotation_degrees"])
            x = east * math.cos(angle) + north * math.sin(angle)
            y = -east * math.sin(angle) + north * math.cos(angle)
            # Never hide a disagreement between GNSS and odometry by declaring
            # the filtered result more accurate than either observation.
            disagreement = (
                math.dist((x, y), (self.pose.x, self.pose.y)) if self.pose else 0
            )
            # Refuse to move the reference to an outlier. Another sample at
            # the same wrong location must still disagree with wheel travel.
            if not math.isfinite(disagreement) or disagreement > limit:
                return None
            self.last_fix = fix["received_at"]
            uncertainty = max(fix["uncertainty_m"], disagreement)
            self.pose = Pose(x, y, yaw, fix["received_at"], uncertainty)
        return self.pose


class PhysicalDeliverySession:
    """Lifecycle hook used by the normal camera/ESP32 runtime."""

    def __init__(self, map_path, hardware_path):
        """Load component-side settings without opening camera/modem/motor I/O."""
        self.map = RouteMap(json.loads(Path(map_path).read_text(encoding="utf-8")))
        self.config = json.loads(Path(hardware_path).read_text(encoding="utf-8"))
        local = self.config["localization"]
        if self.config.get("surveyed_map_verified") is True and self.map.data.get("gps_anchor"):
            self.map.data["display_rotation_degrees"] = local["map_rotation_degrees"]
        self.mode = local.get("mode", "gnss")
        port = self.config["robot_api_port"]
        if self.mode == "surveyed_odometry":
            self.mission = SurveyMission(self.map, local)
            self.localizer = SurveyOdometry(self.map, local)
            self.mailbox = SurveyMailbox(self.map, port, local)
        elif self.mode == "gnss":
            self.mission = RouteMission(self.map)
            self.localizer = PhysicalLocalizer(self.map, local)
            self.mailbox = MissionMailbox(self.map, port=port)
        else:
            raise ValueError("Unknown localization mode")
        # Preserve existing installations that have no explicit GNSS source.
        self.gnss_source = self.config.get("gnss_source", "waveshare")
        if self.gnss_source == "usb_gps":
            from .usb_gps import UsbGpsReader

            reader = UsbGpsReader
            self.gnss_label = "VK-162 USB GPS"
            self.gnss_mode = "USB NMEA + OS IP networking"
        elif self.gnss_source == "waveshare":
            reader = Sim7600Reader
            self.gnss_label = "Waveshare SIM7600G-H 4G HAT"
            self.gnss_mode = "physical AT GNSS + OS IP networking"
        else:
            raise ValueError("gnss_source must be usb_gps or waveshare")
        self.gnss_config = self.config[self.gnss_source]
        self.modem = reader(dict(
            self.gnss_config,
            maximum_fix_age_s=self.map.data["navigation"]["maximum_fix_age_s"],
        ))
        self.server, self.pose, self.connected = None, None, False

    def validate(self, settings, robot, motors_enabled):
        """Refuse unsafe defaults before opening camera, serial or motor I/O."""
        self.mailbox.camera_port = robot["output"]["api_port"]
        cfg = self.config
        limit = self.map.data["navigation"]["maximum_uncertainty_m"]
        if type(limit) not in (float, int) or not 0 < limit <= 0.35:
            raise ValueError("Physical delivery requires an uncertainty limit of at most 0.35 m")
        for key in ("map_rotation_degrees", "initial_heading_degrees"):
            angle = cfg["localization"].get(key)
            if type(angle) not in (float, int) or not math.isfinite(angle):
                raise ValueError("Invalid heading or map orientation")
        if not self.gnss_config.get("at_port"):
            raise ValueError(
                f"Set the dedicated {self.gnss_label} serial port in config/delivery_hardware.json"
            )
        if Path(self.gnss_config["at_port"]).resolve() == Path(robot["serial"]["port"]).resolve():
            raise ValueError("GNSS and ESP32 serial ports must be different")
        for key, value in (
            ("assumed_uncertainty_m", self.gnss_config["assumed_uncertainty_m"]),
            ("wheel_drift_fraction", cfg["localization"]["wheel_drift_fraction"]),
            ("drift_m_per_s", cfg["localization"]["drift_m_per_s"]),
        ):
            if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{key} must be positive and finite")
        if type(self.gnss_config["baud"]) is not int or self.gnss_config["baud"] <= 0:
            raise ValueError("GNSS baud must be a positive integer")
        if (
            self.gnss_source == "waveshare" and not 0
            < self.gnss_config["poll_period_s"]
            < self.map.data["navigation"]["maximum_fix_age_s"]
        ):
            raise ValueError("GNSS polling must be faster than the allowed fix age")
        if self.mode == "surveyed_odometry":
            if self.gnss_source != "usb_gps":
                raise ValueError("Surveyed odometry requires USB GPS for tracking")
            validate_survey_settings(self.map.data, cfg["localization"])
            self.localizer.max_age = min(robot["sensors"]["maximum_telemetry_age_s"], 0.25)
        if motors_enabled or self.mode == "surveyed_odometry":
            required = [
                "surveyed_map_verified",
                "initial_heading_verified",
                "localization_accuracy_verified",
            ]
            if not all(cfg.get(key) is True for key in required):
                raise ValueError(
                    "Physical delivery requires measured map/heading/localization verification in delivery_hardware.json"
                )
            anchor = self.map.data.get("gps_anchor")
            if self.mode == "gnss" or anchor is not None:
                if not anchor or not all(
                    isinstance(anchor.get(key), (int, float)) and math.isfinite(anchor[key])
                    for key in ("latitude", "longitude")
                ):
                    raise ValueError(
                        "Enter a surveyed GPS anchor; screenshot pixels are not GPS calibration"
                    )
                if abs(anchor["latitude"]) > 85 or abs(anchor["longitude"]) > 180:
                    raise ValueError("GPS anchor is outside this local projection range")
            if self.mode == "gnss" and (
                self.gnss_config["assumed_uncertainty_m"]
                > self.map.data["navigation"]["maximum_uncertainty_m"]
            ):
                raise ValueError(
                    "Configured GNSS uncertainty exceeds the approved path margin"
                )
            from .hardware_profile import load_hardware_profile

            hardware = load_hardware_profile()
            if self.gnss_source == "waveshare":
                modem = hardware["planned_components"]["lte_gnss"]
                if modem.get("usb_data_and_isolation_verified") is not True:
                    raise ValueError("Verify standalone modem USB data and power separation before delivery.")
                if modem.get("enabled") is not True or modem.get("power_budget_verified") is not True:
                    raise ValueError(
                        "Enable the installed Waveshare and verify its power budget in config/hardware.json"
                    )
            elif self.gnss_config.get("usb_data_and_power_verified") is not True:
                raise ValueError("Verify VK-162 USB data and power before delivery.")
            if not hardware["wheel_feedback"]["enabled"]:
                raise ValueError(
                    "Calibrated wheel feedback is required for physical route dead reckoning"
                )
            if not hardware.get("steering", {}).get("pivot_test_verified"):
                raise ValueError(
                    "Verify skid-turn clearance before enabling route driving"
                )

    def start(self, link):
        """Start the JSON robot API. The laptop website is a separate process."""
        if self.mode == "surveyed_odometry":
            self.localizer.confirm(link)
        self.modem.start()
        self.server = start_mission_server(self.mailbox)

    def sense(self, now, link):
        """App/route intentions are inputs to RobotController, never overrides."""
        if self.modem.error:
            raise RuntimeError(f"{self.gnss_label} reader failed: {self.modem.error}")
        self.pose = self.localizer.update(now, link.latest(now), self.modem.latest())
        self.connected = self.mailbox.tick(now, self.mission, self.pose)
        return self.mission.intent(self.pose, now, self.connected)

    def publish(self, now, decision, perception):
        """Physical telemetry has no synthetic speed, position or power data."""
        gps = gnss_status(self.modem.latest(), now, self.mission.config["maximum_fix_age_s"])
        gps["source"] = self.gnss_label
        if self.mode == "surveyed_odometry":
            gps["position_method"] = "Surveyed start + optical wheels + gyro. USB GPS for display only."
        self.mailbox.publish(
            safe_json(
                dict(
                    ready=True,
                    simulation=False,
                    source="Physical Pi + ESP32",
                    mission=self.mission.snapshot(self.pose),
                    navigation=decision,
                    connection_ok=self.connected,
                    localization_fault=self.mission.localization_fault(self.pose, now),
                    localization_mode=self.mode,
                    remaining_uncertainty_m=(
                        max(0, self.mission.config["maximum_uncertainty_m"] - self.pose.uncertainty_m)
                        if self.pose else None
                    ),
                    modem=dict(
                        model=self.gnss_label,
                        mode=self.gnss_mode,
                        fix_age_s=gps["fix_age_s"],
                        cellular_latency_s=0,
                    ),
                    gnss=gps,
                    performance={},
                    camera_health=perception["health"] if perception else {},
                    detections=perception["detections"] if perception else [],
                )
            )
        )

    def close(self):
        """Runtime stops the motors; this hook closes only app/modem resources."""
        self.modem.close()
        if self.server:
            self.server.shutdown()
            self.server.server_close()
