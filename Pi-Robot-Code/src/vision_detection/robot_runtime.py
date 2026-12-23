"""REAL ROBOT: Pi camera -> detection -> stop/go policy -> ESP32 motor commands.

Physical I/O is supplied by PhysicalDevices: a Pi/USB camera and an ESP32
serial link. The Pi runs perception and navigation; the ESP32 samples sensors,
controls both motor sides and owns local emergency braking and its watchdog.
The external laptop test harness can inject virtual I/O into the same loop.
No simulator, scene scripting, fake detector or virtual sensor is loaded by
this physical entry point. No camera or motor starts merely by editing files.

Two threads:
  * PerceptionWorker: newest frame -> health -> YOLOE -> tracking (slow on a Pi).
  * Control loop (main thread, control.rate_hz): RobotController.step() and a
    command to the ESP32, so slow inference never starves its 300 ms watchdog.

Equal speeds drive forward; optional skid steering sends opposite side speeds.
While |gyro Z| exceeds
sensors.rotation_gyro_threshold_dps, object-speed estimation is disabled because
StraightLineTracker assumes no rotation. Motors stay at 0 unless --drive is given.
"""

# File responsibilities and provenance: docs/CODE_SOURCES.md (project root).
# Beginner reading order, units and editable settings: docs/CODE_WALKTHROUGH.md.

import argparse
import copy
import sys
import json
import math
import signal
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
import cv2
from .camera import LatestFrameCamera
from .camera_health import CameraHealthMonitor, draw_camera_alert
from .detection_continuity import DetectionContinuity
from .distance import estimate_distance_m
from .display import annotate_frame, show_preview
from .ego_motion import StraightLineTracker
from .esp32_link import Esp32Link
from .robot_config import (
    DEFAULT_ROBOT_SETTINGS_PATH,
    check_robot_camera_calibration,
    load_robot_settings,
)
from .robot_control import RobotController
from .hardware_profile import load_hardware_profile, check_physical_drive_readiness
from .perception_fusion import intersection_over_union
from .server import DetectionSnapshot, start_local_server
from .settings import PROJECT_DIRECTORY, load_settings

DEFAULT_CAMERA_SETTINGS_PATH = PROJECT_DIRECTORY / "config" / "cameras" / "robot.json"


def prepare_robot_settings(camera_settings):
    """Calibration check + the moving-camera assumptions, shared with the simulator."""
    check_robot_camera_calibration(camera_settings["distance"])
    settings = copy.deepcopy(camera_settings)
    # Same assumptions as the Webots moving controller, except travel is
    # pulse-derived or explicitly command-estimated: compensation, metric motion only
    # from the calibrated ground plane.
    settings["motion"]["camera_stationary"] = False
    settings["motion"]["allow_size_based_speed"] = False
    return settings


def make_detector(settings):
    """Load the actual pretrained detector used on the Pi; no stand-in models."""
    from .detector import ObjectDetector  # Imports torch: only when really needed.

    return ObjectDetector(settings["detection"], settings["distance"])


class PhysicalDevices:
    """Physical I/O boundary. The laptop harness supplies its own devices.

    Neither command-line options nor configuration can load a simulator here.
    Perception and navigation below are shared unchanged with external tests.
    """

    is_physical = True

    def validate(self, settings, robot):
        """Reject virtual device settings before any physical camera or serial port opens."""
        if settings["camera"].get("driver", "opencv") not in ("opencv", "picamera2"):
            raise ValueError(
                "robot.py requires a physical camera driver; never combine virtual observations with physical motor commands"
            )
        if "://" in robot["serial"]["port"] or settings["detection"][
            "model"
        ].startswith("sim:"):
            raise ValueError(
                "robot.py requires physical hardware settings; use the separate laptop test harness for virtual devices"
            )

    def detector(self, settings):
        """Construct the real pretrained detector; model loading does not open a camera."""
        return make_detector(settings)

    def link(self, serial_settings, sensors):
        """Open ESP32 telemetry using configured serial speed and freshness limits."""
        return Esp32Link(
            serial_settings["port"],
            serial_settings["baud"],
            maximum_range_age_s=sensors["maximum_range_age_s"],
            speed_window_s=sensors["speed_window_s"],
        )

    def camera(self, settings):
        """Start background capture from the selected physical camera driver."""
        return LatestFrameCamera(settings["camera"])


def check_live_feedback(link, state, expected_photo, maximum_age):
    """Stop the physical session on lost interlocks or a changed odometry source.

    An operator must check the controller and heading before starting again.
    Never quietly replace calibrated encoder data with command estimates.
    """
    if link.error or state is None:
        raise RuntimeError("ESP32 connection lost. Check the controller and heading.")
    expected = "photo_inferred_direction" if expected_photo else "command_estimate"
    if state.odometry_source != expected or state.photo_fault_mask:
        raise RuntimeError("ESP32 wheel feedback changed or failed. Check calibration.")
    for age in (state.age_s, state.emergency_status_age_s, state.wheel_feedback_age_s):
        if age is None or not math.isfinite(age) or age > maximum_age or age < -maximum_age:
            raise RuntimeError("ESP32 telemetry, wheel or emergency status is stale.")


def delivery_clock_start(mailbox, now):
    """Use control-loop monotonic time. A completed order releases its budget."""
    return now if mailbox.dispatched_at is None else mailbox.dispatched_at


def control_tick(
    controller, link, perception, now, started, dt, motors_enabled, route_intent=None,
    expected_photo=None,
):
    """SENSE -> DECIDE -> ACT once. The command is sent every tick (heartbeat).

    Used by run_robot() and by the simulator (sim/runner.py), so both run the
    exact same control step.
    """
    link_state = link.latest(now)
    if expected_photo is not None:
        check_live_feedback(link, link_state, expected_photo,
                            controller.sensors["maximum_telemetry_age_s"])
    if route_intent is None:
        decision = controller.step(
            now, started, dt, link_state, perception, motors_enabled
        )
    else:
        decision = controller.step(
            now,
            started,
            dt,
            link_state,
            perception,
            motors_enabled,
            route_intent=route_intent,
        )
    if decision.get("request_emergency_release"):
        link.request_emergency_release()
    link.send_speed(decision["applied_left_mps"], decision["applied_right_mps"])
    return decision, link_state


class PerceptionWorker:
    """Run detection/tracking on the newest frame in a background thread."""

    def __init__(self, camera, settings, detector, tracker, link, sensors):
        """Keep references only; start() launches the thread."""
        self.camera = camera
        self.camera_settings = settings["camera"]
        self.detector = detector
        self.tracker = tracker
        self.link = link
        self.sensors = sensors
        self.continuity = DetectionContinuity()
        from .motion_watch import MotionWatch

        self.motion_watch = MotionWatch()
        self.distance_settings = settings["distance"]
        self.health_monitor = CameraHealthMonitor(settings.get("camera_health"))
        self.lock = threading.Lock()
        self.result = None
        self.error = None
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)

    def start(self):
        """Begin processing frames."""
        self.thread.start()

    def latest(self):
        """Newest completed result, or None before the first frame."""
        with self.lock:
            return self.result

    def run(self):
        """Process frames until stopped; failures are reported to the control loop."""
        try:
            started_at = time.monotonic()
            previous_sequence, previous_capture, frame_id = -1, None, 0
            while not self.stop_event.is_set():
                frame, sequence, capture_time = self.camera.get_latest_frame()
                if self.camera.stop_capture_event.is_set():
                    raise RuntimeError("Camera stopped providing frames.")
                if frame is None:
                    if time.monotonic() - started_at > self.camera_settings.get(
                        "startup_timeout_s", 10
                    ):
                        raise RuntimeError(
                            "No camera images before camera.startup_timeout_s."
                        )
                    time.sleep(0.01)
                    continue
                if time.monotonic() - capture_time > self.camera_settings.get(
                    "maximum_frame_age_s", 2
                ):
                    raise RuntimeError("Camera frames are stale.")
                if sequence == previous_sequence or (
                    previous_capture is not None and capture_time <= previous_capture
                ):
                    time.sleep(0.005)
                    continue
                previous_sequence, previous_capture = sequence, capture_time
                frame_id += 1
                self.publish(self.process(frame, capture_time), frame_id)
        except Exception as error:
            self.error = error

    def process(self, frame, capture_time):
        """Health -> odometry at frame time -> detection -> tracking (if allowed)."""
        processing_started = time.perf_counter()
        height, width = frame.shape[:2]
        health = self.health_monitor.update(frame, capture_time)
        # Robot travel when this frame arrived, so our own approach is not
        # mistaken for object motion. None = no fresh telemetry: STOP later.
        odometry = self.link.odometry_at(
            capture_time, self.sensors["maximum_telemetry_age_s"]
        )
        odometry_ok = odometry is not None and all(math.isfinite(v) for v in odometry)
        detections, rotating, detector_ran = [], False, False
        if health["alert"] or not odometry_ok:
            self.tracker.tracks.clear()
            self.continuity.clear()
            self.motion_watch.previous = []
        else:
            travel_m, speed_mps, gyro_z_dps = odometry
            detections = self.detector.detect(frame)
            detector_ran = True
            rotating = abs(gyro_z_dps) > self.sensors["rotation_gyro_threshold_dps"]
            self.motion_watch.update(detections, capture_time, width, height, rotating)
            for detection in detections:
                if detection.get("navigation_relevance") == "rapid_motion_monitoring":
                    value, note = estimate_distance_m(
                        detection["bbox_xyxy"],
                        detection["label"],
                        width,
                        height,
                        self.distance_settings,
                    )
                    detection.update(
                        distance_m=value,
                        distance_note=note,
                        distance_status=(
                            "estimated" if value is not None else "unavailable"
                        ),
                    )
            inactive = [d for d in detections if not d.get("tracking_active", True)]
            detections = [d for d in detections if d.get("tracking_active", True)]
            if rotating:
                # StraightLineTracker assumes no rotation; history across a turn
                # would produce false object speeds. Positions are still used
                # by StopGoController, so obstacles still stop the robot.
                self.tracker.tracks.clear()
                self.continuity.clear()
                for detection in detections:
                    detection["motion"]["status"] = "speed_disabled_while_rotating"
                    detection["motion_status"] = "speed_disabled_while_rotating"
            else:
                self.tracker.update(
                    detections, capture_time, width, height, travel_m, speed_mps
                )
                detections = self.continuity.update(
                    detections, capture_time, width, height
                )
                detections = [
                    d
                    for d in detections
                    if d.get("observation_status") != "prediction_only"
                    or not any(
                        intersection_over_union(d["bbox_xyxy"], other["bbox_xyxy"])
                        > 0.35
                        for other in inactive
                    )
                ]
            detections += inactive
        return dict(
            frame=frame,
            width=width,
            height=height,
            capture_time=capture_time,
            health=health,
            detections=detections,
            odometry_ok=odometry_ok,
            rotating=rotating,
            detector_ran=detector_ran,
            inference_ms=(time.perf_counter() - processing_started) * 1000,
        )

    def publish(self, result, frame_id):
        """Make one result visible to the control loop atomically."""
        result["frame_id"] = frame_id
        with self.lock:
            self.result = result

    def stop(self):
        """Ask the thread to finish its current frame and exit."""
        self.stop_event.set()
        self.thread.join(timeout=5)


def wait_for_telemetry(link, port, timeout_s):
    """Block until the ESP32 reports (it resets and calibrates the gyro on connect)."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if link.error:
            raise RuntimeError(f"ESP32 serial link failed: {link.error}")
        if link.latest() is not None:
            return
        time.sleep(0.05)
    hint = (
        f" Last ESP32 message: {link.last_diagnostic}." if link.last_diagnostic else ""
    )
    raise RuntimeError(
        f"No telemetry from the ESP32 on {port}. Check the port, USB cable and that "
        f"firmware/esp32_robot is flashed ({link.rejected_lines} unreadable lines).{hint}"
    )


def run_robot(
    camera_settings,
    robot,
    show_window=False,
    motors_enabled=False,
    stop_event=None,
    *,
    device_adapters=None,
    mission_adapter=None,
):
    """Drive straight with stop/slow/resume until stopped; motors always end at zero.

    stop_event (threading.Event) requests an orderly shutdown. External test
    adapters are an in-process dependency injection, not a hardware CLI mode.
    """
    settings = prepare_robot_settings(camera_settings)
    devices = device_adapters if device_adapters is not None else PhysicalDevices()
    devices.validate(settings, robot)
    if mission_adapter is not None:
        mission_adapter.validate(settings, robot, motors_enabled)
    if devices.is_physical:
        hardware = load_hardware_profile()
        if motors_enabled:
            check_physical_drive_readiness(hardware)
            from .hardware_profile import verify_encoder_header
            verify_encoder_header(hardware)
            if robot.get("steering", {}).get("enabled") and not hardware.get(
                "steering", {}
            ).get("pivot_test_verified"):
                raise ValueError(
                    "Physical skid steering needs a verified pivot/swept-footprint test in config/hardware.json; Webots assumptions do not establish physical clearance."
                )
    serial_settings = robot["serial"]
    sensors, control, output = robot["sensors"], robot["control"], robot["output"]

    if mission_adapter is not None:
        # Keep the shorter bench timeout for robot.py. Deliveries use their own
        # finite budget including obstacle waits, pauses and automatic returns.
        control = dict(control, maximum_session_s=control["maximum_delivery_s"])
    detector = devices.detector(settings)
    tracker = StraightLineTracker(settings["motion"], settings["distance"])
    controller = RobotController(
        robot["navigation"],
        settings["distance"],
        sensors,
        control,
        (settings["camera"]["width"], settings["camera"]["height"]),
        steering=robot.get("steering"),
    )
    snapshot = DetectionSnapshot()
    link = camera = server = worker = log = None
    expected = None
    try:
        server = start_local_server(snapshot, output["api_port"], output["api_host"])
        link = devices.link(serial_settings, sensors)
        wait_for_telemetry(
            link, serial_settings["port"], serial_settings["startup_timeout_s"]
        )
        if devices.is_physical and motors_enabled:
            expected = hardware["wheel_feedback"]["enabled"]
            # F follows T on the wire. Allow a short bounded startup interval.
            deadline = time.monotonic() + 0.5
            while (
                link.wheel_feedback is None or link.emergency_feedback is None
            ) and time.monotonic() < deadline:
                time.sleep(0.01)
            state = link.latest()
            if (
                state is None
                or state.emergency_status_age_s is None
                or state.emergency_status_age_s > sensors["maximum_telemetry_age_s"]
            ):
                raise ValueError(
                    "ESP32 emergency interlock not confirmed. Build/upload the updated ESP32 firmware before driving."
                )
            actual = (
                state is not None
                and state.odometry_source == "photo_inferred_direction"
            )
            if expected != actual:
                raise ValueError(
                    "Firmware photo-feedback mode differs from config/hardware.json. Sync calibration and rebuild firmware before driving."
                )
        camera = devices.camera(settings)
        if mission_adapter is not None:
            mission_adapter.start(link)
        worker = PerceptionWorker(camera, settings, detector, tracker, link, sensors)
        worker.start()
        if output["write_log"]:
            results = PROJECT_DIRECTORY / "results"
            results.mkdir(exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
            log = (results / f"robot-{stamp}.jsonl").open("w", encoding="utf-8")
        mode_text = "MOTORS ENABLED" if motors_enabled else "DRY RUN - motors held at 0"
        print(
            f"ROBOT READY ({mode_text}). Dashboard port {output['api_port']}. Ctrl+C stops.",
            flush=True,
        )

        period = 1 / control["rate_hz"]
        started = previous_tick = next_tick = time.monotonic()
        last_published, preview, last_state = None, None, None
        while stop_event is None or not stop_event.is_set():
            now = time.monotonic()
            dt, previous_tick = now - previous_tick, now
            if worker.error:
                raise RuntimeError(
                    f"Perception stopped: {worker.error}"
                ) from worker.error
            if link.error:
                raise RuntimeError(
                    f"ESP32 serial link failed: {link.error}"
                ) from link.error

            perception = worker.latest()
            route_intent = (
                mission_adapter.sense(now, link)
                if mission_adapter is not None
                else None
            )
            budget_start = started
            if mission_adapter is not None:
                mailbox = mission_adapter.mailbox
                if mission_adapter.mission.state in ("idle", "arrived", "returned"):
                    mailbox.dispatched_at = None
                budget_start = delivery_clock_start(mailbox, now)
            decision, link_state = control_tick(
                controller,
                link,
                perception,
                now,
                budget_start,
                dt,
                motors_enabled,
                route_intent=route_intent,
                expected_photo=expected,
            )
            if mission_adapter is not None:
                decision["maximum_vision_age_s"] = control["maximum_vision_age_s"]
                mission_adapter.publish(now, decision, perception)
            speed = decision["applied_motor_speed_mps"]

            if decision["state"] != last_state:
                last_state = decision["state"]
                print(
                    f"{now - started:7.1f}s  {decision['state']:4}  {decision['reason']}",
                    flush=True,
                )
            gyro = link_state.gyro_z_dps if link_state else math.nan
            heading = link_state.heading_deg if link_state else math.nan
            if log:
                detections = perception["detections"] if perception else []
                log.write(
                    json.dumps(
                        dict(
                            t=round(now - started, 3),
                            state=decision["state"],
                            reason=decision["reason"],
                            overrides=decision["safety_overrides"],
                            target_mps=decision["target_speed_mps"],
                            applied_mps=speed,
                            applied_left_mps=decision["applied_left_mps"],
                            applied_right_mps=decision["applied_right_mps"],
                            estimated_mps=decision["estimated_speed_mps"],
                            nearest_gap_m=decision["nearest_gap_m"],
                            limiting_source=decision["limiting_source"],
                            ranges_m=decision["front_ranges_m"],
                            gyro_z_dps=gyro if math.isfinite(gyro) else None,
                            heading_deg=heading if math.isfinite(heading) else None,
                            telemetry_age_s=(
                                round(link_state.age_s, 3) if link_state else None
                            ),
                            vision_age_s=decision["vision_age_s"],
                            rotating=perception["rotating"] if perception else None,
                            labels=[d["label"] for d in detections],
                        ),
                        allow_nan=False,
                    )
                    + "\n"
                )

            # PRESENT once per new perception result (dashboard + optional window).
            if perception and perception["frame_id"] != last_published:
                last_published = perception["frame_id"]
                preview = draw_camera_alert(
                    annotate_frame(
                        perception["frame"],
                        perception["detections"],
                        perception["inference_ms"],
                        settings["motion"],
                        boxes_only=True,
                    ),
                    perception["health"],
                )
                ok, jpeg = cv2.imencode(".jpg", preview, [cv2.IMWRITE_JPEG_QUALITY, 80])
                snapshot.publish(
                    dict(
                        schema_version=1,
                        source="robot_pi_esp32",
                        status="running",
                        camera_active=True,
                        timestamp_utc=datetime.now(timezone.utc).isoformat(),
                        frame_id=perception["frame_id"],
                        image_width=perception["width"],
                        image_height=perception["height"],
                        inference_ms=round(perception["inference_ms"], 1),
                        model=detector.description,
                        classes=detector.class_names,
                        distance_mode=settings["distance"]["mode"],
                        distance_assumptions=settings["distance"],
                        motion_analysis=(
                            "speed_disabled_while_rotating"
                            if perception["rotating"]
                            else "straight_line_estimated_travel_compensated"
                        ),
                        camera_health=perception["health"],
                        detections=perception["detections"],
                        navigation=decision,
                        ego_motion=dict(
                            travel_m=link_state.travel_m if link_state else None,
                            speed_mps=decision["estimated_speed_mps"],
                            estimated=True,
                            odometry_source=(
                                link_state.odometry_source if link_state else "unknown"
                            ),
                            wheel_pulses=(
                                list(link_state.wheel_pulses) if link_state else []
                            ),
                            wheel_speeds_mps=(
                                [
                                    v if math.isfinite(v) else None
                                    for v in link_state.wheel_speeds_mps
                                ]
                                if link_state
                                else []
                            ),
                            photo_fault_mask=(
                                link_state.photo_fault_mask if link_state else None
                            ),
                            gyro_z_dps=gyro if math.isfinite(gyro) else None,
                            heading_deg=heading if math.isfinite(heading) else None,
                        ),
                        front_ranges_m=decision["front_ranges_m"],
                    ),
                    jpeg.tobytes() if ok else None,
                )
            if show_window and preview is not None and not show_preview(preview):
                break

            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()  # Overran; do not try to catch up.
    finally:
        if link:
            link.close()  # Motors first: sends zero, then the watchdog covers the rest.
        if mission_adapter is not None:
            mission_adapter.close()
        if worker:
            worker.stop()
        if camera:
            camera.close()
        if log:
            log.close()
        snapshot.publish(
            dict(
                schema_version=1, status="stopped", camera_active=False, detections=[]
            ),
            None,
        )
        if server:
            server.shutdown()
            server.server_close()
        if show_window:
            cv2.destroyAllWindows()


def main():
    """Entry point used by robot.py."""
    parser = argparse.ArgumentParser(
        description="Delivery robot: Pi camera + ESP32 stop/go"
    )
    parser.add_argument("--config", default=str(DEFAULT_CAMERA_SETTINGS_PATH))
    parser.add_argument("--robot", default=str(DEFAULT_ROBOT_SETTINGS_PATH))
    parser.add_argument(
        "--serial",
        help="Physical ESP32 serial device, e.g. /dev/ttyUSB0",
    )
    parser.add_argument("--window", action="store_true", help="Show the OpenCV window")
    parser.add_argument(
        "--drive",
        action="store_true",
        help="Actually command the motors. Without it every command is 0 (dry run).",
    )
    arguments = parser.parse_args()
    if not Path(arguments.config).exists():
        raise SystemExit(f"Camera settings not found: {arguments.config}")

    def stop_on_terminate(*_):
        """Turn a service stop signal into the normal cleanup path, which closes the motor link."""
        raise KeyboardInterrupt  # systemd stop -> same clean shutdown as Ctrl+C.

    signal.signal(signal.SIGTERM, stop_on_terminate)
    robot = load_robot_settings(arguments.robot)
    if arguments.serial:
        robot["serial"]["port"] = arguments.serial
    try:
        run_robot(
            load_settings(arguments.config),
            robot,
            show_window=arguments.window,
            motors_enabled=arguments.drive,
        )
    except KeyboardInterrupt:
        pass
    except Exception as error:
        print(f"Robot stopped: {error}", flush=True)
        raise SystemExit(1) from error
