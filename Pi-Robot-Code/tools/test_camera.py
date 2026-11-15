"""Camera-only diagnostic using the production camera/health/browser pipeline.

No detector import, pretrained weights, distance estimates or motors are used.
Run before CV to separate camera/cable/driver problems from model problems.
"""

# Local project helper; API/dependency references: docs/CODE_SOURCES.md.

import argparse
from datetime import datetime, timezone
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import cv2
from vision_detection.camera import LatestFrameCamera
from vision_detection.camera_health import CameraHealthMonitor, draw_camera_alert
from vision_detection.server import DetectionSnapshot, start_local_server
from vision_detection.settings import load_settings, PROJECT_DIRECTORY


def run(config_path, duration_s):
    """Publish raw camera frames for a bounded interval, then release resources."""
    settings = load_settings(config_path)
    snapshot = DetectionSnapshot()
    camera = server = None
    health = CameraHealthMonitor(settings.get("camera_health"))
    count, sequence = 0, -1
    started = time.monotonic()
    dimensions = None
    try:
        server = start_local_server(snapshot, settings["output"]["api_port"])
        camera = LatestFrameCamera(settings["camera"])
        print(
            f"Camera-only test: http://127.0.0.1:{settings['output']['api_port']}",
            flush=True,
        )
        print(
            "Detection OFF. Ctrl+C stops. See pi/README.md for laptop viewing.",
            flush=True,
        )
        while time.monotonic() - started < duration_s:
            frame, latest, captured = camera.get_latest_frame()
            now = time.monotonic()
            if camera.stop_capture_event.is_set():
                raise RuntimeError("Camera stopped supplying images.")
            if frame is None:
                if now - started > settings["camera"].get("startup_timeout_s", 10):
                    raise RuntimeError(
                        "No initial camera image: check camera connection/index."
                    )
                time.sleep(0.01)
                continue
            if now - captured > settings["camera"].get("maximum_frame_age_s", 2):
                raise RuntimeError("Camera stopped supplying fresh images.")
            if latest == sequence:
                time.sleep(0.005)
                continue
            sequence = latest
            count += 1
            height, width = frame.shape[:2]
            dimensions = (width, height)
            state = health.update(frame, captured)
            preview = draw_camera_alert(frame, state)
            success, jpeg = cv2.imencode(
                ".jpg", preview, [cv2.IMWRITE_JPEG_QUALITY, 80]
            )
            snapshot.publish(
                dict(
                    schema_version=1,
                    status="running",
                    camera_active=True,
                    source="camera_test",
                    camera_health=state,
                    timestamp_utc=datetime.now(timezone.utc).isoformat(),
                    frame_id=count,
                    image_width=width,
                    image_height=height,
                    inference_ms=0,
                    model="Camera test: detection disabled",
                    classes=[],
                    detections=[],
                    distance_mode="off",
                    distance_assumptions={"mode": "off"},
                    capture_age_ms=round((time.monotonic() - captured) * 1000, 1),
                ),
                jpeg.tobytes() if success else None,
            )
            if count % 30 == 1:
                print(
                    f"Received {count} fresh frames; actual image {width} x {height}",
                    flush=True,
                )
        if not count:
            raise RuntimeError("Test ended without a camera image.")
    finally:
        if camera:
            camera.close()
        snapshot.publish(
            dict(status="stopped", camera_active=False, detections=[]), None
        )
        if server:
            server.shutdown()
            server.server_close()
        print(
            f"Camera test ended: {count} received frames, dimensions={dimensions}.",
            flush=True,
        )


def main():
    """Parse diagnostic settings without loading detector dependencies."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config", default=str(PROJECT_DIRECTORY / "config/cameras/pi-cv.json")
    )
    parser.add_argument(
        "--seconds", type=float, default=60, help="Test duration, seconds"
    )
    args = parser.parse_args()
    if not 0 < args.seconds < float("inf"):
        parser.error("--seconds must be positive and finite")
    try:
        run(args.config, args.seconds)
    except KeyboardInterrupt:
        pass
    except Exception as error:
        parser.exit(1, f"Camera test failed: {error}\n")


if __name__ == "__main__":
    main()
