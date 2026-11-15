# Code & editing guide

[← Project home](../README.md) · [Settings](../config/README.md) · [Distance guide](DISTANCE_GUIDE.md)

Begin with [HARDWARE_HANDOFF.md](HARDWARE_HANDOFF.md) and
[CODE_WALKTHROUGH.md](CODE_WALKTHROUGH.md). Camera profiles are independent full
settings files selected with `--config`. Navigation limits have startup validation.
The component package contains physical code; the website and simulator are
separate laptop projects.

## Read the project in this order

1. **`app.py`** — a small launcher that finds the source folder.
2. **`runtime.py`** — camera-only flow; **`robot_runtime.py`** — ESP32 control and perception flow; **`delivery_robot.py` / `physical_delivery.py`** — mission and Waveshare integration.
3. Open the module for the part you want to change. Each has a short responsibility statement at the top.

## One responsibility per module

| Module | Owns | Does not own |
| --- | --- | --- |
| `camera.py` | Camera connection, background capture, newest frame | Recognition, distance, motor decisions |
| `camera_health.py` | Debounced visibility warning and alert banner | Proof of a physical cover or navigation permission |
| `detector.py` | Model loading, label/box prediction, observation records | Drawing, camera hardware, logging |
| `perception_fusion.py` | Duplicate people and strongly conflicting overlapping labels | Training or movement decisions |
| `prompt_library.py` | Visual description aliases mapped to stable categories | Training or simulator truth |
| `detection_continuity.py` | Brief explicitly labelled track predictions | New detections or fabricated measurements |
| `motion_limits.py` | Physical motor command acceleration/braking ramps | Simulation clocks or scene truth |
| `ego_motion.py` | Straight-heading wheel-encoder compensation | Turning, SLAM or simulator truth |
| `longitudinal_control.py` | Shared Pi slow/stop/resume policy | Steering or physical motor drivers |
| `distance.py` | Size and ground-plane formulas, rejection reasons | Model loading or physical sensor measurements |
| `object_navigation.py` | Per-class monitoring windows and response profiles | Recognition or simulator truth |
| `motion_watch.py` | Class-independent rapid image-motion screening | Metric speed or a stop decision by itself |
| `object_library.py` | Validated labels, categories and mobility defaults | Measured movement or hazard decisions |
| `motion.py` | Shared unknown/default motion record | Tracking or motor commands |
| `tracking.py` | Session IDs, velocity fitting and example-zone prediction | Moving-robot compensation or physical contact prediction |
| `display.py` | Native camera overlay and window controls | Detection or distance calculations |
| `server.py` | Thread-safe snapshots and read-only JSON/JPEG API | Website files or movement requests |
| `mission_api.py` / `route_navigation.py` | Bounded app requests, approved-path planning and route intent | Website hosting or bypassing emergency stops |
| `physical_delivery.py` / `sim7600_gnss.py` | Real modem readings, localization and mission runtime hook | Invented GPS accuracy or simulator truth |
| `settings.py` | Project paths, grouped settings, common input validation | Live detection |
| `runtime.py` | Connects the stages, metadata logs and cleanup | Detailed mathematics or page layout |

## Change one thing at a time

For physical movement, follow [HARDWARE_HANDOFF.md](HARDWARE_HANDOFF.md).
CV-only viewing sends no wheel commands. Simulation assets and launchers are
deliberately excluded from this component package.

| Your change | Edit | Then |
| --- | --- | --- |
| Camera adapter / source / resolution | Active camera profile: `config/cameras/pi-cv.json` or `robot.json` → `camera` | Restart; recalibrate if optics/crop changed |
| Detection threshold / speed | settings → `detection` | Restart and compare missed/false detections |
| Distance assumptions | settings → `distance` | Restart and validate at measured distances |
| Target object categories | `config/outdoor_objects.json` → `motion_groups` → `categories` | Requires matching prepared model/prompts; preparation tools live in the development project |
| Per-object monitoring / stop / slow distances | `config/object_navigation.json` | Restart and validate; global minimum safety bounds still apply |
| Routes/checkpoints, surveyed GPS alignment | `config/delivery_map.json`, `delivery_hardware.json` | Survey and test localization before allowing physical drive |
| Motor/sensor pins, watchdog and local ultrasonic emergency limits | ESP32 `include/robot_config.h`, `pins.h` | Rebuild and upload firmware after verifying wiring |
| Distance formulas | `src/vision_detection/distance.py` | Run tests, then validate measurements |
| Matching / speed / arrival logic | `src/vision_detection/tracking.py` | Test synthetic paths and real camera observations |
| Covered / dark camera warning | `src/vision_detection/camera_health.py` | Check alert delay and visibility recovery |
| Camera overlay | `src/vision_detection/display.py` | Restart detector |
| Browser appearance | Separate Website-Code `assets/app.css` or `cv/styles.css` | Refresh browser |
| Browser structure / headings | Separate Website-Code `assets/index.html` or `cv/index.html` | Refresh browser |
| Cards / browser refresh logic | Separate Website-Code `assets/app.js` or `cv/viewer.js` | Refresh browser |
| Model inference performance | Active profile `detection` and `scripts/bench_vision_pi.py` | Benchmark on the actual Pi; recheck recognition quality |

## Helper tools

Run from the project root with this project's interpreter:

```bash
# On the Pi after setup; no camera is opened by --help.
.venv/bin/python tools/calibrate_camera.py --help
.venv/bin/python scripts/bench_vision_pi.py --help
.venv/bin/python tools/esp32_console.py --help
```

Do not edit `.venv/`, downloaded model binaries, or generated results to change behavior.

## Conventions to preserve

- `_px` = pixels; `_m` = metres; `_ms` = milliseconds. Angles say degrees or radians.
- A box is `[left, top, right, bottom]`. Images are not mirrored. Horizontal offset is −1 at the left through +1 at the right.
- OpenCV colors are BGR, unlike browser CSS colors.
- Distance `None` in Python becomes `null` in JSON. Unknown is never converted to zero.
- Capture freshness uses a monotonic clock; JSON `timestamp_utc` records publication time.
- Label confidence is not distance confidence.
- Camera capture keeps only the newest frame. A lock protects snapshots shared with browser threads.
- `finally` releases the camera, metadata log and HTTP port even after errors.

## Robot/controller interface

Read [CODE_WALKTHROUGH.md](CODE_WALKTHROUGH.md) for the implemented Pi/ESP32
serial protocol and [DELIVERY_APP.md](DELIVERY_APP.md) for mission requests.
Search **`NAV-`** for extension comments and remaining assumptions.

Preserve API/telemetry field names when extending the program. Check timestamps
and handle missing/unknown observations. Motor policy belongs in the Pi
controller and ESP32 local interlocks; the browser only requests missions.

## Verify an edit

Stop the old camera window with **Q**, run checks in an external terminal, then run the detector again. Do not launch two detector instances against the same camera/port.


## Object mobility and future navigation

`object_library.py` loads and validates the editable label/category/mobility catalog. `motion.py` defines unavailable defaults; `tracking.py` fills track IDs, image speeds and supported metric/zone estimates for the stationary camera. See [Motion & navigation](MOTION_AND_NAVIGATION.md) before changing tracking or prediction. Adding labels requires model preparation; regrouping existing labels only needs a restart. No Python changes are needed for a new category.
