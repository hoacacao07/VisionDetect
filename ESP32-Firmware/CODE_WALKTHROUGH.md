# Reading the robot code

This guide is a map of the commented source, not a promise that uncalibrated
hardware is ready to drive. Source/model ownership is explained in
[CODE_SOURCES.md](CODE_SOURCES.md). Start with the package README and WIRING.md.
Opening VS Code is for editing; it starts no camera, simulator or motor.

## Which computer does what?

| Part | What runs there |
| --- | --- |
| Raspberry Pi 5 | Python camera capture, recognition, estimated distance/movement, navigation decisions and JSON/JPEG data APIs |
| ESP32 DevKit V1 | Compiled C++ motor/sensor firmware; three US-100 readings, gyro, optional four photo counters, local emergency brake and command watchdog |
| Laptop website/browser | Displays observations and sends named checkpoint/pause/resume/cancel requests; it does not calculate detections, plan routes or send raw motor commands |
| Laptop VS Code | Edits these files; it has no project tasks controlling a simulation |

`app.py` runs camera-only CV. `robot.py` adds the real ESP32 control loop.
`delivery_robot.py` adds checkpoint missions and Waveshare localization to that
same physical runtime. These are launchers: the actual behavior lives under
`src/vision_detection/`.
The Pi's copy of `firmware/esp32_robot/include/` is reference data for validating
limits; the ESP32 executes the separately compiled firmware, not Python.

## Read the Pi flow in this order

1. **settings.py / robot_config.py / hardware_profile.py** load values and reject
   invalid units, missing calibration or unverified drive readiness before I/O.
2. **camera.py** captures images on a background thread. It retains the newest
   image instead of a growing queue, so old frames do not accumulate delay.
3. **robot_runtime.py, PerceptionWorker.process** checks visibility and wheel
   travel at capture time, calls detection, then tracking. The slower CV worker
   is separate from the regular control heartbeat.
4. **detector.py** invokes the pretrained YOLOE library. It creates labels,
   confidence and pixel boxes; recognizing a car does not itself mean STOP.
5. **object_navigation.py / motion_watch.py** pause detailed tracking for clearly
   distant/lateral boxes, but watch rapid image changes in every class. Pixel
   movement only increases attention; it is not a speed in metres per second.
6. **tracking.py / ego_motion.py** associate tentative identities and fit recent
   motion. Ego compensation removes estimated straight-line robot travel.
   Turning invalidates that straight-heading assumption, so speed history resets.
7. **longitudinal_control.py** checks each object's class clearance and whether
   its estimated relative trajectory enters the forward safety corridor. Close
   or uncertain central obstacles can stop the robot. Safely lateral/distant
   objects are not hazards merely because of their label.
8. **robot_control.py** applies freshness/fault checks and command ramps. Optional
   skid_steer.py uses opposite side signs for a bounded reactive pivot. The new
   route adapter can request differential turns through the same safety step;
   general backwards travel/off-path obstacle detours are not implemented.
9. **esp32_link.py** sends a new per-side command every control tick, including
   zero. **server.py** publishes JSON/JPEG observations. The independent laptop
   **website/** project displays them; it is excluded from the Pi transfer.
10. **robot_runtime.py's finally block** closes the link first and releases the
    worker, camera and server even when an error or stop signal occurs.

The ESP32 watchdog does not depend on the browser staying open. A MOVE decision
is a request; actual movement status comes from feedback, or is explicitly
labelled unverified when only command estimates are available.

## Read the ESP32 firmware in this order

- **include/pins.h** names physical GPIOs. **robot_config.h** holds tunable
  timing/limits. **photo_calibration.h** holds measured disc/wheel settings.
- **setup()** brakes both sides first, configures inputs, calibrates the gyro
  while stationary, then starts the ultrasonic task. Boot does not authorize
  forward movement.
- **ultrasonicTask()/sampleUltrasonic()** sample one sensor at a time. Echo time
  is converted from microseconds to round-trip distance and divided by two.
  No echo is unknown. The local emergency mask uses bits for left/centre/right.
- **loop()** reads serial, checks the command timeout and emergency mask before
  applying routine motor updates. Local emergency braking bypasses the usual
  speed ramp and does not wait for another Pi decision.
- **updateSide()/drive()** ramp requested speed, select H-bridge direction pins
  and map speed through the current calibrated-or-placeholder PWM model.
  **brake()/stopNow()** request electrical braking and clear stored targets.
- **photoEdge()/updatePhotos()** count edges, estimate speed over a time window
  and flag missing wheel motion. One channel per wheel means direction is
  inferred from commands. Slip and external pushing are not independently sensed.
- **imuBegin()/updateImu()** calibrate and integrate gyro Z into heading. This
  firmware does not currently measure physical roll/pitch for a tip-over stop.
- **sendTelemetry()** reports numbers plus their source/fault state. Python
  must not interpret unknown data as zero distance, zero speed or clear space.

## The serial messages

| Prefix | Direction | Meaning |
| --- | --- | --- |
| C | Pi -> ESP32 | Sequence counter and signed left/right speeds in m/s; positive is forward |
| R | Pi -> ESP32 | Request emergency release; the ESP32 rechecks its own conditions and a later new C is required to move |
| T | ESP32 -> Pi | Sensor/travel/gyro measurements; nan marks unknown |
| E | ESP32 -> Pi | Local ultrasonic emergency bit mask and ESP32 time |
| F | ESP32 -> Pi | Wheel pulse counts/speeds, odometry mode and photo fault mask |
| # | ESP32 -> Pi | Human-readable diagnostic, not a measurement frame |

Pi receipt/capture timestamps use a monotonic clock, so changing the wall-clock
date does not distort velocity. ESP32 millisecond timestamps are a separate
clock. The link aligns measurements using receipt time rather than assuming both
computers' clocks are identical. Sequence numbers are counters, not authentication.
F mode 0 identifies command estimates, 1 calibrated photo feedback with inferred
direction, 2 uncalibrated feedback and 3 feedback fault.

## Units and field names

| Name | Meaning |
| --- | --- |
| `_m`, `_mps`, `_mps2` | Metres, metres/second, metres/second squared |
| `_s`, `_ms`, `_us` | Seconds, milliseconds, microseconds; convert before comparing |
| `_px`, `bbox_xyxy` | Pixels; a box is [left, top, right, bottom] |
| forward / left | Robot/camera ground coordinates; positive left is the robot's left |
| degrees / radians | Explicit angle units; trigonometric functions use radians |
| confidence | Detector label score, not distance accuracy or a safety probability |
| None / null / NaN | Unknown; never silently replace these with a safe-looking zero |
| prediction_only | Brief retained hypothesis, not a fresh recognition or measurement |

## Settings to edit later

See [config/README.md](../Pi-Robot-Code/config/README.md) for the configuration map. Change
values in configuration, not in drawing code. JSON does not allow comments, so
its explanations live in that guide and the schema. Restart a running program
after an edit; VS Code does not apply a new value to an already-running process.

Distances/speeds inherit camera height, pitch, focal length, visible-base and
level-ground assumptions. A wider field of view does not provide a depth sensor.
The model can miss or misclassify objects; IDs can swap in crowds; constant-velocity
prediction cannot know a future sudden turn. These limits are why measured camera,
wheel and braking calibration remain required before physical driving.

The delivery addition is explained in [DELIVERY_APP.md](../Pi-Robot-Code/docs/DELIVERY_APP.md).
`delivery_robot.py` composes the existing runtime with `physical_delivery.py`;
`mission_api.py` receives bounded, versioned app commands; `route_navigation.py`
plans connected paths and requests side speeds. `sim7600_gnss.py` validates the
Waveshare GNSS response. Final camera/ESP32 safety checks still cap or stop those
requests. The app has no raw wheel-speed endpoint. Whole-body pose prediction,
unrestricted autonomous driving and vending remain future work. Laptop scenes
and their ground truth stay outside the shipped component source.
