# Code provenance and references

## Delivery app addition (13 November 2026)

`delivery_robot.py`, `src/vision_detection/route_navigation.py`, `mission_api.py`,
`physical_delivery.py`, `sim7600_gnss.py`, the separate `website/` project and editable
delivery map/configuration are project-authored integration. The map is traced
from the user's annotated Google Maps reference; satellite imagery/tiles are not
redistributed as app artwork. Routing uses Dijkstra's algorithm through Python
`heapq`. The website uses native HTML/CSS/JavaScript/SVG, with no map SDK or
third-party fonts/scripts. No new CV training or new detector weights were added.

USB GPS uses the local RMC parser in usb_gps.py. See [NMEA RMC fields](https://gpsd.gitlab.io/gpsd/NMEA.html). Survey conversion and drift checks are project code. Optional legacy GNSS parsing follows the [Waveshare SIM7600G-H HAT documentation](https://www.waveshare.com/wiki/SIM7600G-H_4G_HAT).
The reader uses [pySerial](https://pyserial.readthedocs.io/en/latest/pyserial_api.html).
The separate laptop website and Pi data APIs use
[Python HTTP server](https://docs.python.org/3/library/http.server.html).
The Pi route planner uses [heapq](https://docs.python.org/3/library/heapq.html)
for its shortest-path priority queue; the website does not plan routes.
These are API/format references; no upstream modem example was copied wholesale.

`sim/delivery_app.py`, `sim/campus_scene.py`, `sim/delivery_checks.py`, generated
Webots worlds and external launch/preview tools are laptop test integration,
excluded from component transfers. Cyberbotics scene assets retain existing
licenses. Test adapters never supply ground-truth class labels to physical CV.
Component roles and validation boundaries are in [DELIVERY_APP.md](DELIVERY_APP.md).

This project uses pretrained detection and existing open-source software. It was
not built entirely from scratch and no new detector was trained here. Application
files include integration from the existing local VisionDetect prototype and its
later revisions. The table distinguishes those files from upstream code/models
and from documentation consulted for an API or a formula. A reference link does
not mean that its example code was copied into this project.

The available local snapshot does not establish the authorship history of every
older line. This index records the identifiable dependencies, model provenance
and implementation references; it does not invent individual author credits.
Preserve the existing LICENSE and upstream notices when sharing. Full prior
credits are in [SOURCE_CREDITS.md](SOURCE_CREDITS.md); the development-machine
package inventory is in [THIRD_PARTY_SOFTWARE.md](THIRD_PARTY_SOFTWARE.md).
That inventory is not a lockfile for the packages later installed on a Pi.

## Upstream implementations and model weights

| Reference | Used for | Original source / documentation |
| --- | --- | --- |
| U1: Ultralytics YOLOE | Actual pretrained detector and inference library; the prepared small checkpoint is `models/outdoor_detector_small.pt` | [Repository](https://github.com/ultralytics/ultralytics), [YOLOE documentation](https://docs.ultralytics.com/models/yoloe/), [upstream license](https://github.com/ultralytics/ultralytics/blob/main/LICENSE) |
| U2: PyTorch | Execute the pretrained model | [Repository and license](https://github.com/pytorch/pytorch) |
| U3: OpenCV | Camera capture, image arrays/encoding and drawing | [Repository](https://github.com/opencv/opencv), [VideoCapture](https://docs.opencv.org/4.x/d8/dfe/classcv_1_1VideoCapture.html) |
| U4: NumPy | Image arrays and numeric operations | [Repository and license](https://github.com/numpy/numpy) |
| U5: Picamera2 / libcamera | Real Pi ribbon camera input, supplied through Raspberry Pi OS | [Picamera2 repository](https://github.com/raspberrypi/picamera2), [official manual](https://datasheets.raspberrypi.com/camera/picamera2-manual.pdf), [capture-array colour handling](https://github.com/raspberrypi/picamera2/blob/main/picamera2/request.py) |
| U6: pySerial | Physical Pi-to-ESP32 serial connection | [Repository](https://github.com/pyserial/pyserial), [Serial API](https://pyserial.readthedocs.io/en/latest/pyserial_api.html) |
| U7: CPython standard library | Threads, locks, clocks, JSON, local HTTP and packaging | [Repository](https://github.com/python/cpython), [HTTP server API](https://docs.python.org/3/library/http.server.html), [ZIP API](https://docs.python.org/3/library/zipfile.html) |
| U8: Arduino-ESP32 / ESP-IDF | GPIO, PWM, I2C, interrupts and FreeRTOS services linked into firmware | [Framework repository](https://github.com/espressif/arduino-esp32), [GPIO](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/gpio.html), [LEDC](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/ledc.html), [Wire/I2C](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/i2c.html) |
| U9: PlatformIO and Espressif32 toolchain | Compile/upload the ESP32 firmware; not a runtime simulator | [PlatformIO Core](https://github.com/platformio/platformio-core), [Espressif32 platform](https://github.com/platformio/platform-espressif32) |

The model was configured from the existing `yoloe-26s-seg.pt` foundation as
recorded in SOURCE_CREDITS.md. Prompt aliases are configuration, not retraining.
The optional people-specialist model and laptop OpenVINO exports are described
there separately; they are not silently enabled in the physical Pi profile.
Dependency implementations are installed through their packages/SDKs rather than
pasted into the application. Their own licenses remain in their distributions.

## Documentation and design references, not embedded third-party drivers

| Reference | Relevant implementation | Reference |
| --- | --- | --- |
| R1: Pinhole camera geometry | Focal-length and pixel/ground projection formulas; this project does not correct wide-lens distortion | [OpenCV camera model explanation](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html) |
| R2: Pi camera specifications | Nominal lens/FOV assumptions, never measured calibration | [Raspberry Pi Camera Module 3 product brief](https://datasheets.raspberrypi.com/camera/camera-module-3-product-brief.pdf) |
| R3: MPU-6050 registers | Gyro Z register 0x47, power/filter/range setup, signed values and sensitivity | TDK/InvenSense **RM-MPU-6000A-00, MPU-6000/MPU-6050 Register Map and Descriptions**: [legacy vendor document URL](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf), [vendor document search](https://www.invensense.tdk.com/en-us/search-result?query=6050). The old download may redirect; search the document identifier on TDK's site. |
| R4 | Direction and braking | [TI DRV8876](https://www.ti.com/lit/ds/symlink/drv8876.pdf) |
| R5: Ultrasonic measurement | Trigger/echo operation and pulse duration | [Adafruit US-100 product reference](https://www.adafruit.com/product/4019), [Arduino pulseIn API](https://docs.arduino.cc/language-reference/en/functions/advanced-io/pulseIn/) |
| R6: Board input restrictions | DevKit pin choices, including input-only GPIOs and required external pull-ups | [Espressif GPIO reference](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/gpio.html) |
| R7: CPU-only Pi setup | Install runtime wheels appropriate for the Pi, not laptop CUDA wheels | [PyTorch CPU wheel index](https://download.pytorch.org/whl/cpu), U5 official camera manual |

No third-party MPU driver, quadrature decoder, ROS/Nav2 implementation or trained
tracking model is embedded in the component source. The register accesses,
single-channel photo counters, association heuristics, least-squares velocity
fit and short constant-velocity corridor prediction are local prototype logic.
They use standard mathematics and the cited APIs, with the limitations documented
in the code. They are not a general navigation or collision-safety certification.

## File-by-file application map

All paths in this table are relative to the Pi package unless stated otherwise.
The source files below are local integration rather than vendored dependency
implementations. Their external calls or conceptual references are listed here.

| File under `src/vision_detection/` | Responsibility | External reference |
| --- | --- | --- |
| `__init__.py` | Package overview; importing it starts no devices | U7 |
| `camera.py` | Physical OpenCV/Picamera2 input and newest-frame capture thread | U3, U5 |
| `camera_health.py` | Debounced dark/covered-view heuristic | U3, U4; local heuristic |
| `camera_model.py` | Shared coordinate axes and pinhole projection | R1, R2; local math |
| `detector.py` | Run YOLOE and convert outputs into observation records | U1, U2, U4 |
| `object_library.py` | Validate class/category/mobility configuration | U7; local catalog |
| `prompt_library.py` | Map visual prompt aliases to canonical output labels | U1 prompt interface; local mapping |
| `object_navigation.py` | Per-class monitoring and clearance settings | R1; local filtering policy |
| `distance.py` | Size/ground-plane distance and rejection reasons | R1; local formulas |
| `tracking.py` | Tentative IDs, recent samples, velocity fitting and zone entry | Local association/math; not a third-party tracker |
| `ego_motion.py` | Straight-heading wheel-travel compensation | Local math; direction/slip limitations remain |
| `motion.py` | Explicit unknown/unmeasured motion fields | U7 |
| `motion_watch.py` | Cheap class-independent rapid image-motion attention | Local image heuristic; not metric velocity |
| `detection_continuity.py` | Bounded, explicitly labelled predictions across short gaps | Local history bookkeeping |
| `perception_fusion.py` | Box overlap and duplicate/conflicting observation reduction | Local overlap heuristics, U1 outputs |
| `navigation_vision.py` | Conservative recent/far visual bounds for navigation | R1; local bound policy |
| `longitudinal_control.py` | Camera corridor slow/stop/resume decisions | Local policy and relative trajectory geometry |
| `range_policy.py` | Sonar roles, freshness, optional recent-range bounds | R5; local interpretation of telemetry |
| `side_person.py` | Timed observation before cautious side passing | Local policy; current clearance still checked |
| `skid_steer.py` | Optional gyro-bounded opposite-wheel pivots | Local state machine; no copied navigation stack |
| `motion_limits.py` | Bounded command acceleration/deceleration | Local arithmetic |
| `robot_control.py` | Critical-input checks and applied per-side commands | Local control integration |
| `esp32_link.py` | Parse T/E/F telemetry, send C/R, align wheel travel to frames | U6, U7; project-specific protocol |
| `firmware_constants.py` | Read constants from the supplied reference header | U7; project-specific header contract |
| `hardware_profile.py` | Physical parts, calibration and readiness gates | User's component table, R2/R4/R5/R6 |
| `robot_config.py` | Validate serial/freshness/control/navigation settings | U7; physical firmware constants |
| `settings.py` | Load and validate grouped camera/CV settings | U7 |
| `robot_runtime.py` | Physical devices, perception thread, control heartbeat and cleanup | U3/U5/U6/U7; local coordination |
| `runtime.py` | Camera-only CV flow without motor commands | U1/U3/U5/U7; local coordination |
| `display.py` | Coloured boxes and optional camera-window text | U3; local layout |
| `server.py` | Read-only local JSON/JPEG routes; website pages are hosted separately on the laptop | U7; local route allowlist |

## Other component files

| File or group | Origin/use and references |
| --- | --- |
| `app.py`, `robot.py` | Local entry points; the upstream model is credited at the top of app.py and in detector.py |
| `scripts/bench_straight.py`, `bench_vision_pi.py`, `eval_vision.py` | Local physical measurement/benchmark helpers; U1/U3/U5/U6/U7; CSV truth is supplied by the tester |
| `tools/test_camera.py`, `calibrate_camera.py`, `esp32_console.py`, `check_cv_dependencies.py` | Local bring-up helpers using the listed APIs; no hardware starts just by editing files |
| `pi/*.sh`, `pi/requirements.txt` | Local setup/start commands using U5/U7 and R7; dependencies retain their package notices |
| `config/*.json`, `config/cameras/*.json` | Local/user settings, class catalog and prompts; FOV values use R2 and require real calibration |
| `website/cv/index.html`, `styles.css`, `viewer.js` | Laptop-only camera-view presentation; no external UI framework or copied website template |
| `models/outdoor_detector_small.pt` | Upstream pretrained weights configured by the earlier local preparation workflow; U1/U2, not a new model trained here |
| `firmware/esp32_robot/include/*.h` in Pi package | Reference constants read by Python; these do not run a second motor controller |

In the **ESP32-Firmware** folder:

| File | Origin/use and references |
| --- | --- |
| `src/main.cpp` | Local motor/sensor/serial integration using U8, R3/R4/R5; ISR, watchdog and release logic are project-specific |
| `include/pins.h` | User-hardware pin assignments checked against R6; not a copied board library |
| `include/robot_config.h` | Editable project timing, motor and sensor assumptions; R3/R4/R5; unmeasured values remain placeholders |
| `include/photo_calibration.h` | Generated from the local physical hardware manifest; never replace unknown disc slots with simulator values |
| `include/photo_feedback.h` | Local pulse/window/stall logic using U8 GPIO interrupts; one channel cannot independently sense wheel direction |
| `platformio.ini` | Local build selection using U9 and Arduino-ESP32; pinned platform settings are not simulator settings |

## Laptop-only material

The sharing archive excludes Webots worlds, scene assets, virtual devices and
laptop test results. Their separate Cyberbotics asset references remain in
`simulation/README.md` in the original laptop project. Development formatters and
pytest are listed in the earlier source credits/inventory; they are not copied
into the Pi runtime. The transfer builder uses U7's filesystem/ZIP/hash APIs.

When adding actual copied/adapted third-party code later, record its exact URL,
revision/version, license/notice and local modifications next to that section and
in this index. Do not relabel upstream code as locally authored.
