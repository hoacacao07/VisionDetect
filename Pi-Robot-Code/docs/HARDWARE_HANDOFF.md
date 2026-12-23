# Hardware arrival and transfer guide

The prototype software is written around the user's fixed parts list. The
website is an independent laptop program. This guide separates installation and
measured settings from the software that is already implemented.

## Which package goes where

- **Pi-Robot-Code:** copy onto the Raspberry Pi 5 running 64-bit Raspberry Pi OS.
  It contains camera/CV, localization, checkpoint missions, robot safety and
  JSON/JPEG communication APIs. It contains no website HTML/CSS/JavaScript.
- **ESP32-Firmware:** build/upload from a laptop to the ESP32 using PlatformIO.
  Copying Python source to the ESP32 does not install its firmware.
- **Website-Code:** keep on the laptop. Its own server displays the map, controls
  and camera data, and sends requests to the Pi. No CV models are loaded here.

## Every listed part is accounted for

| Fixed component | Quantity | Software responsibility / build setting |
|---|---:|---|
| Raspberry Pi 5, 4GB | 1 | Pi camera/CV, mission, localization and API runtime |
| ESP32 DevKit V1 | 1 | Existing Arduino firmware, sensor sampling, motor output and watchdog |
| US-100 ultrasonic sensor | 3 | ESP32 timed echo sampling and local emergency brake/release |
| VK-162 USB GPS | 1 | USB NMEA receiver on the Pi |
| EverExceed LDP 12-12 LiFePO4 | 1 | Hardware power supply; verify limits and protection during assembly |
| CQRobot CQR37D12V-L 270:1 at 6 V | 4 | Four motors driven as left/right sides; direction, duty/speed and ramps are editable |
| GODIYMODULES DRV8876 in IN/IN mode | 4 | ESP32 PWM/direction/braking outputs; pins and inversion are in the firmware header |
| Arducam IMX708 Camera V3 | 1 | Picamera2 capture and existing YOLOE detection; editable camera/geometry settings |
| MPU-6050 / GY-521 | 1 | ESP32 gyro initialization/calibration, relative heading and fault reporting |
| DKARDU LM393 optical interrupter and wheel disc | 4 | Four pulse counters/feedback paths; enable after pulse counts and voltages are measured |
| Yahboom 5V/5A board | 1 | Pi, USB GPS, USB-powered ESP32 and sensors, camera and cooler. Verify combined loads in hardware.json |
| ACEIRMC CC/CV set to 6V | 1 | Motor supply; measure actual loaded motor response |
| Pi Active Cooler | 1 | Controlled by Pi OS |
| ShareGoo 85 mm wheel with uxcell 6 mm bore / 12 mm hex hub | 4 | Wheel diameter/travel calibration and mechanical traction |
| Phone hotspot | 1 | Pi network access |
| Main power switch | 1 | Hardware power isolation; no invented software control line |
| Fuse holder | 1 | Hardware protection; determine the fuse rating from the actual build |

Power components do not need invented software
drivers. Their wiring, ratings and protection belong in WIRING.md and measured
hardware checks. The hardware profile records the current build.

## First setup when the parts arrive

1. Follow WIRING.md, verify supplies/logic levels and initially raise the wheels.
2. Upload the ESP32 firmware after checking its pin map and motor direction.
3. On the Pi, from Pi-Robot-Code run `bash pi/setup.sh`.
4. Test the camera using `bash pi/test_camera.sh`; stop that test before starting
   CV. `bash pi/start_cv.sh` tests CV alone without needing the whole robot.
5. Enter the distinct ESP32 and VK-162 USB serial ports. Connect the Pi to the
   phone hotspot and verify private access from the laptop.
6. Enter measured camera/wheel/gyro/route settings using the table below.
7. Run python tools/preflight.py for an offline check. Read [localization](LOCALIZATION.md) and [power and braking checks](../WIRING.md). Start the integrated robot with `bash pi/start_delivery.sh`. This is a dry run
   with motor commands held at zero. The Pi starts data APIs only.
8. Run Website-Code separately on the laptop, using its README to forward the
   Pi API/camera ports. Then test requests and displayed feedback.
9. Only after bench checks pass, use `bash pi/start_delivery.sh --drive` for
   supervised movement. All existing readiness checks still apply.

## Settings to fill in, rather than rewrite the control code

| Measurement / installation detail | File |
|---|---|
| ESP32 serial port, stop/slow distances, ramps and session limit | config/robot_navigation.json |
| Camera driver/resolution/model and measured geometry | config/cameras/robot.json; camera calibration guide |
| VK-162 USB port, GNSS uncertainty and known starting heading | config/delivery_hardware.json |
| Surveyed map anchor/scale/rotation, approved paths and checkpoints | config/expo_delivery_map.json and config/delivery_hardware.json |
| Wheel pulse count, signal levels and completed hardware checks | config/hardware.json and firmware include/robot_config.h |
| Motor pins/inversion, loaded duty/speed, gyro orientation and emergency limits | ESP32 include/robot_config.h |
| Laptop website port and forwarded robot API address | Website-Code/website.json |

Rebuild/re-upload ESP32 firmware after changing its header values. Rebuild the
transfer after editing laptop source; source files are saved on disk and VS Code
is an editor only. No simulator or website is automatically run on the Pi.

False/null physical verification fields are deliberate. The legacy
`planned_components` key in hardware.json preserves the earlier configuration
layout for existing configuration readers.

The unknowns cannot be truthfully filled before measurements: encoder
interruptions per wheel revolution, loaded wheel diameter, motor/braking response,
GPS alignment/accuracy and power behavior. Hardware testing can still reveal
fixes. In particular, if GPS/wheel/gyro localization cannot stay within the path
margin, additional localization work will be needed with the fixed parts; the
software must not claim that increasing a GPS decimal precision solves this.

Source/model/library credits are preserved in CODE_SOURCES.md, SOURCE_CREDITS.md
and Website-Code/CREDITS.md. Overall architecture: DELIVERY_APP.md.

## What was checked for this handoff

The delivery software has an earlier recorded Webots/app test in
[DELIVERY_VALIDATION.md](DELIVERY_VALIDATION.md). The sharing pass also checks
standalone Pi imports/entry-point help, website-to-robot API communication,
separate packages/tokens, excluded private environments/simulator assets,
archive integrity and file hashes. The website's remaining-route display has
regression checks for movement, crossings, repeated trips, pause and completion.
These checks do not flash hardware or replace physical calibration/bench tests.
