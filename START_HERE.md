# SASE autonomous delivery robot · Pi 5 and ESP32

This repository contains the physical robot software. The separate website runs on a laptop.
The release targets four DFRobot FIT0489-B gearmotors, two Cytron MDD3A boards and four 72 mm Hogback wheels.
The motor interface changed. Review [the pin table](Pi-Robot-Code/WIRING.md) before connecting power.
Do not use the previous enable and direction wiring.

## Restore the detector

Download outdoor_detector_small.pt from the matching GitHub Release. From the repository root run

    python3 install_model.py /path/to/outdoor_detector_small.pt

On Windows use py -3 instead of python3. The installer checks the SHA-256 against MODEL_MANIFEST.json.
If the correct model is already installed, run the command without the file argument to verify it.
Use only the trusted project weights. Keep the model in the Pi copy when transferring it.

## Bring-up

1. Copy Pi-Robot-Code including the restored model to 64-bit Raspberry Pi OS. From that folder run bash pi/setup.sh, then bash pi/test_camera.sh --seconds 60. After the test ends run bash pi/start_cv.sh for vision alone.
2. Build ESP32-Firmware with PlatformIO on the laptop. Check wiring, motor polarity, physical stop and watchdog with the wheels lifted. The firmware can act on valid serial commands. Keep motor power disconnected during initial setup.
3. Follow [the hardware handoff](Pi-Robot-Code/docs/HARDWARE_HANDOFF.md) and [delivery setup](Pi-Robot-Code/docs/DELIVERY_APP.md). Measure camera geometry and configure distinct ESP32 and modem serial paths. Stop CV-only mode before running bash pi/start_delivery.sh. Default delivery mode holds motor commands at zero.
4. Configure measured wheel feedback in Pi-Robot-Code/config/hardware.json. Run python3 Pi-Robot-Code/tools/sync_photo_calibration.py with both folders present, rebuild and flash the ESP32, and transfer updated Pi settings. Keep robot_config.h identical in both include folders after tuning.
5. Open the separate website over the documented SSH forwards. Never publish the control ports to the internet.

## Physical limits

Autonomous driving is locked. The route needs a surveyed anchor and heading. The default 3 m position uncertainty exceeds the 0.35 m allowed margin. Verify positioning on site. Do not reduce uncertainty without measurements.
The 0.15 m/s motor estimate is unloaded. Verify loaded speed, braking, emergency sensors, supply capacity and pivot clearance before enabling motion.
Software checks on a laptop do not validate the assembled robot. See each component folder for setup, licensing and credits.

## Delivery limits and recovery

- Synchronize the Pi clock before starting GNSS. Live modem times must advance and match UTC within the configured fix age (2.5 seconds by default, with 0.5 seconds of future clock tolerance). Missing fixes and large jumps stop navigation. Check alignment and actual GPS uncertainty if the robot holds position.
- A route must stay near its active segment. A position on another path cannot authorize a shortcut. Keep the operator with the robot.
- In config/robot_navigation.json, control.maximum_delivery_s allows 3600 seconds from accepted dispatch. Idle time before dispatch does not count. Waiting, cancel undo and automatic return count toward the limit. The standalone robot.py limit remains 600 seconds. Check the robot and restart after a timeout.
- An ESP32 reset or lost wheel or emergency telemetry requires inspection and a new controller session. Establish the heading again before driving. See WIRING.md for ultrasonic stop and release requirements.
- The browser sends heartbeats after receiving and displaying fresh state. Loss of heartbeats holds the route after five seconds. A healthy connection can resume an active mission. Keep a manual motor disconnect accessible.
- A dry run can preview a route with a valid position. Both the dashboard and robot API refuse new motion requests when motor output is disabled.
