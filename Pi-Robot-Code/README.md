**The detector weights are included. Start with [field setup](docs/FIELD_SETUP.md) and [positioning](docs/LOCALIZATION.md).**

# Raspberry Pi component code

This is the Pi deployment package. It contains real camera/CV/navigation code,
physical hardware settings and read-only JSON/JPEG camera output. No website files are included. No Webots, virtual sensors,
simulation worlds, editor run tasks or Windows environment is included.
The separate ESP32-Firmware package is compiled and uploaded to the ESP32 from
the laptop; copying Python files to the ESP32 does not install firmware.

First copy/extract this directory onto 64-bit Raspberry Pi OS. On the Pi run:

    bash pi/setup.sh
    bash pi/test_camera.sh --seconds 60
    # Stop the camera test before starting CV:
    bash pi/start_cv.sh

View on a laptop through an SSH tunnel, using the actual Pi login/address:

    ssh -L 8891:127.0.0.1:8891 -L 8879:127.0.0.1:8879 USER@PI_ADDRESS

Run Website-Code/server.py separately on the laptop, then open
http://127.0.0.1:8890 (or /cv for CV-only viewing). The Pi sends data;
the laptop hosts the website. No camera, motor or automatic startup service is
enabled merely by copying files. Source/model credits: docs/SOURCE_CREDITS.md.
Read docs/CODE_WALKTHROUGH.md for the code flow, units and editing map.
docs/CODE_SOURCES.md maps every module to its source/API/hardware references.

CV-only operation needs no ESP32. Distance is off until calibrated. Robot
integration uses robot.py, config/cameras/robot.json and config/hardware.json.
Read WIRING.md first. Physical drive readiness and calibration remain unset;
the default robot command is a dry run, with motors held at zero. The ESP32
retains local ultrasonic braking and a command-loss watchdog. The new
delivery_robot.py adds the robot API, checkpoint routing and USB GPS.
The default Expo map is config/expo_delivery_map.json. See docs/DELIVERY_APP.md
for map, heading, and localization calibration and selection of the modem port.
Optical encoder feedback stays disabled until measured.
Start the integrated dry run with bash pi/start_delivery.sh. Read
docs/HARDWARE_HANDOFF.md for every fixed component and the arrival/setup order.

firmware/esp32_robot/include contains reference headers needed to compare Pi
limits with the actual ESP32 constants. They are not a second controller.
TRANSFER_MANIFEST.json identifies the original files and their SHA-256 hashes.
Edit the laptop component source in VS Code and rebuild a transfer after edits.
