# SASE autonomous delivery robot

This repository contains the Raspberry Pi 5 vision and navigation software and the ESP32 motor and sensor firmware. The website runs separately on the laptop from Delivery_Bot.

The 10 lb design uses four CQRobot CQR37D12V-L 270:1 motors at 6 V, four DRV8876 drivers in IN/IN mode and 85 mm wheels. Each driver controls one motor. A VK-162 USB receiver supplies approximate GPS coordinates.

## First setup

1. From the repository root, run `python3 install_model.py` (Windows `py -3 install_model.py`). This verifies the included detector against MODEL_MANIFEST.json. No separate download is required.
2. Read the [wiring guide](Pi-Robot-Code/WIRING.md) and [field checks](Pi-Robot-Code/docs/FIELD_SETUP.md). Keep motor power disconnected during initial setup.
3. Copy the entire [Pi-Robot-Code](Pi-Robot-Code/README.md) directory including models to 64-bit Raspberry Pi OS. Inside it run `bash pi/setup.sh`, then `bash pi/test_camera.sh --seconds 60`. Run `bash pi/start_cv.sh` for vision alone.
4. Build [ESP32-Firmware](ESP32-Firmware/README.md) with PlatformIO on the laptop. Follow the [hardware handoff](Pi-Robot-Code/docs/HARDWARE_HANDOFF.md) to calibrate the encoders and synchronize both header copies before flashing.
5. Configure separate serial devices for the ESP32 and GPS. Set `serial.port` in config/robot_navigation.json and `usb_gps.at_port` in config/delivery_hardware.json inside Pi-Robot-Code. For GPS display alone run `.venv/bin/python track_gps.py --usb` on the Pi.
6. Stop standalone camera and tracking processes before starting the integrated dry run with `bash pi/start_delivery.sh`. Follow the Delivery_Bot website instructions for private networking and SSH forwarding. Keep control ports off the public internet.

## Before driving

Motor output is locked by default. Complete the [positioning checks](Pi-Robot-Code/docs/LOCALIZATION.md) and [delivery setup](Pi-Robot-Code/docs/DELIVERY_APP.md). Surveyed navigation requires a confirmed starting position, measured wheel and gyro drift, and a fresh GPS fix. Do not reduce reported GPS uncertainty to bypass the 0.35 m limit.

See [source credits](Pi-Robot-Code/docs/SOURCE_CREDITS.md) and the [model notes](Pi-Robot-Code/models/README.md).
