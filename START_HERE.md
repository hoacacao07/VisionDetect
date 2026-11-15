# VisionDetect: Raspberry Pi + ESP32 source code

Extract this archive once. Both components are included:

- Pi-Robot-Code/: real camera/CV/navigation Python, model, settings and Pi setup.
- ESP32-Firmware/: C++ source and PlatformIO files to compile/upload from a laptop.

Start with Pi-Robot-Code/README.md and ESP32-Firmware/README.md.
The Pi does not run VS Code. The ESP32 does not run Python; it receives compiled
firmware. Copying source files does not activate motors or flash either device.

For understanding/editing the code:

- Pi-Robot-Code/docs/CODE_WALKTHROUGH.md: flow, units, serial messages, future work.
- Pi-Robot-Code/docs/HARDWARE_HANDOFF.md: all listed parts, setup order and calibration.
- Pi-Robot-Code/config/README.md: editable physical settings and their meaning.
- Pi-Robot-Code/docs/CODE_SOURCES.md: file-by-file upstream/API/hardware references.
- Pi-Robot-Code/docs/SOURCE_CREDITS.md: pretrained model and dependency credits.
- LICENSE: existing project license; dependencies keep their own notices.

CV-only Pi testing needs the Pi/camera, not assembled wheels or an ESP32.
Follow the Pi README for installation and viewing through a laptop SSH tunnel.
Physical calibration/readiness is still required before driving. The shared
robot command API, route missions and Waveshare GNSS adapter are included; follow
Pi-Robot-Code/docs/DELIVERY_APP.md before using delivery_robot.py. Simulator
assets, fake devices, Windows environments,
private laptop settings, editor launch controls and test logs are excluded.

SHARE_MANIFEST.json records included file hashes. Transfer manifests inside each
component identify the saved source files used to prepare this snapshot.
