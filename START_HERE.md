# SASE Autonomous Bot robot deployment

Extract the ZIP once. Use Pi-Robot-Code on the Raspberry Pi 5. It includes
the camera/CV Python code, detector weights, VK-162 GPS, and delivery API.
Start with Pi-Robot-Code/README.md and docs/DELIVERY_APP.md.

Use ESP32-Firmware from your laptop to build and flash the ESP32 using
PlatformIO. Start with ESP32-Firmware/README.md. The firmware targets the
DRV8876 IN/IN braking profile for the 10 lb robot with 85 mm wheels.

The separate website ZIP runs on the laptop. This ZIP contains no Webots
simulation. Complete the physical calibration and safety checks before
enabling drive. SHARE_MANIFEST.json lists the file hashes.

Read Pi-Robot-Code/docs/FIELD_SETUP.md and LOCALIZATION.md before assembly. No physical measurements have been supplied.

## Current cumulative release

Use the 85 mm build notes in Pi-Robot-Code/WIRING.md and docs/LOCALIZATION.md inside Pi-Robot-Code. Keep motion disabled until the real build is calibrated. Encoder counts and fuse ratings are not preset.
