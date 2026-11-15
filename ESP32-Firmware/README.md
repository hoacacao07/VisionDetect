# ESP32 component firmware

Target: ESP32 DevKit V1 (esp32doit-devkit-v1). Build with PlatformIO on a laptop:

    pio run

After verifying pins, power, wheel calibration and wiring, upload with:

    pio run -t upload

This folder has no simulator or editor launch tasks. The firmware reads the
three US-100 sensors and MPU-6050, handles four optional photo interrupters,
and drives the two L298N-controlled motor sides. Local ultrasonic emergency
braking and the Pi-command watchdog remain active. Photo feedback is disabled
until the physical discs and signal voltages are calibrated. See the Pi
package's WIRING.md and hardware settings. No device was flashed by packaging.
CODE_SOURCES.md identifies the framework, register-map and hardware references.
CODE_WALKTHROUGH.md explains the full Pi/ESP32 flow; configuration paths in that
guide refer to the Pi package included alongside this firmware in the share ZIP.
