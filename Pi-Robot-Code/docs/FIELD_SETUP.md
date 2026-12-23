# Expo field setup

Use the Pi and ESP32 folders side by side while preparing the release. Keep the website on the laptop. There is no automatic drive mode. Read WIRING.md, HARDWARE_HANDOFF.md and LOCALIZATION.md before connecting motor power.

## First checks

1. Isolate motor power. Check fuse ratings, disconnect operation, 6 V output, 5 V supply, logic levels and the mode of all four DRV8876 boards with the lab. High/high must brake. [TI control tables](https://www.ti.com/lit/ds/symlink/drv8876.pdf#page=11) show why PH/EN mode is unsafe with this firmware. Confirm measured limits on every board. The firmware cannot sense winding current.
2. On the Pi use 64-bit Raspberry Pi OS and run `bash pi/setup.sh`. Use the prepared model in models/. Identify the two USB devices with `ls -l /dev/serial/by-id/` or by-path. Set usb_gps.at_port in config/delivery_hardware.json and serial.port in config/robot_navigation.json to distinct stable paths.
3. Run `.venv/bin/python track_gps.py --usb` for display-only tracking. On the laptop follow the Website-Code README for private networking, SSH and the website. Verify an actual receiver fix and loss of fix. Stop tracking before starting integrated delivery.
4. Run `bash pi/start_cv.sh` for independent vision tests. Check the laptop /cv page. Stop the camera process before starting delivery. Use the final image crop, a centered target parallel to the image plane and known optical depth for the focal estimate. Replace the uppercase quantities with measurements.

       .venv/bin/python tools/calibrate_camera.py --config config/cameras/robot.json --width 640 --distance DEPTH_M --height TARGET_HEIGHT_M --pixels TARGET_PIXELS --mount-height LENS_HEIGHT_M --tilt DOWNWARD_DEGREES

   Check distance estimates at several marks, at the image edges, on slopes and in sunlight. Recalibrate after changing the mount, focus or crop. A single camera cannot guarantee detection.
5. Measure the actual disc fit, voltage, pulse count per turn and loaded wheel diameter. Enter the results in config/hardware.json. Use photo_inferred_direction for odometry_source when enabling measured feedback. Run `python tools/sync_photo_calibration.py` in the Pi source folder with ESP32-Firmware beside it. Rebuild and flash the ESP32 after inspection and transfer the matching settings and reference header to the Pi. Keep wheels clear of the ground during initial tests.

## Measure the route

Generate an empty worksheet from the route graph in Pi-Robot-Code.

    python tools/survey_route.py survey.csv

Record every checkpoint, junction and bend. Numbered bends follow the indicated direction starting at 1. Use metres from Engineering Walk (EXPO-I, 0,0). Positive X is right and positive Y is up on the map. Use orthogonal axes with a known orientation. Measure the narrowest usable path width and the actual loaded turning radius. Use independent ground references. Phone GPS alone cannot provide the required precision. If the route changes, reassess every verification flag.

    python tools/survey_route.py survey.csv --width MINIMUM_WIDTH_M --anchor HOME_LAT HOME_LON --output config/measured.json

Omit --anchor for local surveyed odometry if no accurate geographic origin is available. The geographic overlay then stays approximate. For a surveyed anchor set localization.map_rotation_degrees to the counterclockwise angle from east to positive map X. The website uses the Pi geometry for the map, stops and active route. Independently check each segment, route width, heading, position error and turning clearance. The import never verifies safety.

## Test before public operation

Select the positioning method described in LOCALIZATION.md. Start with a short, closed route. Enter measured limits only. Leave approvals false until each check has passed.

    .venv/bin/python tools/preflight.py --map config/measured.json
    bash pi/start_delivery.sh --map config/measured.json

The second command is motor-disabled. Confirm that the map, raw USB coordinates, camera and sensor status update. Follow the supervised drive procedure in HARDWARE_HANDOFF.md using the same --map argument only after measured checks pass. Test stopping with a soft target, no echo, stale video, missing wheel pulses, hotspot loss, cancellation and a blocked path. Keep the operator at the physical disconnect. Never use people as test obstacles.

Before the Expo, demonstrate a loaded 10 lb run including the bottle, turns, actual surface transitions, braking, 30 minutes of operation and reserve. Record the actual stopping error against marks. Limit available stops to proven routes. If odometry error grows too quickly, shorten legs or add independently verified position references. Do not raise the 35 cm limit.
