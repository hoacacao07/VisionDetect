# Robot code and separate laptop website

The website is an independent Website-Code project. It is not installed or
hosted on the Pi. The component ZIP contains no HTML, CSS or JavaScript.

| Package | Runs on | Owns |
|---|---|---|
| Pi-Robot-Code | Raspberry Pi 5 | Camera/CV, GPS/wheel/gyro localization, checkpoint routing, safety decisions, robot command/status and camera-data APIs |
| ESP32-Firmware | ESP32 DevKit V1 | US-100 readings, MPU gyro, optical encoder pulses, motor PWM/direction, emergency braking and watchdog |
| Website-Code | Laptop | Map, delivery controls, camera presentation and a small bridge to the robot's data APIs |

The robot makes every navigation decision. The website sends checkpoint IDs
and pause/resume/cancel requests; it has no raw wheel-speed control endpoint.
No website failure can disable the ESP32's local emergency stop/watchdog.
Closing the browser stops its heartbeat and safely holds the active mission.
Root `app.py` is the older CV-only Python entry point, not website code.

## Start the website

Extract Website-Code separately on the laptop. Install Python 3, then run
`python server.py` from that folder or use **Start Website.cmd**. No pip packages,
CV model or JavaScript build tools are needed. Edit `website.json` for its ports.

Open **http://127.0.0.1:8890**. The detailed camera page is **/cv** on that website.
`python server.py --preview` shows a labelled preview without a connected robot.

## Physical Pi connection

Read [field setup](FIELD_SETUP.md) and [positioning](LOCALIZATION.md) first.
The precision GPS mode and supervised wheel/gyro mode have separate requirements.
The website can reconnect through connect_pi.py after private SSH access is established.


1. Assemble using WIRING.md and the fixed parts list; verify supplies and logic
   levels, with wheels raised initially. Existing drive-readiness flags stay
   false until measured tests pass.
2. Install Pi dependencies using `pi/setup.sh`. Connect the Pi to the phone hotspot and verify private access from the laptop.
3. Set the ESP32 serial port in robot_navigation.json and the VK-162 USB GPS port
   in delivery_hardware.json. Use distinct stable device IDs.
4. Measure camera height/tilt/FOV, gyro starting heading/drift, wheel travel,
   optical encoder edges and signal voltages, sonar mounts, braking, torque, stability and turn clearance.
5. Survey the route origin/scale/rotation and measure localization error against
   actual path clearance. The image is not a source of precise GPS coordinates.
6. Start `python delivery_robot.py` on the Pi first: motors remain at zero.
   `--drive` still requires all physical and delivery calibration checks.
   This starts data APIs only, never the website or a browser.
7. From a laptop terminal, connect using an authenticated tunnel:

```text
ssh -L 8891:127.0.0.1:8891 -L 8879:127.0.0.1:8879 delibot@PI_ADDRESS
```

Run Website-Code on the laptop and open 8890. The Pi's command/status API uses
**8891**; its camera JSON/JPEG API uses **8879**. Neither serves web pages.
The laptop website proxies camera data, so all browser pages remain on 8890.
Change forwards consistently if robot ports change. For CV-only Pi testing,
start the existing Pi CV program, forward 8879 and open the laptop website's /cv.

The APIs bind to loopback. When the Pi uses the phone hotspot and the laptop
uses another network, establish private reachability before opening the SSH forwards.

## Map and USB GPS settings

**config/expo_delivery_map.json** is the default route template. It includes
ten Expo checkpoints, including Engineering Walk as the starting point, and
the walkway connectors shown on the website. It has approximate scale, path
width and geometry. The GPS anchor is unset. Survey the route and verify
clearance and localization accuracy before enabling drive.

**config/delivery_map.json** remains available as the previous draft graph.
Use **bash pi/start_delivery.sh --map config/delivery_map.json** to select it
for an existing installation. The bundled Expo website dispatches to the
new Expo graph. The Pi owns the graph it uses to plan and drive a route.

The VK-162 supplies NMEA GPS fixes and the phone hotspot provides network access.
The ESP32 controls four DRV8876 drivers in IN/IN mode and reads the local sensors.
See [wiring](../WIRING.md) and [hardware setup](HARDWARE_HANDOFF.md).
The physical Expo profile uses a 0.12 m estimated arrival tolerance and retains
a 0.35 m localization uncertainty limit. Measure actual stopping error on the route.

Route speeds and tolerances live in the route map. The planner estimates
travel time using distance, heading, and turning before dispatching. Obstacles
and loss of localization still take priority over the plan. Edit safety
settings in **config/robot_navigation.json** and modem/verification settings in
**config/delivery_hardware.json**. Keep physical readiness flags false until
the relevant measurements pass.

## Cancel and redirect a delivery

**Cancel delivery** holds the robot and turns into **Resume delivery** with a
10-second countdown. Click it before time expires to continue the original
order. Otherwise, it routes from its current position to the nearest checkpoint
by approved path distance. Once time expires, a new
checkpoint request can supersede the return. Any movement still requires a
fresh position and app link.

## Command contract and sources

The website uses a browser-session token separate from the Pi token. Its laptop
bridge retains the Pi token privately and forwards an intentional command once.
The Pi accepts versioned dispatch/pause/resume/cancel/undo_cancel/heartbeat messages with a
unique request_id and fresh sent_at_unix_ms aligned to Pi server time. Queue TTL
is 3 s, heartbeat timeout 5 s; queues are bounded, conflicting IDs rejected and
receipts distinguish queued/accepted/rejected. No old motion request is silently
replayed after disconnect/restart. State includes pose uncertainty, route,
mission, wheel estimates, safety and snapshot age.

The Expo route uses OpenStreetMap footways and user-supplied route and checkpoint
annotations. See [OpenStreetMap contributors](https://www.openstreetmap.org/copyright)
and [project source credits](SOURCE_CREDITS.md) for data and YOLOE provenance.
Website-Code has its own CREDITS.md and LICENSE.

- https://www.waveshare.com/wiki/SIM7600G-H_4G_HAT
- https://pyserial.readthedocs.io/en/latest/pyserial_api.html
- https://docs.python.org/3/library/http.server.html
- https://docs.python.org/3/library/urllib.request.html

## Delivery limits and recovery

- Synchronize the Pi clock before starting GNSS. Live modem times must advance and match UTC within the configured fix age (2.5 seconds by default, with 0.5 seconds of future clock tolerance). Missing fixes and large jumps stop navigation. Check alignment and actual GPS uncertainty if the robot holds position.
- A route must stay near its active segment. A position on another path cannot authorize a shortcut. Keep the operator with the robot.
- In config/robot_navigation.json, control.maximum_delivery_s allows 3600 seconds from accepted dispatch. Idle time before dispatch does not count. Waiting, cancel undo and automatic return count toward the limit. The standalone robot.py limit remains 600 seconds. Check the robot and restart after a timeout.
- An ESP32 reset or lost wheel or emergency telemetry requires inspection and a new controller session. Establish the heading again before driving. See WIRING.md for ultrasonic stop and release requirements.
- The browser sends heartbeats after receiving and displaying fresh state. Loss of heartbeats holds the route after five seconds. A healthy connection can resume an active mission. Keep a manual motor disconnect accessible.
- A dry run can preview a route with a valid position. Both the dashboard and robot API refuse new motion requests when motor output is disabled.

## Following long sidewalk segments

The follower aims up to 0.75 m ahead along the current leg and stops its
lookahead at each corner. In config/expo_delivery_map.json, tracking_lookahead_m
sets this distance. The Expo profile requests a counter-rotating pivot above
12 degrees of heading error, then resumes forward steering below about 4 degrees.
These are initial tuning values. Check loaded turns and stopping distance in a
controlled area. The 0.5 m cross-track stop and localization checks still apply.
If stopped outside the corridor, inspect the position and arrange supervised
recovery. Autonomous return requires a valid position inside the route.
