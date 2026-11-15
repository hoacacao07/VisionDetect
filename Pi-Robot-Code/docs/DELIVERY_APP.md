# Robot code and separate laptop website

The website is an independent project in `website/`. It is not installed or
hosted on the Pi. The component ZIP contains no HTML, CSS or JavaScript.

| Package | Runs on | Owns |
|---|---|---|
| Pi-Robot-Code | Raspberry Pi 5 | Camera/CV, GPS/wheel/gyro localization, checkpoint routing, safety decisions, robot command/status and camera-data APIs |
| ESP32-Firmware | ESP32 DevKit V1 | US-100 readings, MPU gyro, photo pulses, motor PWM/direction, emergency braking and watchdog |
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
`python server.py --preview --test-controls` shows a labelled preview with no
connected robot and no fabricated motion/video. Test switches are available only
for preview or a simulation connection explicitly started with `--test-controls`.
Physical robot APIs reject test actions.

## Physical Pi connection

1. Assemble using WIRING.md and the fixed parts list; verify supplies and logic
   levels, with wheels raised initially. Existing drive-readiness flags stay
   false until measured tests pass.
2. Install Pi dependencies using `pi/setup.sh`. Configure the Waveshare's LTE
   SIM/APN/network connection in Raspberry Pi OS using your carrier details.
3. Set different ESP32 and Waveshare AT USB ports in robot_navigation.json and
   delivery_hardware.json. Prefer stable device IDs rather than guessed numbers.
4. Measure camera height/tilt/FOV, gyro starting heading/drift, wheel travel,
   photo slots/voltages, sonar mounts, braking, torque, stability and turn clearance.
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

The APIs bind to loopback. LTE may require a private VPN/remote-access arrangement
because of carrier inbound restrictions. Public hosting, carrier credentials,
multi-user accounts and a real carrier connection are not silently configured.

## Webots test

Use **Start Delivery App Simulation.cmd** externally from the robot test folder.
Webots runs robot logic/data APIs; after it launches, the external laptop helper
starts the website as a different process. The simulated robot API is 8891 and
its camera API is 8881. The website remains 8890. You can also start the website
manually with `python server.py --test-controls` from its own folder.

VS Code is an editor only. Component code never imports/starts Website-Code.
The campus scene does not reset a delivery every 30 seconds. Select a stop,
dispatch, pause/resume/cancel and wait for arrival. The robot waits afterward.
Vending, payments, dispensing and idle autonomous roaming remain future work.

Earlier Windows Application Control errors (4551) were followed by a successful
ordinary launch, with no security changes. One website-controlled delivery to H,
including pause/resume and Waveshare-adapter GPS tracking, has now completed.
See DELIVERY_VALIDATION.md for its scope and remaining checks.

## Map, Waveshare and settings

delivery_map.json traces the user's red routes and eleven cyan marks. A-K are
stops; L/M are internal junctions. Names, home J, 0.1 m/pixel, 2.4 m path widths
and a short lower-west route gap are editable assumptions. There is no invented
G-H shortcut. gps_anchor remains null until an actual survey.

The website's preview-map.json is a drawing fallback only. The robot owns the
authoritative graph, route planner and position estimate. Website-Code contains
no localization, CV, serial, GPIO or motor implementation.

The Waveshare SIM7600G-H HAT supplies AT+CGPSINFO fixes and OS-managed LTE IP.
The ESP32 remains the independent motor/sensor controller. Simulated and physical
code share the AT reader, GNSS/wheel/gyro localizer, mission, policy and firmware;
test adapters substitute inputs/physics/transport, not navigation algorithms.

The 0.10 m virtual GNSS fixture is optimistic for software testing, not a device
accuracy claim. The 3 m uncertainty test stops narrow-path travel. The physical
default is a 3 m assumption with verification flags false. Decimal GPS digits
do not prove accuracy; gyro heading is relative, not absolute north. If measured
localization does not fit the path margin, driving remains blocked. Do not shrink
an uncertainty value simply to bypass a refusal.

Route speeds/tolerances are in delivery_map.json. Obstacle clearances, ramps and
the 600 s session limit remain in robot_navigation.json. delivery_hardware.json
contains robot_api_port, modem settings and measured map/heading verification.
Test-only GNSS/network assumptions are in webots_delivery.json, excluded from
component transfers. ESP32 emergency constants retain their firmware header.

## All fixed components

All 19 types/quantities are listed in config/hardware.json and the website's
coverage panel. The Pi/ESP32 software runs in the test harness; TT motors,
wheels/L298N outputs, three US-100 sensors, MPU-6050, four photo pulse streams
and IMX708 RGB optics have editable mechanical/input assumptions. Physical photo
feedback remains disabled until actual discs/slots/voltages are measured; the
test assumes 20 slots/revolution.

The SEMENERG 12V 6Ah battery, three regulators, two SWAFAN EX12 fans, switch and
fuse holder assume correct wiring/power. Supply interruption is a fixture, not
an electrical discharge/BMS/current/thermal simulation. No fan PWM/tach interface
was specified, so none was invented. GPS/LTE antennas have fix/link-loss fixtures,
not RF/satellite emulation. Physical power, braking, cooling and stability still
require verification.

## Command contract and sources

The website uses a browser-session token separate from the Pi token. Its laptop
bridge retains the Pi token privately and forwards an intentional command once.
The Pi accepts versioned dispatch/pause/resume/cancel/heartbeat messages with a
unique request_id and fresh sent_at_unix_ms aligned to Pi server time. Queue TTL
is 3 s, heartbeat timeout 5 s; queues are bounded, conflicting IDs rejected and
receipts distinguish queued/accepted/rejected. No old motion request is silently
replayed after disconnect/restart. State includes pose uncertainty, route,
mission, wheel estimates, safety and snapshot age.

Map/website/integration are project-authored, based on the user-provided Google
Maps planning image. No new detector was trained. Existing YOLOE/Ultralytics,
camera/library and Cyberbotics asset credits remain in SOURCE_CREDITS.md and
simulation/README.md. Website-Code has its own CREDITS.md and LICENSE.

- https://www.waveshare.com/wiki/SIM7600G-H_4G_HAT
- https://pyserial.readthedocs.io/en/latest/pyserial_api.html
- https://docs.python.org/3/library/http.server.html
- https://docs.python.org/3/library/urllib.request.html
