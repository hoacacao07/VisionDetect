# Editable physical configuration

Delivery additions: `delivery_map.json` defines checkpoint IDs, connected path
polylines, assumed scale/widths and route limits. `delivery_hardware.json` defines
the Waveshare AT port, GNSS uncertainty and measured map/heading verification.
False/null defaults must be calibrated before physical driving. Test-only modem
latency/GNSS errors are in `webots_delivery.json`, excluded from Pi transfers.
See `docs/DELIVERY_APP.md` for units, component roles and the app command API.

JSON files remain strict JSON; comments here explain the fields without adding
unsupported keys to data files. Keep the original filenames and restart after
editing. Full code flow: ../docs/CODE_WALKTHROUGH.md; sources: ../docs/CODE_SOURCES.md.

| File | What it changes |
| --- | --- |
| cameras/pi-cv.json | Camera-only Pi testing; uses Picamera2, no ESP32 required; distance initially off |
| cameras/robot.json | Physical moving-robot camera and ground-plane calibration |
| settings.json | Default camera profile; the clean Pi transfer copies pi-cv here |
| robot_navigation.json | Physical serial port, sensor freshness, heartbeat rate, command ramps, corridor and optional pivots |
| hardware.json | The fixed parts list, actual measured calibration and physical readiness checks |
| object_navigation.json | Per-class monitoring windows, confidence floors, stop/slow gaps and fast-image-motion thresholds |
| outdoor_objects.json | Stable output labels, categories and class-based mobility defaults |
| detection_prompts.json | Visual aliases mapped to output labels; changing prompts requires preparing compatible model weights on the laptop |
| settings.schema.json | Field descriptions/validation for camera profiles; not a runtime program |

For camera profiles, camera chooses a driver/device/resolution. detection chooses
the prepared model path, inference image size, confidence floor and CPU threads.
distance chooses off/size/ground and its calibration. motion sets observation
history/matching and an example arrival zone. camera_health controls the
visibility heuristic. output chooses the local viewing port/logging. Requested
camera FPS is not the achieved model detection FPS.

In object_navigation, monitoring_distance_m and monitoring_half_width_m select
where detailed tracking is useful. stop_gap_m and slow_gap_m are class-specific
clearances from the robot front. Global minimums and speed-dependent braking
allowance still apply. minimum_confidence is also subject to the global detector
floor; increasing it can reduce false labels and miss real objects. motion_watch
thresholds are image fractions/second, confirmation frames, seconds of gap/hold;
they are not metric object speeds or independent stop triggers.

In robot_navigation, serial identifies the real ESP32 device/baud. sensors and
control contain freshness limits in seconds. navigation contains speed in m/s,
clearances/footprint in metres, stopping assumptions, restart hold and side-person
wait. range_policy.role=emergency_only keeps sonar as an emergency backup;
collision_monitor is the separate legacy range-navigation interpretation.
steering.enabled remains false for unverified physical pivots.

hardware.json records unknown physical values explicitly. Do not change readiness
flags merely to bypass an error: measure/verify the corresponding item. Unknown
photo disc slots leave feedback disabled. ESP32 electrical pins and constants
are in the separately built firmware's include/pins.h and robot_config.h; keep
both packages aligned after calibration. Neither editing a JSON file nor copying
this folder flashes an ESP32 or approves motor power.
