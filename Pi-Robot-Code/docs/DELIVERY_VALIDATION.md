# Delivery implementation validation — 13 November 2026

**Status: first end-to-end website-controlled Webots delivery passed.**
The code is saved. This report is not permission to operate an uncalibrated
robot among people.

## Website separation revision

The user clarified that the website must be its own program/package on the
laptop. Website files now live in the independent `website/` project. The Pi
serves JSON/JPEG data APIs only. Pi/ESP32 packages contain no HTML/CSS/JavaScript.
The robot API moved to 8891; the separate laptop website stays at 8890.

The separation revision passed **348 tests plus 10 subtests**. New checks cover
browser-to-website-to-robot dispatch, distinct website/robot session tokens,
camera forwarding, disconnected/restarted robot behavior, physical rejection of
test controls, and a standalone website ZIP that runs without robot dependencies.
Component packaging checks explicitly reject all website/static files on Pi.
The earlier Windows launch block was transient; an ordinary later launch worked
without changing security settings. The first actual 3D result is recorded below.

## Actual Webots website/GPS test

- Browser **Send robot** requested checkpoint H from home J (11.33 m route).
- The separate website forwarded the command to the robot API. Shared Pi logic
  and host-compiled real ESP32 firmware drove the Webots rigid-body wheels.
- Dispatch was accepted at simulated 110.48 s; the robot arrived at 213.14 s.
- Browser **Pause** at 124.18 s stopped both commanded and measured wheel sides.
  Browser **Resume** at 144.46 s restarted the same delivery.
- A second browser-requested trip in the cleaned-up scene was cancelled through
  the website. Both commanded and measured wheel speeds returned to zero.
- The Webots GPS receiver fed CGPSINFO through the actual Waveshare reader and
  GNSS/wheel/gyro localizer. Raw GPS fixes and the fused map marker updated on
  the website; simulation fixes are explicitly labelled as virtual, not USF GPS.
- Recorded samples contained zero path exits, body contacts or tip-overs.
  Maximum tilt was 0.01 degrees. The robot stopped and waited after arrival.
- Actual rendered RGB went through YOLOE; no ground-truth object identities or
  positions were supplied to the perception policy. Video was approximately
  8-17 FPS during this visible laptop run, with slower-than-wall-clock physics.

This validates one real 3D delivery and its app/GPS communication. Other routes,
crowd/failure combinations, hardware accuracy and real stopping performance still
need testing. The earlier all-stop tour below uses a simplified motion fixture.
The first scene-format error was removed, and lawn/path artwork was separated
to remove depth-buffer stripes; the physical collision floor remains flat.

## Passed

The latest full suite passed **349 tests plus 10 subtests** after the GPS-output,
launcher-reuse and scene-format/rendering fixes. Earlier check counts below are
retained to distinguish previous software-only checks from this Webots run.

- Shared delivery/route/API and existing perception/control tests: 333 tests
  plus 10 subtests passed. Nine additional native parser checks passed in an
  isolated run after updating their outdated Arduino/emergency-I/O test fixture.
  A subsequent full run encountered Windows error 4551 on those nine executables;
  the fixture now explicitly skips them when that exact OS restriction occurs.
  This is an intermittent environment limit, not an unconditional all-checks
  pass. Production ESP32 parser/firmware code was not changed to make tests pass.
- Actual ESP32 DevKit V1 target build using PlatformIO: passed, 22,356 bytes RAM
  and 306,365 bytes flash. No board was flashed and no real motors were driven.
- Host-compiled real ESP32 firmware + shared Pi policy/mission/mailbox/GNSS
  reader/localizer exercised through a **kinematic, clear-camera fixture**.
  Twelve requested trips reached H, J, A, B, C, D, E, F, G, I, K and J. This
  visits every one of the eleven checkpoints, including a return home.
- That software tour ran 1,310.16 simulated seconds. Maximum centreline error
  was about 0.19 m in this simplified fixture; arrival errors were at most
  about 0.25 m. These are software-fixture results, not real GPS accuracy.
- Pause/resume, cellular loss, stale GNSS, 3 m GNSS uncertainty, bidirectional
  Pi/ESP32 link loss/watchdog, ultrasonic emergency braking and arrival braking
  passed in the integrated software loop. Cancellation, invalid/expired
  commands, conflicting IDs, wrong-origin requests and physical API refusal of
  test controls are covered by focused tests.
- The website was inspected in the browser at its narrow layout and a laptop
  breakpoint. Map and dropdown selection, all nineteen component entries, test
  switches/restoration and no-robot preview labels were verified. The camera
  area does not show a fabricated live video in the preview.
- World generation/source parsing and full-footprint path evaluation checks
  passed. These do not replace the Webots parser, physics or rendered-CV test.
- Clean component packaging checks verify hashes, imports and help commands
  without any simulator installed. The test-control extension stays outside the
  Pi/ESP32 package. Camera ports are supplied by the session: physical 8879,
  Webots 8881 by default, avoiding a hardcoded simulated-camera address on Pi.

## Earlier launch block (resolved for this run)

Two ordinary attempts to start the installed Webots executable returned:

```text
WinError 4551: An Application Control policy has blocked this file
```

No security setting or execution restriction was bypassed. A later ordinary
launch succeeded and the website-controlled delivery described above completed.
If error 4551 returns, it is still an operating-system restriction to report;
do not replace a blocked run with fabricated success.

## Before real autonomous driving

Actual wiring, rail/load power, motor braking/torque, encoder interruption pattern,
signal voltage, camera calibration, gyro drift, surveyed route coordinates,
localization error, antenna/network performance, cooling and stability need
physical verification. Those flags remain unset. The default GPS uncertainty
does not authorize narrow-path driving; do not reduce it merely to bypass a stop.

Machine-readable traces/results are in the laptop `results/delivery_validation`
folder. They are excluded from component deployment archives. The physical build
and editable settings are explained in [DELIVERY_APP.md](DELIVERY_APP.md).
