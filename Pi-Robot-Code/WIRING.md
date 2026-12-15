# Wiring and power — actual parts list

This replaces the old HC-SR04 / 2S-battery assumptions. The source of hardware
state is [config/hardware.json](config/hardware.json). These are design targets,
not a claim that the unspecified regulator boards, wiring or mechanical build
have been tested. Confirm labels and measure rails before motor tests.

## Power architecture

Use the fused and switched battery with separately regulated Pi, motor and accessory branches.
Check input range through full charge, loaded output voltage, current, wiring, fuse protection and cooling before connecting electronics.
Provide a reachable hardware motor disconnect. Keep high current off the breadboard.
Use a common signal ground. Verify the Pi and modem cannot backfeed each other over USB or the header.

## US-100 ultrasonic sensors: selected mode

The implemented driver is **trigger/echo, jumper REMOVED**, powered at **3.3V**.
US-100 supports this pulse mode and 3V operation; fitted-jumper UART operation
is a different interface and is not implemented here.
[US-100 supplier reference](https://www.adafruit.com/product/4019).

| Sensor | VCC | Trig/TX used as Trig | Echo/RX used as Echo | GND |
| --- | --- | --- | --- | --- |
| Left | 3V3 | GPIO16 | GPIO34 | Common |
| Centre | 3V3 | GPIO17 | GPIO35 | Common |
| Right | 3V3 | GPIO4 | GPIO36 / VP | Common |

At this supply voltage, use a verified 3.3V Echo signal directly. **Do not leave
the old HC-SR04 1k/2k divider in this 3.3V path**: it can lower the high level
too far. If changing to a 5V-powered sensor arrangement, verify its actual
output voltage and level shifting before connecting an ESP32 input.

The driver sends a 10 microsecond trigger, samples one sensor per 30ms slot
(90ms per sensor) and times out after 25ms. The configured operating window
remains conservatively 0.02–4m, not a new claim about maximum sensor accuracy.
Spacing reduces cross-talk but cannot guarantee isolation. In emergency-only mode,
an open path may give no echo. A reading at or below 0.30 m latches a stop.
A sampling gap over 150 ms also latches a stop. A triggered channel must report
at least 0.45 m for 500 ms continuously. A missing echo resets that interval.
The Pi must request release and issue a new drive command. If the stop persists,
keep motor power isolated and inspect the path and sensors before resuming.

## ESP32 pins and motor signals

The target remains the **30-pin ESP32-WROOM-32 DevKit V1**. Actual assigned pins
are in `firmware/esp32_robot/include/pins.h` and checked by tests.

| Function | GPIO | Connection |
| --- | --- | --- |
| Left MDD3A | 26 / 27 | M1A + M2A inputs / M1B + M2B inputs |
| Right MDD3A | 32 / 33 | M1A + M2A inputs / M1B + M2B inputs |
| Ultrasonic triggers | 16 / 17 / 4 | Left / centre / right |
| Ultrasonic echoes | 34 / 35 / 36 | Left / centre / right |
| MPU-6050 I2C | 21 / 22 | SDA / SCL |
| USB serial | 1 / 3 | Reserved for the USB bridge; no extra wiring |

Use the regulated 6 V motor branch. Each board drives two FIT0489-B motors.
Only the logic inputs share signals. Never join motor outputs. Use one motor per output channel.
Use a 10 kΩ pull-down on each control signal during reset. GPIO25 and GPIO13 are unused.
Both inputs low request braking. Verify direction, braking and reset behavior with wheels lifted.
[Cytron MDD3A input table](https://cdn.robotshop.com/media/c/cyt/rb-cyt-260/pdf/cytron-3a-4-16v-dual-channel-dc-motor-driver-datasheet.pdf#page=4)

## Photo interrupters — implemented, physical calibration pending

Four digital inputs are implemented: **18 front-left, 19 rear-left, 23 front-right,
39 rear-right**. GPIO39 is input-only with no internal pull-up. No active motor,
sonar or I2C pins conflict. The ISR counts one rising edge per disc slot with an
editable minimum interval. All pins use INPUT, so no unverified pull-up or module
supply is silently assumed.

The exact output circuit, wheel discs/mounts and pulses per wheel revolution
remain unknown. Verify output levels before connecting GPIO. Physical feedback
stays disabled until config/hardware.json has actual pulse calibration and
verified levels. Then run tools/sync_photo_calibration.py and rebuild firmware.
Run the sync tool from the complete robot checkout before copying files to the Pi.

Direction is inferred from drive polarity and retained while braking. A single
channel cannot independently measure backwards pushing or tyre slip. Each side
uses mean travel/speed from its two wheels; each wheel has a missing-pulse fault.
A sustained fault latches braking until reboot. The two motors on each side
still share one command.

## Gyro and camera

GY-521: VCC from verified 3.3V, GND common, SDA GPIO21, SCL GPIO22. Verify the
breakout's supply/pull-ups and address; firmware defaults to 0x68. Keep the
robot still during bias calibration. Verify heading increases for a left turn.

Arducam IMX708 V3: use the appropriate Pi 5 camera cable and CAM/DISP port.
Disconnect power before handling the ribbon. Verify the actual lens variant,
crop and mounting; the 102-degree horizontal FOV is still a nominal wide-lens
assumption. Measure focal length, camera height and pitch before ground-plane
navigation. CV-only testing starts with distance off.

## LTE and GNSS

Use separate persistent device paths for ESP32 serial and the modem AT port.
See [Waveshare SIM7600G-H](https://www.waveshare.com/wiki/SIM7600G-H_4G_HAT).
Check burst power and clearance above the Pi Active Cooler. Configure LTE in Raspberry Pi OS.

## Bring-up order

1. Verify the power design with motors disconnected; record real checks in
   `config/hardware.json`. The verification flags do not perform measurements.
2. Test camera/CV independently using `config/cameras/pi-cv.json`.
3. Flash and read ESP32 telemetry with no motor commands. Check US-100 mode,
   sensor responses, gyro sign and missing-input behavior.
4. Use explicit `--drive` bench commands only with a controlled physical test
   setup; measure motor behaviour on the regulated 6V rail.
5. Calibrate the mounted camera and motor model, then bench-test the watchdog,
   braking and real clearance before enabling the physical robot runtime.

Simulation tests do not verify actual wiring, power delivery or stopping distance.
