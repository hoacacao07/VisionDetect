# Wiring and power — actual parts list

This replaces the old HC-SR04 / 2S-battery assumptions. The source of hardware
state is [config/hardware.json](config/hardware.json). These are design targets,
not a claim that the unspecified regulator boards, wiring or mechanical build
have been tested. Confirm labels and measure rails before motor tests.

## Power architecture

The supplied battery is labelled **12V, 6Ah LiFePO4**. Its maximum charged
voltage and BMS limits are not supplied. Verify them from its label/manual,
and check every regulator's input rating against the fully charged battery.

| Listed part | Intended connection | Still to verify |
| --- | --- | --- |
| Battery, main switch and fuse holder | Distribution into the regulator inputs | Battery limits, fuse rating, wire sizes and fault isolation |
| 5.1V/5A regulator | Pi power through an appropriate verified Pi 5 power interface | Loaded voltage, continuous current, ripple, connector/cable and power negotiation |
| 6V/10A regulator | Motor e-stop, then **VS** of both L298N boards | Continuous/stall current, cooling and loaded voltage |
| 5V/1A regulator | Separate **5V logic input** of both L298N boards | Board variant, total load and regulation |
| Pi USB data port | ESP32 USB power/data | Do not also feed a separate 5V rail into this USB-powered ESP32 |
| ESP32 3V3 | US-100 sensors and GY-521, subject to regulator budget | Actual total load and stable 3.3V |

Use a common ground for the regulators, Pi/USB-connected ESP32, sensors and
motor-driver logic. **Do not join separate regulators' positive outputs.**
Never connect the battery's raw positive output to the Pi, ESP32 or TT motors.
Software cannot establish a regulator's true continuous current capacity.

### L298N supply jumpers

For the common L298N module with a 5V-EN regulator jumper, the **6V VS rail is
too low to rely on its usual onboard 5V regulator**. Remove that **5V-EN**
jumper and feed its 5V logic terminal from the separate regulated 5V rail.
Confirm your board's markings/manual first. This jumper is different from the
**ENA/ENB** jumpers, which are removed for PWM control.

The IC has separate motor and logic supplies; its nominal logic supply is 5V.
[ST L298 datasheet](https://www.st.com/resource/en/datasheet/l298.pdf).
The H-bridge also drops voltage under load, so the motors get **less than 6V**
when VS is 6V. Measure loaded speed on this actual supply; do not reuse the old
7.4V motor-speed calculation. MIN_DUTY and SPEED_AT_FULL_DUTY_MPS remain
unmeasured placeholders until calibrated.

Fit the motor e-stop in the motor supply path. It should cut motor power while
the Pi/ESP32 remain powered for diagnosis. Fuse rating is intentionally unset:
select it for measured load, wiring, regulator and battery limits rather than
copying the old assumed 3A value.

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
Spacing reduces cross-talk; it does not guarantee isolation. Missing, timed-out,
stale and out-of-window readings remain unknown and request STOP.

## ESP32 pins and motor signals

The target remains the **30-pin ESP32-WROOM-32 DevKit V1**. Actual assigned pins
are in `firmware/esp32_robot/include/pins.h` and checked by tests.

| Function | GPIO | Connection |
| --- | --- | --- |
| Left PWM | 25 | L298N #1 ENA + ENB; both enable jumpers removed |
| Left direction | 26 / 27 | #1 IN1+IN3 / IN2+IN4 |
| Right PWM | 13 | L298N #2 ENA + ENB; both enable jumpers removed |
| Right direction | 32 / 33 | #2 IN1+IN3 / IN2+IN4 |
| Ultrasonic triggers | 16 / 17 / 4 | Left / centre / right |
| Ultrasonic echoes | 34 / 35 / 36 | Left / centre / right |
| MPU-6050 I2C | 21 / 22 | SDA / SCL |
| USB serial | 1 / 3 | Reserved for the USB bridge; no extra wiring |

Add the existing 10k enable-to-ground pull-downs on GPIO25 and GPIO13 so motor
enable does not float during boot. Each L298N channel drives one motor: left
front/rear on #1, right front/rear on #2. Motors on a side receive the same
signals. Verify wiring and motor direction with wheels lifted.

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
Webots enables its own assumed disc counts without changing physical settings.

Direction is inferred from drive polarity and retained while braking. A single
channel cannot independently measure backwards pushing or tyre slip. Each side
uses mean travel/speed from its two wheels; each wheel has a missing-pulse fault.
A sustained fault latches braking until reboot. The two motors on each side
still share one command. See simulation/PROTOTYPE_TESTING.md for details.

## Gyro and camera

GY-521: VCC from verified 3.3V, GND common, SDA GPIO21, SCL GPIO22. Verify the
breakout's supply/pull-ups and address; firmware defaults to 0x68. Keep the
robot still during bias calibration. Verify heading increases for a left turn.

Arducam IMX708 V3: use the appropriate Pi 5 camera cable and CAM/DISP port.
Disconnect power before handling the ribbon. Verify the actual lens variant,
crop and mounting; the 102-degree horizontal FOV is still a nominal wide-lens
assumption. Measure focal length, camera height and pitch before ground-plane
navigation. CV-only testing starts with distance off.

## LTE/GPS and fans — recorded, not integrated

The Waveshare SIM7600G-H HAT and GPS/LTE antennas are listed but no cellular/GPS
navigation adapter is enabled. Verify the precise HAT variant and its burst
power budget from its manual. **Do not assume the 5V/1A rail is adequate.**
USB modems can add several ttyUSB devices: select the ESP32's persistent
`/dev/serial/by-id/` path after inspecting its actual identifier.
[Waveshare HAT reference](https://www.waveshare.com/sim7600g-h-4g-hat-b.htm).

The two SWAFAN EX12 fans are not GPIO loads and have no software fan controller
here. Confirm their exact RGB/ARGB variant, controller and 12V/5V requirements;
do not connect an unverified battery rail or unknown lighting signal directly.
[Thermaltake reference](https://thermaltake.com/products/swafan-ex12-rgb-pc-cooling-fan-tt-premium-edition-3-pack).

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
