# 10 lb delivery build with 85 mm wheels

Set usb_gps.at_port in config/delivery_hardware.json to the VK-162 serial path on the Pi. Use a separate port from the ESP32. The GPS baud rate is 9600. Verify the fix in read-only mode and measure the outdoor localization error before enabling dispatch.

# Wiring and power — actual parts list

This replaces the old HC-SR04 / 2S-battery assumptions. The source of hardware
state is [config/hardware.json](config/hardware.json). These are design targets,
not a claim that the unspecified regulator boards, wiring or mechanical build
have been tested. Confirm labels and measure rails before motor tests.

## Assembly checks for the 85 mm build

- Install four individual DRV8876 channels, one per CQRobot motor. The firmware groups them into left and right pairs. Verify the input mode and brake behavior on every board before testing with a load.
- Fit four optical readers from the DKARDU kit. Confirm the disc clears the sensor and hub. Count rising edges for one full wheel turn on each channel. Do not assume the example count of 20. Check the ESP32 signal voltage before connecting.
- Check F2 battery tabs against 6.35 mm female disconnects, the Ampper switch against 3/8 inch rings, and the Nilight feed and branches against M5 and M4 rings respectively. Match each crimp to its actual wire gauge. The M4 12-10 AWG kit is not for 18 AWG wire.
- Keep the main and branch fuse fields unset until someone checks the conductors, terminations, startup current and protection ratings. Charger clips are for charging only.
- See [surveyed navigation](docs/LOCALIZATION.md) for the supervised start. The position error budget is separate from the stopping tolerance. Wheel pulses cannot detect sliding with locked wheels.

## Power architecture

The 12.8 V battery feeds two separately fused branches through a protected
main disconnect. Select DC-rated protection for the actual wiring and loads.
Keep traction power off the breadboard and use a reachable motor disconnect.
Verify that restoring motor power cannot cause an unexpected restart. Check
regulator inputs up to 14.6 V, output stability, cooling and transient margins.
Use a common signal ground. Never join the positive outputs of the regulators.

1. **Pi branch** — one Yahboom 6000400431 rated 5 V / 5 A supplies the Pi
   through its verified power interface. Power the ESP32 only by the Pi USB
   data cable. The VK-162 uses a separate USB port. Confirm no backfeed with
   either branch off. Keep the motor branch isolated during programming.
2. **Motor branch** — set and verify the ACEIRMC output at 6 V before
   connecting drivers. Use a dedicated, protected motor current path.
   Verify the board-specific SLEEP bias on the regulated logic supply.
   Never connect a 5 V signal to an ESP32 GPIO.

### Load measurements in config/hardware.json

- Record measured_total_peak_a on the **whole** 5 V output, including camera,
  full CV processing, radio, cooler, USB and driver logic. Leave margin below
  the verified 5 A board rating. Include motor startup and braking disturbances.
- The Pi 5 shares one current budget across USB ports and the cooler header.
  Enter verified_usb_fan_limit_a of 0.6 or 1.6 only after checking the actual
  negotiated supply mode. A 5 A label alone does not establish the higher mode.
  Measure combined USB and fan peak current as measured_usb_fan_peak_a.
  See [Pi 5 power limits](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#maximum-power-output)
  and [Yahboom board](https://category.yahboom.net/collections/accessory/products/power-board-pi5).
- Verify voltage, current and thermal margin on the ESP32 3.3 V supply with
  the IMU, three sonars and all four optical modules running together. Check
  actual sensor output levels and USB data stability. Leave verification
  fields false if any check is missing. If a budget fails, redesign the
  affected supply and update the profile before enabling drive.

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
| Left DRV8876 pair | 26 / 27 | IN1 / IN2 on both drivers |
| Right DRV8876 pair | 32 / 33 | IN1 / IN2 on both drivers |
| Ultrasonic triggers | 16 / 17 / 4 | Left / centre / right |
| Ultrasonic echoes | 34 / 35 / 36 | Left / centre / right |
| MPU-6050 I2C | 21 / 22 | SDA / SCL |
| USB serial | 1 / 3 | Reserved for the USB bridge; no extra wiring |

Use the regulated 6 V motor branch, one DRV8876 per CQRobot 270:1 motor.
The two drivers on each side share logic inputs only. In IN/IN PWM mode,
with the driver awake, both inputs high command active brake and both low
coast. The ESP32 IN1/IN2 signals are 3.3 V. The nominal 2 A peak limit assumes
5 V on SLEEP and the seller's documented current-sense configuration. Confirm
the assembled board's trip current and loaded temperature. The 1.1 A continuous
rating is a board limit to validate under load. Verify direction, braking, and
reset with the wheels lifted.

**Critical mode check.** Before connecting any motor, confirm PMODE is high
when each DRV8876 wakes (PWM / IN-IN mode). In PH/EN mode the same dual-high
brake command would drive forward. Confirm both-high braking on every channel
in a restrained test before setting all_four_pwm_in_in_verified and
all_four_brake_test_verified. Test the disconnect, watchdog and restart behavior.

The [CQRobot motor](https://cqrobot.com/product/CQR37D12V-L) lists 2.8 A
stall at 6 V. Verify the board-specific current limit with suitable test
equipment. Never deliberately stall the motor. Check the worst individual
motor current across all four boards under representative load, starts,
turns and braking. Record the highest sustained RMS current as
measured_max_continuous_a and worst peak as measured_max_peak_a, allowing
for measurement uncertainty. Check thermal margin over the full intended duty
cycle. The gates reject recorded values above 1.1 A continuous or 2 A peak.
These are offline records only. The ESP32 has no live current measurement.
[TI DRV8876 datasheet](https://www.ti.com/lit/ds/symlink/drv8876.pdf)

## Optical encoders

Four digital inputs are implemented: **18 front-left, 19 rear-left, 23 front-right,
39 rear-right**. GPIO39 is input-only with no internal pull-up. No active motor,
sonar or I2C pins conflict. The ISR counts one rising edge per channel A cycle with an
editable minimum interval. All pins use INPUT, so no unverified pull-up or module
supply is silently assumed.

The exact output circuit, wheel mounts and pulses per wheel revolution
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

## Hotspot and USB GPS

Use separate stable device paths for the ESP32 serial link and the VK-162.
Connect the Pi to the hotspot. Use the private connection described in
[Delivery setup](docs/DELIVERY_APP.md) when the laptop is on a different network.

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
