// ROBOT CONSTANTS for the ESP32. Every hardware assumption lives here.
//
// Motor PWM uses the calibrated feed-forward model below. Four optional
// photo interrupters add wheel-derived travel, speed correction and stall checks.
// Physical feedback stays off until output levels and disc calibration are known.
// With feedback off, travel is explicitly a command estimate. Wheel slip and
// single-channel direction ambiguity remain even with calibrated photo inputs.
// Calibrate speed/duty/braking under actual load; the part name gives no curve.
#pragma once
#include <stdint.h>
#include "photo_calibration.h"

// The Python fake ESP32 (sim/fake_esp32.py) reads this file directly, so the
// simulation always uses these exact numbers. Keep each value a plain literal.
//
// ---- Open-loop speed model -------------------------------------------------
// Speed is modelled as 0 at MIN_DUTY and SPEED_AT_FULL_DUTY_MPS at 100 % duty,
// linear in between.
//
// Actual parts: 12V-labelled LiFePO4 battery -> regulated 6V rail -> L298N VS.
// L298N bridge losses mean the motors receive LESS than the 6V VS rail.
// Battery voltage must never be used as the motor supply/calibration value.
// The previous 2S/7.4V calculation does not apply. The values below remain
// UNMEASURED bench placeholders, not ratings inferred from the TT motor name.
// Measure duty, loaded speed and braking on this regulated supply. Record the
// completed checks in config/hardware.json before robot.py --drive is allowed.
constexpr float MIN_DUTY = 0.40f;                // MUST CALIBRATE.
constexpr float SPEED_AT_FULL_DUTY_MPS = 0.50f;  // MUST CALIBRATE.
// Flip if a side drives backwards when commanded forward.
constexpr bool LEFT_MOTOR_INVERT = false;
constexpr bool RIGHT_MOTOR_INVERT = false;

// ---- Speed limits and ramp ---------------------------------------------------
constexpr float MAX_SPEED_MPS = 0.5f;        // Any command is clamped to this.
constexpr float COMMAND_SANITY_MPS = 3.0f;   // Larger values = malformed line.
constexpr float MAX_ACCEL_MPS2 = 0.6f;       // Firmware ramp; the Pi ramps gentler.
constexpr float MAX_DECEL_MPS2 = 1.2f;

// ---- Heading hold (gyro) -----------------------------------------------------
// When photo feedback is disabled, the sides are not speed-matched, so the robot would
// curve. While both sides are asked for the same forward speed, the gyro
// heading at the start of the move is held by speeding one side up and slowing
// the other. Set HEADING_HOLD_MPS_PER_DEG to 0 to disable.
constexpr float HEADING_HOLD_MPS_PER_DEG = 0.01f;    // Correction per degree of drift.
constexpr float HEADING_HOLD_MAX_MPS = 0.05f;        // Largest per-side correction.

// ---- PWM (LEDC) -------------------------------------------------------------
constexpr uint32_t PWM_FREQUENCY_HZ = 1000;  // L298N switches slowly; keep <= ~1-2 kHz.
constexpr uint8_t PWM_RESOLUTION_BITS = 10;
constexpr uint8_t PWM_CHANNEL_LEFT = 0;      // Used on Arduino-ESP32 2.x only.
constexpr uint8_t PWM_CHANNEL_RIGHT = 1;

// ---- Ultrasonic (3 x US-100, 3.3V trigger/echo; jumper removed) ---------------------------------
// 10 us trigger pulse; echo pulse width = round-trip time. Fired one at a time
// to reduce acoustic overlap; this does not eliminate all cross-talk.
constexpr bool ULTRASONIC_TRIGGER_ECHO_MODE = true;  // US-100 jumper removed.
constexpr uint32_t ULTRASONIC_SUPPLY_MV = 3300;       // Matches WIRING.md.
constexpr uint32_t ULTRASONIC_TRIGGER_US = 10;
constexpr uint32_t ULTRASONIC_PERIOD_MS = 30;     // One sensor per slot; 90 ms per full cycle.
constexpr uint32_t ULTRASONIC_TIMEOUT_US = 25000;  // ~4.3 m round trip; no echo -> nan.
constexpr float SPEED_OF_SOUND_MPS = 343.0f;       // ~20 C air.
constexpr float ULTRASONIC_MIN_M = 0.02f;          // Below/above: reported nan.
constexpr float ULTRASONIC_MAX_M = 4.0f;
constexpr uint32_t RANGE_REPORT_MAX_AGE_MS = 150;  // Older reading -> nan.

// ---- MPU-6050 -------------------------------------------------------------
constexpr uint8_t MPU_ADDRESS = 0x68;              // 0x69 if AD0 is tied high.
constexpr uint32_t IMU_PERIOD_MS = 10;
constexpr int IMU_CALIBRATION_SAMPLES = 400;       // ~1 s; robot must be still.
constexpr float IMU_STILL_MAX_STD_DPS = 0.5f;      // Retry if noisier (robot moved).
constexpr int IMU_CALIBRATION_ATTEMPTS = 5;
constexpr int IMU_MAX_CONSECUTIVE_FAILURES = 5;    // Then report nan (Pi stops).
// Heading must INCREASE when the robot turns LEFT (seen from above), or the
// heading hold steers the wrong way. Chip upside down -> true.
constexpr bool IMU_Z_INVERT = false;

// ---- Link / safety --------------------------------------------------------
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t COMMAND_TIMEOUT_MS = 300;       // No valid C line -> brake.
constexpr uint32_t CONTROL_PERIOD_MS = 20;         // 50 Hz motor update.
constexpr uint32_t TELEMETRY_PERIOD_MS = 50;       // 20 Hz to the Pi.
constexpr size_t MAX_LINE_LENGTH = 80;

// ---- Four single-channel wheel photo interrupters --------------------------
// Physical defaults remain uncalibrated. Build overrides below are used ONLY by
// the Webots host build; never copy simulated slot counts into physical calibration.
#ifndef VISION_PHOTO_FEEDBACK_ENABLED
#define VISION_PHOTO_FEEDBACK_ENABLED 0
#endif
#ifndef VISION_PHOTO_PULSES_PER_REVOLUTION
#define VISION_PHOTO_PULSES_PER_REVOLUTION 0
#endif
#ifndef VISION_WHEEL_DIAMETER_M
#define VISION_WHEEL_DIAMETER_M 0.065f
#endif
// Non-literal macro-backed constants are intentionally not parsed by Python's
// legacy load_firmware_constants; the host build reads these same definitions.
static constexpr bool PHOTO_FEEDBACK_ENABLED = VISION_PHOTO_FEEDBACK_ENABLED;
static constexpr float PHOTO_PULSES_PER_REVOLUTION = VISION_PHOTO_PULSES_PER_REVOLUTION;
static constexpr float WHEEL_DIAMETER_M = VISION_WHEEL_DIAMETER_M;
constexpr uint32_t PHOTO_MINIMUM_EDGE_INTERVAL_US = 100;
constexpr uint32_t PHOTO_SPEED_WINDOW_MS = 400;
constexpr uint32_t PHOTO_STALL_TIMEOUT_MS = 2000;
constexpr float PHOTO_SPEED_KP = 0.30f;          // Bench tune after slot calibration.
constexpr float PHOTO_MAX_CORRECTION_MPS = 0.08f;

// Local emergency interlock: independent of Pi/serial/navigation timing.
constexpr float ULTRASONIC_EMERGENCY_STOP_M = 0.30f;
constexpr float ULTRASONIC_EMERGENCY_RELEASE_M = 0.45f;
constexpr uint32_t ULTRASONIC_EMERGENCY_CLEAR_MS = 500;
