// ESP32 MOTOR + SENSOR CONTROLLER for the VisionDetection delivery robot.
//
// The Raspberry Pi asks for a speed per side; this board makes it happen and
// implements local stop mechanisms:
//   * motor speed with optional four-wheel optical feedback: requested speed -> PWM duty
//     through the calibrated model in robot_config.h
//   * gyro heading hold so equal left/right requests drive straight
//   * 3 x US-100 ultrasonic (trigger/echo), fired one at a time on core 0
//   * MPU-6050 gyro Z: bias calibrated at boot, integrated heading
//   * WATCHDOG: no valid command for COMMAND_TIMEOUT_MS -> brake, zero targets
//   * any malformed line -> brake immediately until the next valid command
//
// Protocol (text lines, 115200 baud):
//   Pi -> ESP32   C,<seq>,<left_mps>,<right_mps>
//   Pi -> ESP32   R,<seq> requests release after sustained clear readings.
//                 It never starts a motor. A separate new C is required.
//   ESP32 -> Pi   E,<ms>,<mask> reports the local sonar emergency bits.
//   ESP32 -> Pi   F,<ms>,<mode>,<4 pulse counts>,<4 wheel speeds>,<fault mask>
//   ESP32 -> Pi   T,<ms>,<estL_m>,<estR_m>,<rangeL_m>,<rangeC_m>,<rangeR_m>,<gyroZ_dps>,<heading_deg>
//                 Per-side travel in metres: optical pulses when calibrated,
//                 otherwise command estimates. F companion frame declares source.
//                 Missing/out-of-range/stale values are "nan", never 0.
//                 Lines starting with '#' are diagnostics.
//
// Non-blocking main loop on core 1; only the ultrasonic task (pulseIn) blocks,
// and it runs on core 0 so it cannot delay the speed loop or the watchdog.

// SOURCE / API REFERENCES (full file map and licenses: CODE_SOURCES.md):
// Local prototype integration; no third-party MPU/encoder driver is embedded.
// Arduino-ESP32 provides GPIO, LEDC, Wire and the underlying FreeRTOS APIs:
// https://github.com/espressif/arduino-esp32
// https://docs.espressif.com/projects/arduino-esp32/en/latest/api/ledc.html
// https://docs.espressif.com/projects/arduino-esp32/en/latest/api/i2c.html
// TI DRV8876 IN/IN PWM truth table: 11 brakes and 00 coasts while awake.
// https://www.ti.com/lit/ds/symlink/drv8876.pdf
// The board sets the current limit. Firmware does not measure winding current.
// MPU register meanings/scaling: TDK/InvenSense RM-MPU-6000A-00 (see source index).
// Ultrasonic pulse timing uses Arduino pulseIn(), not a third-party sonar driver:
// https://docs.arduino.cc/language-reference/en/functions/advanced-io/pulseIn/

#include <Arduino.h>
#include <Wire.h>
#include <esp_arduino_version.h>
#include <math.h>
#include "pins.h"
#include "robot_config.h"
#include "photo_feedback.h"

// The wiring and sampler below implement pulse width, not US-100 UART requests.
static_assert(ULTRASONIC_TRIGGER_ECHO_MODE, "US-100 UART mode needs a different driver");
static_assert(ULTRASONIC_SUPPLY_MV == 3300, "Verify US-100 signal levels before changing this wiring profile");

constexpr uint32_t PWM_MAX = (1u << PWM_RESOLUTION_BITS) - 1;

// ============================== PWM =========================================
// Set up directional PWM. Arduino-ESP32 2.x addresses channels and 3.x addresses pins.
static void pwmAttach(uint8_t pin, uint8_t channel) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcAttach(pin, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
#else
  ledcSetup(channel, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
  ledcAttachPin(pin, channel);
#endif
}

// Write duty (0..PWM_MAX); Arduino-ESP32 2.x addresses a channel, 3.x a pin.
static void pwmWrite(uint8_t pin, uint8_t channel, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}

// ============================== MOTORS ======================================
struct Side {
  uint8_t in1Pin, in2Pin, channel;
  bool invert;
  float target;    // Requested by the Pi (m/s, signed).
  float setpoint;  // Ramped toward target.
  float applied;   // Speed the open-loop model expects right now (0 when braking).
  float travel;    // Metres: pulse-derived when enabled, otherwise model integral.

  // Explicit constructor: Arduino-ESP32 2.x compiles as C++11, where a struct
  // with member initializers cannot be brace-initialized as an aggregate.
  Side(uint8_t in1, uint8_t in2, uint8_t ch, bool inv)
      : in1Pin(in1), in2Pin(in2), channel(ch), invert(inv), target(0),
        setpoint(0), applied(0), travel(0) {}
};

Side leftSide(PIN_LEFT_IN1, PIN_LEFT_IN2, PWM_CHANNEL_LEFT, LEFT_MOTOR_INVERT);
Side rightSide(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PWM_CHANNEL_RIGHT, RIGHT_MOTOR_INVERT);

// DRV8876 IN/IN brakes with both inputs high. Both low coasts.
void brake(Side &s) {
  pwmWrite(s.in1Pin, s.channel, PWM_MAX);
  pwmWrite(s.in2Pin, s.channel + 1, PWM_MAX);
  s.applied = 0;
}

// Open-loop: drive at `speed` m/s (signed) and return the speed the model
// expects, which is capped at what full duty can deliver.
float drive(Side &s, float speed) {
  if (fabsf(speed) < 1e-3f) {
    brake(s);
    return 0;
  }
  int8_t dir = speed > 0 ? 1 : -1;
  bool forwardPins = (dir > 0) != s.invert;
  float effort = fminf(fabsf(speed) / SPEED_AT_FULL_DUTY_MPS, 1.0f);
  float duty = MIN_DUTY + (1.0f - MIN_DUTY) * effort;
  // Clear the inactive input first, including when reversing for a pivot.
  uint32_t ticks = (uint32_t)(duty * PWM_MAX);
  if (forwardPins) {
    pwmWrite(s.in2Pin, s.channel + 1, 0);
    pwmWrite(s.in1Pin, s.channel, ticks);
  } else {
    pwmWrite(s.in1Pin, s.channel, 0);
    pwmWrite(s.in2Pin, s.channel + 1, ticks);
  }
  return dir * effort * SPEED_AT_FULL_DUTY_MPS;
}

// Clear both stored speed targets before braking, so a stale target cannot restart this side.
void stopNow(Side &s) {
  s.target = 0;
  s.setpoint = 0;
  brake(s);
}

// ======================== HALL A INPUTS ===============================
portMUX_TYPE photoMux = portMUX_INITIALIZER_UNLOCKED;
PhotoWheel photoWheels[4];
// Enable pulse-derived feedback only when the switch, optical edge count and wheel diameter are valid.
bool photoReady() {
  return PHOTO_FEEDBACK_ENABLED && PHOTO_PULSES_PER_REVOLUTION > 0 && WHEEL_DIAMETER_M > 0;
}
// Convert one optical edge to tyre travel (circumference divided by edges per turn); wheel slip remains unmeasured.
float metresPerPhotoPulse() {
  return photoReady() ? 3.14159265358979323846f * WHEEL_DIAMETER_M / PHOTO_PULSES_PER_REVOLUTION : NAN;
}
// ISR: count one wheel edge under a lock; never do serial printing or sensor reads here.
void IRAM_ATTR photoEdge(int wheel) {
  portENTER_CRITICAL_ISR(&photoMux);
  photoWheels[wheel].edge(micros(), PHOTO_MINIMUM_EDGE_INTERVAL_US);
  portEXIT_CRITICAL_ISR(&photoMux);
}
// Interrupt wrappers preserve wheel order: front-left, rear-left, front-right, rear-right.
void IRAM_ATTR photo0() { photoEdge(0); }
void IRAM_ATTR photo1() { photoEdge(1); }
void IRAM_ATTR photo2() { photoEdge(2); }
void IRAM_ATTR photo3() { photoEdge(3); }
uint8_t photoFaultMask = 0;
// At the configured window, estimate wheel speeds and latch missing-motion faults; average the two wheels for each side.
void updatePhotos(uint32_t nowMs) {
  static uint32_t previousMs = 0;
  if (!photoReady()) return;
  portENTER_CRITICAL(&photoMux);
  for (int i = 0; i < 4; ++i) {
    float applied = i < 2 ? leftSide.applied : rightSide.applied;
    if (fabsf(applied) > 0.001f) photoWheels[i].direction = applied > 0 ? 1 : -1;
  }
  if (nowMs - previousMs >= PHOTO_SPEED_WINDOW_MS) {
    float seconds = (nowMs - previousMs) / 1000.0f;
    for (int i = 0; i < 4; ++i) {
      float requested = i < 2 ? leftSide.applied : rightSide.applied;
      photoWheels[i].sample(nowMs, seconds, metresPerPhotoPulse(), requested, PHOTO_STALL_TIMEOUT_MS);
      if (photoWheels[i].stalled) photoFaultMask |= 1u << i;
    }
    previousMs = nowMs;
  }
  // Both wheels on a side share DRV8876 input signals, but each has independent feedback.
  leftSide.travel = (photoWheels[0].travel(metresPerPhotoPulse()) + photoWheels[1].travel(metresPerPhotoPulse())) / 2;
  rightSide.travel = (photoWheels[2].travel(metresPerPhotoPulse()) + photoWheels[3].travel(metresPerPhotoPulse())) / 2;
  portEXIT_CRITICAL(&photoMux);
}
// Add a bounded proportional speed correction in m/s only with calibrated, fault-free wheel feedback.
float photoCorrection(int firstWheel, const Side &side) {
  if (!photoReady() || photoFaultMask || fabsf(side.setpoint) < 0.005f) return 0;
  float measured = (photoWheels[firstWheel].speed + photoWheels[firstWheel + 1].speed) / 2;
  return constrain(PHOTO_SPEED_KP * (side.setpoint - measured), -PHOTO_MAX_CORRECTION_MPS, PHOTO_MAX_CORRECTION_MPS);
}

// correction: heading-hold adjustment in m/s added to this side's setpoint.
void updateSide(Side &s, float dt, float correction) {
  // Ramp the setpoint within acceleration/deceleration limits.
  bool speedingUp = fabsf(s.target) > fabsf(s.setpoint) && s.target * s.setpoint >= 0;
  float step = (speedingUp ? MAX_ACCEL_MPS2 : MAX_DECEL_MPS2) * dt;
  if (s.target > s.setpoint) s.setpoint = fminf(s.target, s.setpoint + step);
  else s.setpoint = fmaxf(s.target, s.setpoint - step);

  // Feedback and heading trim must respect the configured side speed cap.
  float speed = constrain(s.setpoint + correction, -MAX_SPEED_MPS, MAX_SPEED_MPS);
  // Stopping, or a correction that would reverse this side: hold with the brake.
  if (fabsf(s.setpoint) < 0.005f || speed * s.setpoint <= 0) {
    brake(s);
  } else {
    s.applied = drive(s, speed);
  }
  if (!PHOTO_FEEDBACK_ENABLED) s.travel += s.applied * dt;
}

// Hold the gyro heading captured when a straight move starts. Returns the
// correction for the LEFT side (the right side gets the negative). Heading
// grows when turning left, so drifting left speeds up the left side.
bool headingHeld = false;
float headingTargetDeg = 0;

float headingCorrection(float headingDeg, bool imuOk) {
  bool straightForward = leftSide.target > 0 && leftSide.target == rightSide.target;
  if (!straightForward || !imuOk || isnan(headingDeg) || HEADING_HOLD_MPS_PER_DEG <= 0) {
    headingHeld = false;
    return 0;
  }
  if (!headingHeld) {
    headingHeld = true;
    headingTargetDeg = headingDeg;
  }
  float error = headingDeg - headingTargetDeg;
  while (error > 180.0f) error -= 360.0f;
  while (error <= -180.0f) error += 360.0f;
  return constrain(HEADING_HOLD_MPS_PER_DEG * error, -HEADING_HOLD_MAX_MPS, HEADING_HOLD_MAX_MPS);
}

// ============================ ULTRASONIC ====================================
portMUX_TYPE rangeMux = portMUX_INITIALIZER_UNLOCKED;
float rangeMetres[3] = {NAN, NAN, NAN};
uint32_t rangeAtMs[3] = {0, 0, 0};
uint8_t ultrasonicEmergencyMask = 0;
uint32_t emergencyClearSince[3] = {0, 0, 0};

// Call under rangeMux. Sampling is distinct from echo detection: an open
// walkway may return no echo, but a stalled sensor task must inhibit motion.
// Latch gaps after startup so a late sample cannot erase the fault.
uint8_t samplingMask(uint32_t nowMs) {
  uint8_t missing = 0;
  for (int i = 0; i < 3; ++i) {
    if (!rangeAtMs[i]) {
      missing |= 1u << i;
    } else if (nowMs - rangeAtMs[i] > RANGE_REPORT_MAX_AGE_MS) {
      ultrasonicEmergencyMask |= 1u << i;
      emergencyClearSince[i] = 0;
    }
  }
  return missing | ultrasonicEmergencyMask;
}

// Read bits 0/1/2 (left/centre/right) atomically across the two ESP32 cores.
uint8_t readEmergencyMask() {
  portENTER_CRITICAL(&rangeMux);
  uint8_t mask = samplingMask(millis());
  portEXIT_CRITICAL(&rangeMux);
  return mask;
}

// One pulse-mode sample, shared unchanged by the hardware task and host HAL.
void sampleUltrasonic(int sensor) {
  uint8_t trig = PIN_US_TRIG[sensor], echo = PIN_US_ECHO[sensor];
  digitalWrite(trig, LOW);
  delayMicroseconds(4);
  digitalWrite(trig, HIGH);
  delayMicroseconds(ULTRASONIC_TRIGGER_US);
  digitalWrite(trig, LOW);
  unsigned long echoUs = pulseIn(echo, HIGH, ULTRASONIC_TIMEOUT_US);
  float metres = NAN;
  if (echoUs > 0) {
    metres = echoUs * 1e-6f * SPEED_OF_SOUND_MPS / 2.0f;
    if (metres < ULTRASONIC_MIN_M || metres > ULTRASONIC_MAX_M) metres = NAN;
  }
  portENTER_CRITICAL(&rangeMux);
  const uint32_t nowMs = millis();
  samplingMask(nowMs);  // Check for sampling gaps before updating the clock.
  rangeMetres[sensor] = metres;
  rangeAtMs[sensor] = nowMs;
  uint8_t bit = (1u << sensor);
  if (isfinite(metres) && metres <= ULTRASONIC_EMERGENCY_STOP_M) {
    ultrasonicEmergencyMask |= bit;
    emergencyClearSince[sensor] = 0;
  } else if (ultrasonicEmergencyMask & bit) {
    if (isfinite(metres) && metres >= ULTRASONIC_EMERGENCY_RELEASE_M) {
      if (!emergencyClearSince[sensor]) emergencyClearSince[sensor] = nowMs;
    } else emergencyClearSince[sensor] = 0; // No echo cannot clear a triggered emergency.
  }
  portEXIT_CRITICAL(&rangeMux);
}
// Sample one sensor per time slot on core 0; the blocking echo wait must not stall the motor/watchdog loop.
void ultrasonicTask(void *) {
  TickType_t wake = xTaskGetTickCount();
  int sensor = 0;
  for (;;) {
    sampleUltrasonic(sensor);
    sensor = (sensor + 1) % 3;
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(ULTRASONIC_PERIOD_MS));
  }
}

// Return a recent range in metres or NaN; no echo and stale data are never fabricated as a clear maximum distance.
float readRange(int i, uint32_t nowMs) {
  portENTER_CRITICAL(&rangeMux);
  float metres = rangeMetres[i];
  uint32_t at = rangeAtMs[i];
  portEXIT_CRITICAL(&rangeMux);
  if (at == 0 || nowMs - at > RANGE_REPORT_MAX_AGE_MS) return NAN;
  return metres;
}

// ============================== IMU =========================================
bool imuOk = false;
float gyroBiasDps = 0;
float gyroZDps = NAN;
float headingDeg = 0;
int imuFailures = 0;

// Write one MPU register via I2C and report acknowledgement, rather than assuming a sensor is present.
bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// Read the two gyro-Z bytes from register 0x47 as a signed 16-bit value (RM-MPU-6000A-00).
bool mpuReadGyroZRaw(int16_t &raw) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x47);  // GYRO_ZOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDRESS, 2) != 2) return false;
  raw = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

constexpr float GYRO_LSB_PER_DPS = 131.0f;  // +/-250 dps range.

// Wake/configure the gyro and measure its stationary bias; reject insufficient or noisy calibration samples.
bool imuBegin() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  if (!mpuWrite(0x6B, 0x01)) return false;  // Wake, PLL on gyro X.
  delay(50);
  if (!mpuWrite(0x1A, 0x03)) return false;  // DLPF ~44 Hz.
  if (!mpuWrite(0x1B, 0x00)) return false;  // +/-250 dps.
  delay(100);
  for (int attempt = 1; attempt <= IMU_CALIBRATION_ATTEMPTS; attempt++) {
    double sum = 0, sumSquares = 0;
    int good = 0;
    for (int i = 0; i < IMU_CALIBRATION_SAMPLES; i++) {
      int16_t raw;
      if (mpuReadGyroZRaw(raw)) {
        float dps = raw / GYRO_LSB_PER_DPS;
        sum += dps;
        sumSquares += dps * dps;
        good++;
      }
      delay(2);
    }
    if (good < IMU_CALIBRATION_SAMPLES * 9 / 10) return false;
    float mean = sum / good;
    float stdDev = sqrtf(fmaxf(0, sumSquares / good - mean * mean));
    if (stdDev <= IMU_STILL_MAX_STD_DPS) {
      gyroBiasDps = mean;
      Serial.printf("# imu calibrated bias=%.3f dps std=%.3f\n", mean, stdDev);
      return true;
    }
    Serial.printf("# imu moving during calibration (std=%.3f), retry %d\n", stdDev, attempt);
  }
  return false;
}

// Convert gyro-Z to degrees/s, subtract bias and integrate yaw. This is heading only, not roll/pitch tip detection.
void updateImu(float dt) {
  if (!imuOk) return;
  int16_t raw;
  if (!mpuReadGyroZRaw(raw)) {
    if (++imuFailures >= IMU_MAX_CONSECUTIVE_FAILURES) {
      imuOk = false;  // Lost heading requires fresh stationary calibration on reboot.
      gyroZDps = NAN;
      headingDeg = NAN;
    }
    return;
  }
  imuFailures = 0;
  float dps = raw / GYRO_LSB_PER_DPS - gyroBiasDps;
  if (IMU_Z_INVERT) dps = -dps;
  gyroZDps = dps;
  if (isnan(headingDeg)) return;  // A gap makes the heading unrecoverable until reboot.
  headingDeg += dps * dt;
  while (headingDeg > 180.0f) headingDeg -= 360.0f;
  while (headingDeg <= -180.0f) headingDeg += 360.0f;
}

// ============================ PROTOCOL ======================================
uint32_t lastValidCommandMs = 0;
bool commandValid = false;  // False at boot, after a timeout and after bad input.
char lineBuffer[MAX_LINE_LENGTH + 1];
size_t lineLength = 0;
bool lineOverflow = false;

void rejectInput() {
  // Malformed input: stop now; the next valid command resumes control.
  commandValid = false;
  stopNow(leftSide);
  stopNow(rightSide);
}

// Accept an entire finite numeric field; reject trailing garbage, NaN and infinity in motor commands.
bool parseFloat(const char *text, float &value) {
  char *end;
  value = strtof(text, &end);
  return end != text && *end == '\0' && isfinite(value);
}

// Recheck all sensor freshness/clearance locally before accepting the Pi release request; a new C command is still required.
bool approveEmergencyRelease() {
  // Every tripped sensor must have a full hold interval of positive clearance.
  // Measure from first to last clear sample, never extrapolate through silence.
  portENTER_CRITICAL(&rangeMux);
  const uint32_t nowMs = millis();
  samplingMask(nowMs);
  bool approve = ultrasonicEmergencyMask != 0;
  for (int i=0; i<3; ++i) {
    if (!rangeAtMs[i] || nowMs-rangeAtMs[i] > RANGE_REPORT_MAX_AGE_MS ||
        (isfinite(rangeMetres[i]) && rangeMetres[i] < ULTRASONIC_EMERGENCY_RELEASE_M))
      approve = false;
    if ((ultrasonicEmergencyMask & (1u << i)) &&
        (!isfinite(rangeMetres[i]) || !emergencyClearSince[i] ||
         rangeAtMs[i] - emergencyClearSince[i] < ULTRASONIC_EMERGENCY_CLEAR_MS))
      approve = false;
  }
  if (approve) ultrasonicEmergencyMask = 0;
  portEXIT_CRITICAL(&rangeMux);
  return approve;
}

// Parse one complete project-protocol command; invalid input immediately brakes both motor sides.
// The Pi sends C for wheel targets and R for an emergency release request. A release alone must never drive a motor.
void handleLine(char *line) {
  if (strncmp(line, "R,", 2) == 0) {
    char *end;
    long sequence = strtol(line+2, &end, 10);
    if (end == line+2 || *end != '\0' || sequence < 0) return rejectInput();
    commandValid = false;
    stopNow(leftSide);
    stopNow(rightSide);
    approveEmergencyRelease();
    return; // A separate new C command is still required to drive.
  }
  // Exactly four nonempty fields. strtok would discard empty fields and
  // accidentally accept malformed commands such as C,,1,0.1,0.1.
  char *fields[4] = {line, nullptr, nullptr, nullptr};
  int count = 1;
  for (char *p = line; *p; ++p) {
    if (*p == ',') {
      if (count == 4) return rejectInput();
      *p = '\0';
      fields[count++] = p + 1;
    }
  }
  for (int i = 0; i < count; ++i) if (*fields[i] == '\0') return rejectInput();
  if (count != 4 || strcmp(fields[0], "C") != 0) return rejectInput();
  char *end;
  long seq = strtol(fields[1], &end, 10);
  if (end == fields[1] || *end != '\0' || seq < 0) return rejectInput();
  float left, right;
  if (!parseFloat(fields[2], left) || !parseFloat(fields[3], right)) return rejectInput();
  if (fabsf(left) > COMMAND_SANITY_MPS || fabsf(right) > COMMAND_SANITY_MPS) return rejectInput();
  // Commands received during the local emergency cannot become a queued restart.
  if (!imuOk || readEmergencyMask()) return rejectInput();
  leftSide.target = constrain(left, -MAX_SPEED_MPS, MAX_SPEED_MPS);
  rightSide.target = constrain(right, -MAX_SPEED_MPS, MAX_SPEED_MPS);
  lastValidCommandMs = millis();
  commandValid = true;
}

// Accumulate bounded newline-delimited input without waiting for a whole line; reject overflow at its line boundary.
void readSerial() {
  // Never let a continuously busy UART starve the local watchdog.
  size_t budget = MAX_LINE_LENGTH + 2;
  while (budget-- && Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\0') {  // Reject embedded terminators instead of accepting a valid prefix.
      lineOverflow = true;
      rejectInput();
      continue;
    }
    if (c == '\n') {
      if (lineOverflow) rejectInput();
      else if (lineLength > 0) {
        lineBuffer[lineLength] = '\0';
        handleLine(lineBuffer);
      }
      lineLength = 0;
      lineOverflow = false;
    } else if (lineLength < MAX_LINE_LENGTH) {
      lineBuffer[lineLength++] = c;
    } else {
      if (!lineOverflow) rejectInput();
      lineOverflow = true;
    }
  }
}

// Append one comma-separated telemetry number; unknown measurements are spelled nan on the wire.
void appendValue(char *buffer, size_t size, float value, int decimals) {
  size_t used = strlen(buffer);
  if (isnan(value) || isinf(value)) snprintf(buffer + used, size - used, ",nan");
  else snprintf(buffer + used, size - used, ",%.*f", decimals, value);
}

// Send T measurements, E local emergency state and F wheel-feedback provenance at the configured report rate.
// Keep field order synchronized with esp32_link.py. T carries motion and ranges, F reports wheel feedback and E reports emergency bits.
void sendTelemetry(uint32_t nowMs) {
  char line[160];
  snprintf(line, sizeof(line), "T,%lu", (unsigned long)nowMs);
  appendValue(line, sizeof(line), PHOTO_FEEDBACK_ENABLED && (!photoReady() || photoFaultMask) ? NAN : leftSide.travel, 4);
  appendValue(line, sizeof(line), PHOTO_FEEDBACK_ENABLED && (!photoReady() || photoFaultMask) ? NAN : rightSide.travel, 4);
  for (int i = 0; i < 3; i++) appendValue(line, sizeof(line), readRange(i, nowMs), 3);
  appendValue(line, sizeof(line), imuOk ? gyroZDps : NAN, 2);
  appendValue(line, sizeof(line), imuOk ? headingDeg : NAN, 2);
  Serial.println(line);
  snprintf(line, sizeof(line), "E,%lu,%u", (unsigned long)nowMs, readEmergencyMask());
  Serial.println(line);
  // Versioned companion frame; existing T consumers remain compatible.
  // F,ms,mode,pulseFL,pulseRL,pulseFR,pulseRR,speedFL,speedRL,speedFR,speedRR,faultMask
  // mode: 0 command estimate; 1 optical + inferred direction; 2 uncalibrated; 3 fault.
  int mode = !PHOTO_FEEDBACK_ENABLED ? 0 : !photoReady() ? 2 : photoFaultMask ? 3 : 1;
  snprintf(line, sizeof(line), "F,%lu,%d", (unsigned long)nowMs, mode);
  // Copy counters under the ISR lock. Formatting floats with the lock held
  // could mask optical interrupts on a busy serial reporting tick.
  uint32_t counts[4];
  portENTER_CRITICAL(&photoMux);
  for (int i = 0; i < 4; ++i) counts[i] = photoWheels[i].pulses;
  portEXIT_CRITICAL(&photoMux);
  for (int i = 0; i < 4; ++i) {
    size_t used = strlen(line);
    snprintf(line + used, sizeof(line) - used, ",%lu", (unsigned long)counts[i]);
  }
  // Speeds are computed by the main loop, never mutated by an ISR.
  for (int i = 0; i < 4; ++i) appendValue(line, sizeof(line), photoReady() ? photoWheels[i].speed : NAN, 3);
  size_t used = strlen(line);
  snprintf(line + used, sizeof(line) - used, ",%u", photoFaultMask);
  Serial.println(line);
}

// ============================== MAIN ========================================
// Configure one motor side and apply the brake before sensor initialization can delay startup.
void setupSide(Side &s) {
  pinMode(s.in1Pin, OUTPUT);
  pinMode(s.in2Pin, OUTPUT);
  pwmAttach(s.in1Pin, s.channel);
  pwmAttach(s.in2Pin, s.channel + 1);
  brake(s);
}

// One-time startup: brake first, set input pins, calibrate gyro, then start the ultrasonic sampling task.
// Check include/pins.h before moving a wire. Keep motor initialization ahead of the slower gyro calibration.
void setup() {
  Serial.begin(SERIAL_BAUD);
  setupSide(leftSide);  // Motors braked before anything else.
  setupSide(rightSide);
  for (int i = 0; i < 3; i++) {
    pinMode(PIN_US_TRIG[i], OUTPUT);
    digitalWrite(PIN_US_TRIG[i], LOW);
    pinMode(PIN_US_ECHO[i], INPUT);
  }
  Serial.println("# US-100: 3.3V trigger/echo, mode jumpers REMOVED; no UART polling");
  if (photoReady()) {
    void (*handlers[4])() = {photo0, photo1, photo2, photo3};
    for (int i = 0; i < 4; ++i) {
      pinMode(PIN_PHOTO_INPUT[i], INPUT);
      attachInterrupt(digitalPinToInterrupt(PIN_PHOTO_INPUT[i]), handlers[i], RISING);
    }
    Serial.println("# four optical inputs enabled; direction is inferred, not quadrature");
  } else Serial.println("# optical feedback disabled or uncalibrated; see F telemetry mode");
  Serial.println("# esp32_robot booting; keep the robot still for gyro calibration");
  imuOk = imuBegin();
  if (!imuOk) Serial.println("# imu FAILED: gyro reported as nan, the Pi will not drive");
  xTaskCreatePinnedToCore(ultrasonicTask, "ultrasonic", 4096, nullptr, 1, nullptr, 0);
  Serial.println("# esp32_robot ready (see F frame for odometry source)");
}

// Repeatedly handle commands, enforce emergency/watchdog stops, update feedback and publish telemetry without a blocking delay.
// Keep this loop responsive. Blocking work here delays command expiry and emergency braking. Sonar sampling runs in its own task.
void loop() {
  static uint32_t lastControlMs = millis(), lastImuMs = millis(), lastTelemetryMs = 0;
  readSerial();
  uint32_t nowMs = millis();

  if (commandValid && nowMs - lastValidCommandMs >= COMMAND_TIMEOUT_MS) {
    commandValid = false;  // Watchdog: the Pi went quiet.
    stopNow(leftSide);     // Brake now, not at the next control tick.
    stopNow(rightSide);
    Serial.println("# watchdog: no command, braking");
  }
  // Motor writes stay on this core. The sensor task only raises the mask;
  // brake as soon as the main loop sees it, without waiting for Pi or 50Hz ramp.
  bool localEmergency = readEmergencyMask() != 0;
  if (localEmergency) {
    commandValid = false; // A new command is required after the interlock clears.
    stopNow(leftSide);
    stopNow(rightSide);
  }
  updatePhotos(nowMs);
  if (PHOTO_FEEDBACK_ENABLED && (!photoReady() || photoFaultMask)) rejectInput();
  if (!commandValid) {
    leftSide.target = 0;
    rightSide.target = 0;
  }
  if (nowMs - lastImuMs >= IMU_PERIOD_MS) {
    updateImu((nowMs - lastImuMs) / 1000.0f);
    lastImuMs = nowMs;
  }
  // Recheck after a potentially delayed I2C read, before writing any PWM.
  nowMs = millis();
  if (commandValid && (!imuOk || readEmergencyMask() ||
      nowMs - lastValidCommandMs >= COMMAND_TIMEOUT_MS)) rejectInput();
  if (nowMs - lastControlMs >= CONTROL_PERIOD_MS) {
    float dt = (nowMs - lastControlMs) / 1000.0f;
    lastControlMs = nowMs;
    if (!commandValid) {
      stopNow(leftSide);  // Watchdog / bad input: brake now, no ramp.
      stopNow(rightSide);
      headingCorrection(NAN, false);  // Forget the held heading.
    } else {
      float correction = headingCorrection(headingDeg, imuOk);
      updateSide(leftSide, dt, correction + photoCorrection(0, leftSide));
      updateSide(rightSide, dt, -correction + photoCorrection(2, rightSide));
    }
  }
  if (nowMs - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
    lastTelemetryMs = nowMs;
    sendTelemetry(nowMs);
  }
}
