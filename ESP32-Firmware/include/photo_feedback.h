// Four SINGLE-CHANNEL photo interrupters. One rising edge = one disc slot.
// No extra encoder hardware is assumed. Direction is inferred from motor drive;
// external pushing/reversal and tyre slip cannot be measured by this arrangement.
// GPIO interrupt API: https://docs.espressif.com/projects/arduino-esp32/en/latest/api/gpio.html
// Counter/window/stall logic is local project integration; no encoder library.
#pragma once
#include <stdint.h>
#include <math.h>

struct PhotoWheel {
  uint32_t pulses = 0, lastEdgeUs = 0, previousPulses = 0;
  int32_t signedPulses = 0;
  int8_t direction = 1;  // Retained during braking to count coast-down pulses.
  float speed = 0;
  uint32_t motionStartedMs = 0, lastMotionPulseMs = 0;
  bool stalled = false;

  // Called inside the firmware's ISR critical section (or host HAL equivalent).
  void edge(uint32_t nowUs, uint32_t minimumIntervalUs) {
    if (pulses && uint32_t(nowUs - lastEdgeUs) < minimumIntervalUs) return;
    lastEdgeUs = nowUs;
    ++pulses;
    signedPulses += direction;
  }

  // Signed distance in metres; direction comes from the commanded motor side.
  float travel(float metresPerPulse) const { return signedPulses * metresPerPulse; }

  // Windowed feedback avoids interpreting every pulse-free 20ms tick as a stall.
  // A fault latches until reboot; silently reverting to command odometry would
  // hide a disconnected sensor or a jammed wheel.
  void sample(uint32_t nowMs, float seconds, float metresPerPulse,
              float requested, uint32_t stallMs) {
    uint32_t delta = pulses - previousPulses;
    previousPulses = pulses;
    speed = seconds > 0 ? direction * delta * metresPerPulse / seconds : NAN;
    if (fabsf(requested) < 0.04f) {
      motionStartedMs = 0;
      lastMotionPulseMs = nowMs;
    } else {
      if (!motionStartedMs) motionStartedMs = nowMs;
      if (delta) lastMotionPulseMs = nowMs;
      if (uint32_t(nowMs - motionStartedMs) >= stallMs &&
          uint32_t(nowMs - lastMotionPulseMs) >= stallMs) stalled = true;
    }
  }
};
