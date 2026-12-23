// Four single-channel encoder inputs. Count one rising edge per disc slot.
// Direction is inferred from motor drive;
// external pushing/reversal and tyre slip cannot be measured by this arrangement.
// GPIO interrupt API: https://docs.espressif.com/projects/arduino-esp32/en/latest/api/gpio.html
// Counter/window/stall logic is local project integration; no encoder library.
#pragma once
#include <stdint.h>
#include <math.h>

struct PhotoWheel {
  uint32_t pulses = 0, lastEdgeUs = 0, previousPulses = 0;
  uint32_t edgePeriodUs = 0;
  int8_t lastEdgeDirection = 0;
  int64_t signedPulses = 0;
  int8_t direction = 1;  // Retained during braking to count coast-down pulses.
  float speed = 0;
  uint32_t motionStartedMs = 0, lastMotionPulseMs = 0;
  bool stalled = false;

  // Called inside the firmware's ISR critical section (or host HAL equivalent).
  inline __attribute__((always_inline)) void edge(uint32_t nowUs, uint32_t minimumIntervalUs) {
    if (pulses && uint32_t(nowUs - lastEdgeUs) < minimumIntervalUs) return;
    const uint32_t intervalUs = nowUs - lastEdgeUs;
    edgePeriodUs = pulses && direction == lastEdgeDirection && intervalUs <= 5000000u ? intervalUs : 0;
    lastEdgeDirection = direction;
    lastEdgeUs = nowUs;
    ++pulses;
    signedPulses += direction;
  }

  // Signed distance in metres; direction comes from the commanded motor side.
  float travel(float metresPerPulse) const { return signedPulses * metresPerPulse; }

  // Estimate speed from time between edges rather than pulses per control
  // tick. At crawl speed a healthy wheel can take seconds to emit one edge.
  // A missing-motion fault remains latched until reboot.
  void sample(uint32_t nowMs, float, float metresPerPulse,
              float requested, uint32_t minimumStallMs) {
    const bool freshEdge = pulses != previousPulses;
    previousPulses = pulses;
    const float effortSpeed = fabsf(requested);
    if (effortSpeed < 0.001f) {
      motionStartedMs = 0;
      lastMotionPulseMs = nowMs;
      lastEdgeDirection = 0;
      edgePeriodUs = 0;
      speed = 0;
      return;
    }
    if (!motionStartedMs) {
      motionStartedMs = nowMs;
      lastMotionPulseMs = nowMs;
      speed = 0;
    }
    if (freshEdge) {
      lastMotionPulseMs = nowMs;
      speed = edgePeriodUs ? lastEdgeDirection * metresPerPulse * 1000000.0f / edgePeriodUs : 0;
    }
    // Allow the first slot plus margin at the actual applied speed. The
    // supported crawl floor is 5 mm/s; cap the delay for a stalled wheel.
    const float slotMs = 1000.0f * metresPerPulse / fmaxf(effortSpeed, 0.005f);
    const uint32_t timeoutMs = static_cast<uint32_t>(
      fmaxf(minimumStallMs, fminf(4500.0f, 1.5f * slotMs + 250.0f)));
    if (uint32_t(nowMs - lastMotionPulseMs) >= timeoutMs) {
      speed = 0;
      stalled = true;
    }
  }
};
