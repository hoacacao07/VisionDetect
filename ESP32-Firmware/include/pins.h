// Pin restrictions / API reference (verify the exact DevKit before wiring):
// https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/gpio.html
// File purpose and source index: CODE_SOURCES.md in the firmware package.
// PIN MAP: ESP32-WROOM-32 DevKit, 30-PIN version (USB-C, CP2102).
// The single source of wiring truth; WIRING.md has the same table.
//
// Every pin below is broken out on the 30-pin board.
// Avoided: 6-11 (SPI flash, not broken out on the 30-pin board),
//          0/2/5/12/15 (boot strapping), 1/3 (USB serial to the Pi),
//          14 (spare; outputs PWM during boot).
// 34/35/36/39 are input-only, with no internal pull-ups. US-100 Echo
// drives its input directly when the sensor is powered from 3.3V.
#pragma once
#include <stdint.h>

// One DRV8876 per motor. Each pair shares the two logic lines on its side.
// Verify PMODE high (PWM/IN-IN) on wake. High/high commands forward in
// PH/EN mode instead of braking. See TI DRV8876 datasheet tables 3 and 4.
// Use external pull-downs on all four signals during reset. Never join outputs.
constexpr uint8_t PIN_LEFT_IN1 = 26;
constexpr uint8_t PIN_LEFT_IN2 = 27;
constexpr uint8_t PIN_RIGHT_IN1 = 32;
constexpr uint8_t PIN_RIGHT_IN2 = 33;

// ---- 3 x US-100, 3.3V supply, trigger/echo mode ---------------------------
// REMOVE the mode jumper on each sensor. UART mode is not implemented here.
// Order: left, centre, right. Supply VCC from 3V3, GND from common ground.
// Trig/TX is used as Trig; Echo/RX as Echo. At 3.3V supply, connect Echo
// directly. Do not reuse a 5V-sensor divider: it can reduce the high level too far.
// Never attach an unverified 5V output directly to an ESP32 input.
constexpr uint8_t PIN_US_TRIG[3] = {16, 17, 4};
constexpr uint8_t PIN_US_ECHO[3] = {34, 35, 36};  // 36 is labelled VP on the board

// ---- MPU-6050 (GY-521) over I2C, VCC from 3.3 V --------------------------
constexpr uint8_t PIN_I2C_SDA = 21;
constexpr uint8_t PIN_I2C_SCL = 22;

// ---- Four optical interrupter inputs from 3.3V encoders -------------------------------
// Order: front-left, rear-left, front-right, rear-right. INPUT only, no assumed
// pull-up: verify 3.3 V signal levels first. GPIO39 has no internal pull-up.
// Motor supply and encoder supply are separate.
constexpr uint8_t PIN_PHOTO_INPUT[4] = {18, 19, 23, 39};
