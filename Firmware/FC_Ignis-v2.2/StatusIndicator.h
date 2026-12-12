// =============================================================================
// IGNIS v2.2 Flight Computer: StatusIndicator.h
// Three WS2812B and the buzzer.
//
//   LED1  sensors   green = BMP180 + MPU6050, yellow = one, red = none
//   LED2  SD/LoRa   green = both,             yellow = one, red = none
//   LED3  state     same colours as v2.2 (amber, red, white, blue, magenta,
//                   orange, cyan, green); purple = armed in pulley mode
//
// Buzzer on the pad (the board is closed inside the rocket by then):
//   one short chirp every 3 s    ready
//   three fast beeps every 1.5 s something is missing (serial says what)
// Silent in flight. After landing: a beep every 2 s.
// Pulley test mode: "Jingle Bells", so nobody mistakes it for flight mode.
//
// The MLT-8530 is passive: it needs tone(). Holding the pin HIGH (v2.2) only
// clicks.
// =============================================================================
#pragma once
#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include "Config.h"
#include "FlightData.h"

static Adafruit_NeoPixel leds(WS2812_COUNT, WS2812_DATA_PIN, NEO_GRB + NEO_KHZ800);
static float vbatFiltered = 0;

// nullptr = ready for flight, otherwise the first check that fails.
static const char* padCheck(const FlightData& d, bool imuPresent, bool baroPresent) {
  if (!baroPresent || !d.baro_reading_valid)   return "BMP180";
  if (d.pressure_pa < GROUND_PRESSURE_MIN_PA)  return "pressure implausible";
  if (!imuPresent || !d.imu_reading_valid)     return "MPU6050";
  if (!d.sd_logging)                           return "SD";
  if (!d.lora_ok)                              return "LoRa";
  if (!d.cont[0])                              return "CH1 continuity";
  if (!d.cont[1])                              return "CH2 continuity";
  if (vbatFiltered < VBAT_LOW_V)               return "low battery";
  if (d.state != STATE_ARMED)                  return "not armed";
  return nullptr;
}

static void statusBegin() {
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  leds.begin();
  leds.setBrightness(LED_BRIGHTNESS);
  leds.show();
}

static uint32_t healthColor(int ok) {
  return ok == 2 ? leds.Color(0, 255, 0) : ok == 1 ? leds.Color(255, 160, 0) : leds.Color(255, 0, 0);
}

static uint32_t stateColor(const FlightData& d) {
  switch (d.state) {
    case STATE_PAD_IDLE:       return leds.Color(80, 40, 0);
    case STATE_ARMED:          return d.pulley_mode ? leds.Color(120, 0, 255) : leds.Color(255, 0, 0);
    case STATE_BOOST:          return leds.Color(255, 255, 255);
    case STATE_COAST:          return leds.Color(0, 0, 255);
    case STATE_APOGEE:         return leds.Color(255, 0, 255);
    case STATE_DROGUE_DESCENT: return leds.Color(255, 128, 0);
    case STATE_MAIN_DESCENT:   return leds.Color(0, 255, 255);
    default:                   return leds.Color(0, 255, 0);
  }
}

// "Jingle Bells" (J. Pierpont, 1857, public domain), durations in eighth notes.
enum : uint16_t { N_C7 = 2093, N_D7 = 2349, N_E7 = 2637, N_F7 = 2794, N_G7 = 3136 };
struct Note { uint16_t hz; uint8_t eighths; };
static const Note JINGLE[] = {
  {N_E7, 2}, {N_E7, 2}, {N_E7, 4}, {N_E7, 2}, {N_E7, 2}, {N_E7, 4},
  {N_E7, 2}, {N_G7, 2}, {N_C7, 3}, {N_D7, 1}, {N_E7, 8},
  {N_F7, 2}, {N_F7, 2}, {N_F7, 3}, {N_F7, 1}, {N_F7, 2}, {N_E7, 2}, {N_E7, 2}, {N_E7, 1}, {N_E7, 1},
  {N_E7, 2}, {N_D7, 2}, {N_D7, 2}, {N_E7, 2}, {N_D7, 4}, {N_G7, 4}};

static void jingleUpdate(uint32_t now) {
  static uint8_t next = 0;
  static uint32_t nextMs = 0;
  if ((int32_t)(now - nextMs) < 0) return;
  const Note& n = JINGLE[next];
  uint16_t slot = n.eighths * 110;
  tone(BUZZER_PIN, n.hz, slot - 30);
  nextMs = now + slot;
  next = (next + 1) % (sizeof(JINGLE) / sizeof(JINGLE[0]));
}

static void statusUpdate(const FlightData& d, bool imuPresent, bool baroPresent) {
  static uint32_t lastLedMs = 0, cycleMs = 0, nextBeepMs = 0;
  static uint8_t beepsLeft = 0;
  static uint16_t beepLen = 0;
  const uint32_t now = millis();

  if (now - lastLedMs >= 100) {
    lastLedMs = now;
    vbatFiltered = vbatFiltered == 0 ? d.battery_v : 0.95f * vbatFiltered + 0.05f * d.battery_v;
    leds.setPixelColor(0, healthColor((baroPresent && d.baro_reading_valid) +
                                      (imuPresent && d.imu_reading_valid)));
    leds.setPixelColor(1, healthColor(d.sd_logging + d.lora_ok));
    leds.setPixelColor(2, stateColor(d));
    leds.show();
  }

  if (d.state == STATE_LANDED) {
    if (now - cycleMs >= 2000) { cycleMs = now; tone(BUZZER_PIN, BUZZER_FREQ_HZ, 200); }
    return;
  }
  if (d.state > STATE_ARMED) { beepsLeft = 0; return; }
  if (d.pulley_mode) { jingleUpdate(now); return; }

  bool ready = padCheck(d, imuPresent, baroPresent) == nullptr;
  if (now - cycleMs >= (ready ? READY_EVERY_MS : ALARM_EVERY_MS)) {
    cycleMs = now;
    beepsLeft = ready ? 1 : 3;
    beepLen = ready ? 80 : 100;
    nextBeepMs = now;
  }
  if (beepsLeft && (int32_t)(now - nextBeepMs) >= 0) {
    tone(BUZZER_PIN, BUZZER_FREQ_HZ, beepLen);
    beepsLeft--;
    nextBeepMs = now + 2 * beepLen;
  }
}
