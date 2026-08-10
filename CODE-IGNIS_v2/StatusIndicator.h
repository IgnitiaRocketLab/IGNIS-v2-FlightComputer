/*
  ================================================================
  IGNIS v2 Flight Computer — StatusIndicator.h
  Single WS2812B + piezo buzzer, one color/pattern per flight state.
  ================================================================
*/

#pragma once
#include <Adafruit_NeoPixel.h>
#include "Config.h"
#include "FlightData.h"

static Adafruit_NeoPixel statusLed(1, WS2812_DATA_PIN, NEO_GRB + NEO_KHZ800);

static void initStatusIndicator() {
  statusLed.begin();
  statusLed.setBrightness(60);
  statusLed.show();
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
}

static void setStatusColor(uint8_t r, uint8_t g, uint8_t b) {
  statusLed.setPixelColor(0, statusLed.Color(r, g, b));
  statusLed.show();
}

// Non-blocking-ish beep helper — call once, it returns immediately after
// starting; for real patterns during flight prefer color-only (buzzer is
// more useful pre-flight for arm confirmation than mid-flight).
static void beep(uint16_t durationMs) {
  digitalWrite(BUZZER_PIN, HIGH);
  delay(durationMs); // short (<200ms) confirmation beeps only — don't use in-flight
  digitalWrite(BUZZER_PIN, LOW);
}

static void updateStatusIndicator(const FlightData& d) {
  switch (d.state) {
    case STATE_PAD_IDLE:        setStatusColor(80, 40, 0);   break; // amber: idle, unarmed
    case STATE_ARMED:           setStatusColor(255, 0, 0);   break; // red: armed, LIVE PYRO
    case STATE_BOOST:           setStatusColor(255, 255, 255); break; // white: powered flight
    case STATE_COAST:           setStatusColor(0, 0, 255);   break; // blue: coasting
    case STATE_APOGEE:          setStatusColor(255, 0, 255); break; // magenta: apogee event
    case STATE_DROGUE_DESCENT:  setStatusColor(255, 128, 0); break; // orange: under drogue
    case STATE_MAIN_DESCENT:    setStatusColor(0, 255, 255); break; // cyan: under main
    case STATE_LANDED:          setStatusColor(0, 255, 0);   break; // green: landed, safe to approach
  }
}
