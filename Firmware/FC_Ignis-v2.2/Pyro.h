// =============================================================================
// IGNIS v2.2 Flight Computer: Pyro.h
// The two gate outputs. FlightLogic.h decides when; this file only switches.
//
// A hardware timer also turns each gate off, so a slow SD write or a stuck
// loop cannot stretch a pulse.
//
// Gate circuit (v2.2 netlist): GPIO -> PC817 LED -> 100 ohm (R32, R34) -> GND,
// about 20 mA. Keep the default GPIO drive strength: lowering it can leave the
// MOSFET partly on.
// =============================================================================
#pragma once
#include <Arduino.h>
#include <esp_timer.h>
#include "Config.h"

static const uint8_t PYRO_GATE_PINS[2] = {PYRO1_FIRE_PIN, PYRO2_FIRE_PIN};
static const uint8_t PYRO_CONT_PINS[2] = {PYRO1_CONT_PIN, PYRO2_CONT_PIN};
static esp_timer_handle_t pyroOffTimer[2] = {nullptr, nullptr};

static void pyroOffCallback(void* arg) {
  digitalWrite(PYRO_GATE_PINS[(uintptr_t)arg], LOW);
}

// First thing in setup(): both gates LOW.
static void pyroInitSafe() {
  for (int ch = 0; ch < 2; ch++) {
    digitalWrite(PYRO_GATE_PINS[ch], LOW);
    pinMode(PYRO_GATE_PINS[ch], OUTPUT);
    digitalWrite(PYRO_GATE_PINS[ch], LOW);
    pinMode(PYRO_CONT_PINS[ch], INPUT);
  }
}

static void pyroTimersBegin() {
  for (int ch = 0; ch < 2; ch++) {
    esp_timer_create_args_t args = {};
    args.callback = &pyroOffCallback;
    args.arg = (void*)(uintptr_t)ch;
    args.name = ch ? "pyro2off" : "pyro1off";
    esp_timer_create(&args, &pyroOffTimer[ch]);
  }
}

static void hwPyroGate(uint8_t ch, bool on) {
  if (on) {
    if (pyroOffTimer[ch]) {
      esp_timer_stop(pyroOffTimer[ch]);
      esp_timer_start_once(pyroOffTimer[ch], (uint64_t)PYRO_PULSE_MS * 1000ULL);
    }
    digitalWrite(PYRO_GATE_PINS[ch], HIGH);
  } else {
    digitalWrite(PYRO_GATE_PINS[ch], LOW);
  }
}
