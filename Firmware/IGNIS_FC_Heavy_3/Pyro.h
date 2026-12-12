/*
  ================================================================
  IGNIS v2 Flight Computer — Pyro.h
  Dual-channel pyro control: drogue (apogee) + main (450 m AGL) via
  Tender Descender. Missile Works RRC3 is your independent COTS
  backup altimeter — this module is the SRAD primary only.

  Safety interlocks enforced here:
    - A channel will only fire if the FC is in STATE_ARMED or later
      (never from STATE_PAD_IDLE).
    - A channel will only fire once (latched via *_fired flag).
    - Continuity is checked and logged, but firing is NOT blocked
      on missing continuity — a dead squib reading right before the
      fire command doesn't mean don't-try, it means the backup
      altimeter is now your primary. Continuity is for pre-flight
      go/no-go and telemetry, not a flight-time firing gate.

  CONFIRMED against schematic (Igniter #1/Main sheet):
    - Continuity sense IS digital, not ADC. EMATCH_CH1_B feeds an opto
      (U7/PC817) whose output pulls PYRO_CH1_CONT HIGH through VCC_3V3
      when the loop is intact, R19 pulls it LOW when open. digitalRead()
      below is correct as-is.
    - HARDWARE FLAG (not fixed by firmware): PYRO_CHx_GATE appears to
      drive the fire-side opto (U8) LED with NO series resistor in that
      leg — every other leg of the igniter circuit has one (R16-R20),
      this one doesn't. An ESP32-S3 GPIO driving straight into a PC817
      LED with no limiting resistor can pull ~80mA through a ~25ohm
      GPIO driver, well above both the opto's rated LED current and the
      pin's absolute max. This is a strong candidate for "works on one
      FC, not on others" — it's tolerance/wear-dependent, not a clean
      pass/fail. Add a 220-470ohm series resistor on the gate opto leg
      on the next PCB rev. Firmware cannot compensate for this.
  ================================================================
*/

#pragma once
#include <Arduino.h>
#include "Config.h"
#include "FlightData.h"

static void initPyro() {
  pinMode(PYRO1_FIRE_PIN, OUTPUT);
  pinMode(PYRO2_FIRE_PIN, OUTPUT);
  digitalWrite(PYRO1_FIRE_PIN, LOW);
  digitalWrite(PYRO2_FIRE_PIN, LOW);
  pinMode(PYRO1_CONT_PIN, INPUT);
  pinMode(PYRO2_CONT_PIN, INPUT);
}

// Call before arming — surfaces a pre-flight go/no-go, does not gate firing.
static void checkPyroContinuity(FlightData& d) {
  d.pyro1_continuity = digitalRead(PYRO1_CONT_PIN);
  d.pyro2_continuity = digitalRead(PYRO2_CONT_PIN);
}

static void fireChannel(uint8_t pin, bool& firedFlag, const char* label) {
  if (firedFlag) return; // one-shot latch
  Serial.printf("[PYRO] Firing %s\n", label);
  digitalWrite(pin, HIGH);
  delay(PYRO_FIRE_PULSE_MS); // blocking on purpose — this is a short, deliberate, safety-critical pulse
  digitalWrite(pin, LOW);
  firedFlag = true;
}

static void fireDrogue(FlightData& d) {
  if (d.state < STATE_ARMED) return;
  fireChannel(PYRO1_FIRE_PIN, d.pyro1_fired, "DROGUE");
}

static void fireMain(FlightData& d) {
  if (d.state < STATE_ARMED) return;
  fireChannel(PYRO2_FIRE_PIN, d.pyro2_fired, "MAIN");
}
