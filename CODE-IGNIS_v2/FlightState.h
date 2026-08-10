/*
  ================================================================
  IGNIS v2 Flight Computer — FlightState.h
  State machine + apogee/landing detection logic.

  Detection approach is deliberately simple barometric + accel
  thresholding rather than a full Kalman/velocity estimator — the
  RRC3 is your redundant COTS altimeter, so the SRAD FC doesn't need
  to be the single point of failure for recovery.
  ================================================================
*/

#pragma once
#include <Arduino.h>
#include "Config.h"
#include "FlightData.h"
#include "Pyro.h"

static float groundPressurePa = 0;
static bool  groundPressureCaptured = false;

static float lastAltSamples[APOGEE_FALLING_SAMPLES];
static int   altSampleCount = 0;
static unsigned long lastAltSampleMs = 0;

static unsigned long boostAboveThresholdSinceMs = 0;
static unsigned long landedStableSinceMs = 0;
static float lastLandedCheckAlt = 0;

// Call repeatedly while STATE_PAD_IDLE / STATE_ARMED, before liftoff, to
// establish the AGL pressure reference. Only averages VALID readings —
// mirrors the same "don't trust a single corrupted sample" principle
// used throughout Sensors.h, applied here to the ground calibration too.
static void captureGroundPressure(const FlightData& d) {
  static double sum = 0;
  static int n = 0;
  if (!d.baro_reading_valid) return; // skip corrupt samples, don't let them pull the average off
  sum += d.pressure_pa;
  n++;
  if (n >= GROUND_PRESSURE_CAL_SAMPLES) {
    groundPressurePa = sum / n;
    groundPressureCaptured = true;
  }
}

static void pushAltitudeSample(float alt) {
  for (int i = APOGEE_FALLING_SAMPLES - 1; i > 0; i--) {
    lastAltSamples[i] = lastAltSamples[i - 1];
  }
  lastAltSamples[0] = alt;
  if (altSampleCount < APOGEE_FALLING_SAMPLES) altSampleCount++;
}

static bool isMonotonicFalling() {
  if (altSampleCount < APOGEE_FALLING_SAMPLES) return false;
  for (int i = 0; i < APOGEE_FALLING_SAMPLES - 1; i++) {
    if (lastAltSamples[i] >= lastAltSamples[i + 1]) return false; // [0]=newest
  }
  return true;
}

static void updateFlightState(FlightData& d) {
  // Direct pressure-ratio AGL (see altitudeFromPressure() in Sensors.h) —
  // no subtraction of two absolute altitudes, so no extra nonlinearity
  // error versus the true barometric formula. Only updates on a valid
  // reading; otherwise agl_m simply holds its last-known-good value.
  if (groundPressureCaptured && d.baro_reading_valid) {
    d.agl_m = altitudeFromPressure(d.pressure_pa, groundPressurePa);
  }

  switch (d.state) {

    case STATE_PAD_IDLE:
      captureGroundPressure(d);
      // Transition to ARMED handled externally by the arm button (main sketch).
      break;

    case STATE_ARMED:
      captureGroundPressure(d); // keep refining until liftoff
      if (d.accel_total_g >= BOOST_ACCEL_THRESHOLD_G) {
        if (boostAboveThresholdSinceMs == 0) boostAboveThresholdSinceMs = d.timestamp_ms;
        if (d.timestamp_ms - boostAboveThresholdSinceMs >= BOOST_DEBOUNCE_MS) {
          d.state = STATE_BOOST;
          Serial.println("[FSM] -> BOOST");
        }
      } else {
        boostAboveThresholdSinceMs = 0;
      }
      break;

    case STATE_BOOST:
      if (d.accel_total_g <= BURNOUT_ACCEL_THRESHOLD_G) {
        d.state = STATE_COAST;
        altSampleCount = 0; // reset apogee window at burnout
        Serial.println("[FSM] -> COAST");
      }
      break;

    case STATE_COAST:
      if (d.timestamp_ms - lastAltSampleMs >= APOGEE_MIN_SAMPLE_INTERVAL_MS) {
        lastAltSampleMs = d.timestamp_ms;
        // Only feed VALID readings into the apogee window. This is the one
        // place a single corrupted-but-plausible BMP180 sample (the known
        // floating-CSB failure mode) could directly cause a premature
        // drogue fire if it happened to look like a falling value — so
        // unlike most fields, we do NOT silently reuse a stale value here,
        // we just skip the push and wait for the next valid sample.
        if (d.baro_reading_valid) {
          pushAltitudeSample(d.baro_alt_m);
          if (isMonotonicFalling()) {
            d.state = STATE_APOGEE;
            Serial.println("[FSM] -> APOGEE (firing drogue)");
            fireDrogue(d);
            d.state = STATE_DROGUE_DESCENT;
            Serial.println("[FSM] -> DROGUE_DESCENT");
          }
        }
      }
      break;

    case STATE_APOGEE:
      // Transient — normally we move straight to DROGUE_DESCENT above in
      // the same tick. Left here as a safety net in case of early return.
      fireDrogue(d);
      d.state = STATE_DROGUE_DESCENT;
      break;

    case STATE_DROGUE_DESCENT:
      if (d.agl_m <= MAIN_DEPLOY_ALT_AGL_M) {
        Serial.println("[FSM] Main deploy altitude reached (firing main)");
        fireMain(d);
        d.state = STATE_MAIN_DESCENT;
        Serial.println("[FSM] -> MAIN_DESCENT");
      }
      break;

    case STATE_MAIN_DESCENT:
      if (fabsf(d.baro_alt_m - lastLandedCheckAlt) < LANDED_ALT_DELTA_M) {
        if (landedStableSinceMs == 0) landedStableSinceMs = d.timestamp_ms;
        if (d.timestamp_ms - landedStableSinceMs >= LANDED_STABLE_MS) {
          d.state = STATE_LANDED;
          Serial.println("[FSM] -> LANDED");
        }
      } else {
        landedStableSinceMs = 0;
        lastLandedCheckAlt = d.baro_alt_m;
      }
      break;

    case STATE_LANDED:
      // Terminal state — keep logging/telemetry alive for recovery, do nothing else.
      break;
  }
}
