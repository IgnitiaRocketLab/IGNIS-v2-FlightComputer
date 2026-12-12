// =============================================================================
// IGNIS v2.2 Flight Computer: FlightLogic.h
// Every flight and pyro DECISION. No hardware access, so the same file runs on
// the board and in Firmware/tests on a PC.
//
//   PAD_IDLE -> ARMED -> BOOST -> COAST -> APOGEE -> DROGUE_DESCENT
//            -> MAIN_DESCENT -> LANDED
//
// Interlocks:
//   - Liftoff: >= 1.8 g for 250 ms, or climbing >= 15 m/s for 150 ms.
//   - Drogue: only after BOOST -> COAST, at apogee (4 falling averaged samples)
//     or on the timeout, and only if the peak reached 30 m AGL. A lower peak
//     is a false liftoff: back to ARMED, nothing fired.
//     Exception: barometer dead and a confirmed motor burn (timeout only).
//   - Main: 450 m AGL on 3 readings in a row, or barometer lost under drogue.
//   - After a reset in flight, nothing fires unless the barometer shows the
//     board still >= 30 m up AND moving. A board on a bench with an old record
//     reads a false height on another day, but it does not move.
//   - LANDED locks the pyro out.
//   - Main waits 1 s after the drogue (pressure spike of the charge).
//   - Never both gates on at once. Retries are limited.
// =============================================================================
#pragma once
#include <math.h>
#include "Config.h"
#include "FlightData.h"

// Provided by Pyro.h / Persist.h on the board, and by the test on a PC.
static void hwPyroGate(uint8_t ch, bool on);
static void hwSaveFlight();
static void hwEvent(const char* msg);

static FlightRecord record;

struct PyroChannel {
  bool wanted, on, hadCont;
  uint32_t wantedMs, onMs, endMs;
};

struct LogicState {
  bool started;
  uint32_t firstMs, lastMs, stateSinceMs;

  float groundPa;
  bool groundReady;
  double groundSum;
  uint16_t groundN;

  bool boostAbove;   uint32_t boostSinceMs;
  bool climbing;     uint32_t climbSinceMs;
  uint32_t burnMs;

  bool velHaveBase;  float velBaseAlt;  uint32_t velBaseMs;

  float fall[APOGEE_FALLING_SAMPLES];
  uint8_t fallCount;
  uint32_t lastFallMs;
  double fallSum;
  uint16_t fallN;

  uint32_t lastBaroOkMs;
  uint8_t mainBelow;

  // Resumed flights: proof that the board is moving.
  double motionSum;  uint16_t motionN;  uint32_t motionMs;
  bool motionHaveRef, moving;  float motionRef;
  uint32_t resumeMs;

  bool landedHaveRef;  float landedRefAlt;  uint32_t landedSinceMs;

  bool pyroLocked;
  PyroChannel ch[2];
};
static LogicState L;

static void logicReset() { L = LogicState(); }

static float minApogeeAgl(const FlightData& d) {
  return d.pulley_mode ? PULLEY_MIN_APOGEE_AGL_M : MIN_APOGEE_AGL_M;
}
static uint32_t boostDebounceMs(const FlightData& d) {
  return d.pulley_mode ? PULLEY_BOOST_DEBOUNCE_MS : BOOST_DEBOUNCE_MS;
}
static float mainDeployAgl(const FlightData& d) {
  return d.pulley_mode ? PULLEY_MAIN_ALT_AGL_M : MAIN_DEPLOY_ALT_AGL_M;
}

static void setState(FlightData& d, FlightState_t s) {
  d.state = s;
  L.stateSinceMs = d.timestamp_ms;
  record.state = s;
  record.groundPa = L.groundReady ? L.groundPa : 0;
  hwSaveFlight();
  hwEvent(flightStateName(s));
}

// Compares the average altitude of consecutive 1 s blocks. Latches once true.
static void trackMotion(const FlightData& d) {
  if (L.moving || !d.baro_reading_valid) return;
  if (d.timestamp_ms - L.resumeMs < RESUME_SETTLE_MS) return;
  if (L.motionN == 0) L.motionMs = d.timestamp_ms;
  L.motionSum += d.baro_alt_m;
  L.motionN++;
  if (d.timestamp_ms - L.motionMs < 1000) return;
  float avg = L.motionSum / L.motionN;
  if (L.motionHaveRef && fabsf(avg - L.motionRef) >= RESUMED_MOTION_M) L.moving = true;
  L.motionRef = avg;
  L.motionHaveRef = true;
  L.motionSum = 0;
  L.motionN = 0;
}

// ------------------------------------------------------------------- pyro
static void pyroAllOff(FlightData& d) {
  for (int ch = 0; ch < 2; ch++) {
    hwPyroGate(ch, false);
    L.ch[ch].on = false;
    d.gate[ch] = false;
  }
}

static void pyroLockout(FlightData& d) {
  pyroAllOff(d);
  L.pyroLocked = true;
}

static void pyroWant(FlightData& d, uint8_t ch, bool hadCont) {
  PyroChannel& c = L.ch[ch];
  if (L.pyroLocked || c.wanted) return;
  c.wanted = true;
  c.wantedMs = d.timestamp_ms;
  c.hadCont = hadCont;
}

static void pyroFire(FlightData& d, uint8_t ch) {
  PyroChannel& c = L.ch[ch];
  record.attempts[ch]++;
  hwSaveFlight();                 // counted BEFORE the gate, survives a brownout
  hwPyroGate(ch, true);
  c.on = true;
  c.onMs = d.timestamp_ms;
  d.gate[ch] = true;
  d.attempts[ch] = record.attempts[ch];
  hwEvent(ch == PYRO_DROGUE_CH ? "FIRE DROGUE" : "FIRE MAIN");
}

static void pyroUpdate(FlightData& d) {
  const uint32_t now = d.timestamp_ms;
  for (int ch = 0; ch < 2; ch++) {
    PyroChannel& c = L.ch[ch];
    if (c.on && now - c.onMs >= PYRO_PULSE_MS) {
      hwPyroGate(ch, false);
      c.on = false;
      c.endMs = now;
      d.gate[ch] = false;
    }
    d.attempts[ch] = record.attempts[ch];
  }
  if (L.pyroLocked || L.ch[0].on || L.ch[1].on) return;

  // A resumed flight fires only while the barometer says it is high and moving.
  if (d.resumed && !(L.moving && d.baro_reading_valid && L.groundReady && d.agl_m >= minApogeeAgl(d)))
    return;

  // First attempts before retries, drogue before main.
  const uint8_t order[2] = {PYRO_DROGUE_CH, PYRO_MAIN_CH};
  for (int pass = 0; pass < 2; pass++) {
    for (int i = 0; i < 2; i++) {
      uint8_t ch = order[i];
      PyroChannel& c = L.ch[ch];
      if (!c.wanted) continue;
      uint8_t n = record.attempts[ch];
      if (pass == 0) {
        if (n != 0) continue;
      } else {
        // Retry only an e-match that was intact and still is.
        if (n == 0 || n >= PYRO_MAX_ATTEMPTS) continue;
        if (!c.hadCont || !d.cont[ch]) continue;
        if (c.endMs != 0 && now - c.endMs < PYRO_RETRY_GAP_MS) continue;
        if (now - c.wantedMs > PYRO_RETRY_WINDOW_MS) continue;
      }
      pyroFire(d, ch);
      return;
    }
  }
}

// True around a firing, so the log is flushed more often.
static bool pyroWindowOpen(uint32_t now) {
  for (int ch = 0; ch < 2; ch++) {
    if (L.ch[ch].on) return true;
    if (L.ch[ch].endMs && now - L.ch[ch].endMs < 4000) return true;
  }
  return false;
}

// ------------------------------------------------------------------- helpers
static void fallReset() {
  L.fallCount = 0;
  L.fallSum = 0;
  L.fallN = 0;
}

// True when the last APOGEE_FALLING_SAMPLES averaged altitudes strictly fall.
static bool apogeeDetected(FlightData& d) {
  if (d.baro_reading_valid) { L.fallSum += d.baro_alt_m; L.fallN++; }
  if (d.timestamp_ms - L.lastFallMs < APOGEE_SAMPLE_MS || L.fallN == 0) return false;
  L.lastFallMs = d.timestamp_ms;
  float avg = L.fallSum / L.fallN;
  L.fallSum = 0;
  L.fallN = 0;
  for (int i = APOGEE_FALLING_SAMPLES - 1; i > 0; i--) L.fall[i] = L.fall[i - 1];
  L.fall[0] = avg;                                        // [0] = newest
  if (L.fallCount < APOGEE_FALLING_SAMPLES) L.fallCount++;
  if (L.fallCount < APOGEE_FALLING_SAMPLES) return false;
  for (int i = 0; i < APOGEE_FALLING_SAMPLES - 1; i++)
    if (L.fall[i] >= L.fall[i + 1]) return false;
  return true;
}

static uint32_t baroLostMs(const FlightData& d) {
  return d.baro_reading_valid ? 0 : d.timestamp_ms - L.lastBaroOkMs;
}

static void backToArmed(FlightData& d, const char* why) {
  d.max_agl_m = 0;
  L.boostAbove = false;
  L.climbing = false;
  L.burnMs = 0;
  L.mainBelow = 0;
  L.landedHaveRef = false;
  fallReset();
  hwEvent(why);
  setState(d, STATE_ARMED);
}

static void startDeployment(FlightData& d, bool byTimeout) {
  bool reached = d.max_agl_m >= minApogeeAgl(d);
  bool blind = byTimeout && !d.resumed && baroLostMs(d) >= BARO_LOST_DEPLOY_MS &&
               L.burnMs >= BURN_CONFIRM_MS;
  if (!reached && !blind) {
    if (!d.resumed) { backToArmed(d, "false liftoff: under minimum altitude"); return; }
    fallReset();                        // resumed: keep waiting, never re-arm
    L.stateSinceMs = d.timestamp_ms;
    return;
  }
  hwEvent(blind ? "apogee: timeout, barometer lost" : byTimeout ? "apogee: timeout" : "apogee: barometer");
  setState(d, STATE_APOGEE);
  pyroWant(d, PYRO_DROGUE_CH, d.cont[PYRO_DROGUE_CH]);
  L.mainBelow = 0;
  setState(d, STATE_DROGUE_DESCENT);
}

static void deployMain(FlightData& d, const char* why) {
  hwEvent(why);
  L.landedHaveRef = false;
  setState(d, STATE_MAIN_DESCENT);
  pyroWant(d, PYRO_MAIN_CH, d.cont[PYRO_MAIN_CH]);
}

static void captureGround(const FlightData& d) {
  L.groundSum += d.pressure_pa;
  if (++L.groundN >= GROUND_CAL_SAMPLES) {
    L.groundPa = L.groundSum / L.groundN;
    L.groundReady = true;
    record.groundPa = L.groundPa;
  }
}

// ------------------------------------------------------------------- resume
// Called once at boot when the record says a flight was in progress.
static void logicResume(FlightData& d) {
  L.groundPa = record.groundPa;
  L.groundReady = record.groundPa > 0;
  L.started = true;
  L.firstMs = L.lastMs = L.stateSinceMs = L.lastBaroOkMs = d.timestamp_ms;
  d.pulley_mode = record.pulley != 0;
  d.resumed = true;
  L.resumeMs = d.timestamp_ms;
  for (int ch = 0; ch < 2; ch++) d.attempts[ch] = record.attempts[ch];

  switch (record.state) {
    case STATE_BOOST:
    case STATE_COAST:
      d.state = STATE_COAST;
      break;
    case STATE_APOGEE:
    case STATE_DROGUE_DESCENT:
      d.state = STATE_DROGUE_DESCENT;
      pyroWant(d, PYRO_DROGUE_CH, true);      // fires if never tried, retries if intact
      break;
    case STATE_MAIN_DESCENT:
      d.state = STATE_MAIN_DESCENT;
      pyroWant(d, PYRO_DROGUE_CH, true);
      pyroWant(d, PYRO_MAIN_CH, true);
      break;
    case STATE_LANDED:                        // that flight is over: new file
      record.logIndex = 0;
      // fall through
    default:                                  // reset on the pad: start over
      for (int ch = 0; ch < 2; ch++) record.attempts[ch] = d.attempts[ch] = 0;
      d.state = STATE_PAD_IDLE;
      d.resumed = false;
      L.started = false;
      L.groundReady = false;
      break;
  }
  if (d.resumed && !L.groundReady) L.pyroLocked = true;   // no reference: never fire
  record.state = d.state;
  hwSaveFlight();
  hwEvent(flightStateName(d.state));
}

// The motion check at boot already proved the board is flying.
static void logicConfirmMoving() { L.moving = true; }

// A resumed flight that never moved: the record was stale. Forget it and start
// on the pad. Nothing can fire from here without a new liftoff.
static void startOver(FlightData& d) {
  const uint32_t now = d.timestamp_ms;
  pyroAllOff(d);
  logicReset();
  L.started = true;
  L.firstMs = L.lastMs = L.stateSinceMs = L.lastBaroOkMs = now;
  d.resumed = false;
  d.agl_m = d.max_agl_m = 0;
  for (int ch = 0; ch < 2; ch++) record.attempts[ch] = d.attempts[ch] = 0;
  hwEvent("stale flight record: starting over");
  setState(d, STATE_PAD_IDLE);
}

// Least-squares line through (t, altitude): is the board high AND moving?
struct MotionFit {
  double st = 0, sa = 0, stt = 0, sta = 0;
  int n = 0;
  void add(double t, double agl) { st += t; sa += agl; stt += t * t; sta += t * agl; n++; }
  float speed() const {
    double den = n * stt - st * st;
    return den > 0 ? (n * sta - st * sa) / den : 0;
  }
  float height() const { return n ? sa / n : 0; }
  bool flying() const {
    return n >= 20 && height() >= MIN_APOGEE_AGL_M && fabsf(speed()) >= RESUME_MIN_SPEED_MPS;
  }
};

// ------------------------------------------------------------------- tick
// Call every tick after the sensors have been read into d.
static void flightUpdate(FlightData& d) {
  const uint32_t now = d.timestamp_ms;
  if (!L.started) {
    L.started = true;
    L.firstMs = L.lastMs = L.stateSinceMs = L.lastBaroOkMs = now;
  }
  uint32_t dt = now - L.lastMs;
  if (dt > 100) dt = 100;               // a stall must not count as burn time
  L.lastMs = now;

  if (d.baro_reading_valid) {
    L.lastBaroOkMs = now;
    if (L.groundReady) d.agl_m = altitudeFromPressure(d.pressure_pa, L.groundPa);
    if (!L.velHaveBase) {
      L.velHaveBase = true; L.velBaseAlt = d.baro_alt_m; L.velBaseMs = now;
    } else if (now - L.velBaseMs >= BARO_VEL_WINDOW_MS) {
      d.baro_vel_mps = (d.baro_alt_m - L.velBaseAlt) * 1000.0f / (now - L.velBaseMs);
      L.velBaseAlt = d.baro_alt_m;
      L.velBaseMs = now;
    }
    if (d.state >= STATE_BOOST && d.agl_m > d.max_agl_m) d.max_agl_m = d.agl_m;
  }
  if (d.resumed) {
    trackMotion(d);
    if (!L.moving && d.baro_reading_valid && now - L.resumeMs >= RESUMED_GIVE_UP_MS) startOver(d);
  }

  bool accelHigh = d.imu_reading_valid && d.accel_total_g >= BOOST_ACCEL_G;
  if (accelHigh && (d.state == STATE_ARMED || d.state == STATE_BOOST)) L.burnMs += dt;

  switch (d.state) {
    case STATE_PAD_IDLE:
      if (d.baro_reading_valid && now - L.firstMs >= GROUND_SETTLE_MS) captureGround(d);
      if (L.groundReady) setState(d, STATE_ARMED);
      else if (now - L.firstMs >= GROUND_TIMEOUT_MS) {
        hwEvent("no barometer: arming without ground reference");
        setState(d, STATE_ARMED);
      }
      break;

    case STATE_ARMED: {
      if (accelHigh && !L.boostAbove) { L.boostAbove = true; L.boostSinceMs = now; }
      if (!accelHigh) { L.boostAbove = false; L.burnMs = 0; }

      bool climb = d.baro_reading_valid && d.baro_vel_mps >= BOOST_BARO_CLIMB_MPS;
      if (climb && !L.climbing) { L.climbing = true; L.climbSinceMs = now; }
      if (!climb) L.climbing = false;

      // Follow the weather, but not a launch in progress.
      if (d.baro_reading_valid && !L.boostAbove && !L.climbing) {
        if (L.groundReady) L.groundPa += GROUND_TRACK_ALPHA * (d.pressure_pa - L.groundPa);
        else captureGround(d);
      }

      if ((L.boostAbove && now - L.boostSinceMs >= boostDebounceMs(d)) ||
          (L.climbing && now - L.climbSinceMs >= BOOST_BARO_SUSTAIN_MS)) {
        d.max_agl_m = d.agl_m;
        setState(d, STATE_BOOST);
      }
      break;
    }

    case STATE_BOOST:
      if ((d.imu_reading_valid && d.accel_total_g <= BURNOUT_ACCEL_G) ||
          now - L.stateSinceMs >= BURNOUT_TIMEOUT_MS) {
        fallReset();
        setState(d, STATE_COAST);
      }
      break;

    case STATE_COAST:
      if (apogeeDetected(d)) startDeployment(d, false);
      else if (now - L.stateSinceMs >= APOGEE_TIMEOUT_MS) startDeployment(d, true);
      else if (!d.resumed && now - L.stateSinceMs >= FALSE_LIFTOFF_CHECK_MS &&
               d.baro_reading_valid && L.groundReady && d.max_agl_m < minApogeeAgl(d)) {
        backToArmed(d, "false liftoff: never left the ground");
      }
      break;

    case STATE_APOGEE:                  // transient, normally passed in one call
      pyroWant(d, PYRO_DROGUE_CH, d.cont[PYRO_DROGUE_CH]);
      setState(d, STATE_DROGUE_DESCENT);
      break;

    case STATE_DROGUE_DESCENT:
      if (now - L.stateSinceMs < MAIN_ARM_DELAY_MS) break;
      if (d.baro_reading_valid && L.groundReady) {
        if (d.agl_m <= mainDeployAgl(d)) {
          if (++L.mainBelow >= MAIN_CONFIRM_SAMPLES) deployMain(d, "main altitude");
        } else {
          L.mainBelow = 0;
        }
      } else if (baroLostMs(d) >= MAIN_BARO_LOST_MS) {
        deployMain(d, "barometer lost under drogue");
      } else if (!L.groundReady && now - L.stateSinceMs >= MAIN_BARO_LOST_MS) {
        deployMain(d, "no ground reference");
      }
      break;

    case STATE_MAIN_DESCENT:
      if (d.baro_reading_valid) {
        if (!L.landedHaveRef || fabsf(d.baro_alt_m - L.landedRefAlt) > LANDED_ALT_DELTA_M) {
          L.landedHaveRef = true;
          L.landedRefAlt = d.baro_alt_m;
          L.landedSinceMs = now;
        } else if (now - L.landedSinceMs >= LANDED_STABLE_MS && !L.ch[0].on && !L.ch[1].on) {
          pyroLockout(d);
          setState(d, STATE_LANDED);
        }
      }
      break;

    case STATE_LANDED:
      if (d.pulley_mode) {              // bench test: ready for the next pull
        pyroAllOff(d);
        L.pyroLocked = false;
        for (int ch = 0; ch < 2; ch++) {
          L.ch[ch] = PyroChannel();
          record.attempts[ch] = 0;
        }
        d.resumed = false;
        backToArmed(d, "pulley test: ready again");
      }
      break;
  }

  pyroUpdate(d);
}
