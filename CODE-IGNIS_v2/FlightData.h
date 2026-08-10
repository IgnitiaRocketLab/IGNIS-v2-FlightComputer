/*
  ================================================================
  IGNIS v2 Flight Computer — FlightData.h
  Single canonical data struct shared by Sensors, FlightState, Pyro,
  Telemetry, and DataLogger — avoids field drift between modules.
  ================================================================
*/

#pragma once
#include <Arduino.h>

enum FlightState_t : uint8_t {
  STATE_PAD_IDLE = 0,
  STATE_ARMED,
  STATE_BOOST,
  STATE_COAST,
  STATE_APOGEE,
  STATE_DROGUE_DESCENT,
  STATE_MAIN_DESCENT,
  STATE_LANDED
};

inline const char* flightStateName(FlightState_t s) {
  switch (s) {
    case STATE_PAD_IDLE:        return "PAD_IDLE";
    case STATE_ARMED:           return "ARMED";
    case STATE_BOOST:           return "BOOST";
    case STATE_COAST:           return "COAST";
    case STATE_APOGEE:          return "APOGEE";
    case STATE_DROGUE_DESCENT:  return "DROGUE_DESCENT";
    case STATE_MAIN_DESCENT:    return "MAIN_DESCENT";
    case STATE_LANDED:          return "LANDED";
    default:                    return "UNKNOWN";
  }
}

struct FlightData {
  unsigned long timestamp_ms = 0;
  FlightState_t state = STATE_PAD_IDLE;

  // BMP180
  float pressure_pa   = 0;
  float baro_alt_m    = 0;   // absolute (sea-level reference)
  float agl_m         = 0;   // computed directly from pressure ratio vs ground pressure — see FlightState.h
  float baro_temp_c   = 0;
  bool  baro_reading_valid = false;  // false = last read rejected (I2C fail or out-of-range) — fields above hold last-known-good, not garbage

  // SHT40
  float sht_temp_c    = 0;
  float humidity_pct  = 0;

  // MPU6050
  float accel_x_g = 0, accel_y_g = 0, accel_z_g = 0;
  float accel_total_g = 0;              // raw magnitude — used by the FSM (fast reaction, no added lag)
  float accel_total_g_filtered = 0;     // lightly smoothed (EMA) — display/logging only, NOT used by the FSM
  float gyro_x_dps = 0, gyro_y_dps = 0, gyro_z_dps = 0;   // bias-corrected against boot-time calibration
  float mpu_temp_c = 0;                 // MPU6050's own temp sensor — free from the same burst read, useful cross-check
  bool  imu_reading_valid = false;      // false = last read rejected (I2C fail) — fields above hold last-known-good

  // GPS
  double gps_lat = 0, gps_lon = 0;
  float  gps_alt_m = 0;
  uint8_t gps_sats = 0;
  bool    gps_fix = false;

  // Power / RF
  float battery_v = 0;
  int   rssi_dbm = 0;
  float snr_db = 0;

  // Pyro
  bool pyro1_continuity = false, pyro2_continuity = false;
  bool pyro1_fired = false, pyro2_fired = false;
};
