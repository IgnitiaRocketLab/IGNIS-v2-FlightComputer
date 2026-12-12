// =============================================================================
// IGNIS v2.2 Flight Computer: FlightData.h
// Shared data. No Arduino dependencies, so tests can include it.
// =============================================================================
#pragma once
#include <stdint.h>
#include <math.h>

// Numbers match the ground station.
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

inline const char* flightStateName(uint8_t s) {
  switch (s) {
    case STATE_PAD_IDLE:       return "PAD_IDLE";
    case STATE_ARMED:          return "ARMED";
    case STATE_BOOST:          return "BOOST";
    case STATE_COAST:          return "COAST";
    case STATE_APOGEE:         return "APOGEE";
    case STATE_DROGUE_DESCENT: return "DROGUE_DESCENT";
    case STATE_MAIN_DESCENT:   return "MAIN_DESCENT";
    case STATE_LANDED:         return "LANDED";
    default:                   return "UNKNOWN";
  }
}

struct FlightData {
  uint32_t timestamp_ms = 0;
  FlightState_t state = STATE_PAD_IDLE;

  // BMP180 (holds the last good value when a read fails)
  float pressure_pa = 0;
  float baro_alt_m  = 0;      // absolute, against sea level
  float agl_m       = 0;      // against the measured ground pressure
  float max_agl_m   = 0;      // peak since liftoff (or since a resume)
  float baro_vel_mps = 0;
  float baro_temp_c = 0;
  bool  baro_reading_valid = false;

  // MPU6050
  float accel_x_g = 0, accel_y_g = 0, accel_z_g = 0;
  float accel_total_g = 0;
  float accel_total_g_filtered = 0;   // logging only
  float gyro_x_dps = 0, gyro_y_dps = 0, gyro_z_dps = 0;
  float mpu_temp_c = 0;
  bool  imu_reading_valid = false;

  // GPS
  double gps_lat = 0, gps_lon = 0;
  float  gps_alt_m = 0;
  uint8_t gps_sats = 0;
  bool    gps_fix = false;

  float battery_v = 0;

  // Pyro, by physical channel (0 = CH1, 1 = CH2)
  bool cont[2] = {false, false};
  uint8_t attempts[2] = {0, 0};
  bool gate[2] = {false, false};

  // Status
  bool sd_logging = false;
  bool lora_ok = false;
  uint32_t boot_count = 0;
  uint8_t reset_reason = 0;
  bool resumed = false;       // this boot continued a flight
  bool pulley_mode = false;
};

// What survives a reset (see Persist.h).
struct FlightRecord {
  uint32_t magic;
  uint32_t seq;
  uint8_t  state;
  uint8_t  attempts[2];
  uint8_t  pulley;
  uint16_t logIndex;       // 0 = no file yet
  float    groundPa;       // 0 = not measured
  float    gyroBias[3];
  float    accelBias[3];
  uint32_t checksum;
};

// Pressure ratio altitude: absolute against sea level, AGL against the ground.
inline float altitudeFromPressure(float pressurePa, float referencePa) {
  return 44330.0f * (1.0f - powf(pressurePa / referencePa, 0.19029495f));
}
