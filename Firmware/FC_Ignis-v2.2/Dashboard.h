// =============================================================================
// IGNIS v2.2 Flight Computer: Dashboard.h
// Serial status block, on the pad and after landing only: nobody reads it in
// flight and printing costs loop time.
// =============================================================================
#pragma once
#include <Arduino.h>
#include "Config.h"
#include "FlightData.h"
#include "StatusIndicator.h"
#include "Sensors.h"

static void updateDashboard(const FlightData& d, uint32_t now) {
  static uint32_t lastMs = 0;
  if (d.state > STATE_ARMED && d.state != STATE_LANDED) return;
  if (now - lastMs < DASHBOARD_INTERVAL_MS) return;
  lastMs = now;

  const char* alarm = padCheck(d, mpuOk, bmpOk);
  Serial.printf("\n IGNIS  %s%s  |  %s%s\n", d.pulley_mode ? "PULLEY " : "", flightStateName(d.state),
                d.state == STATE_LANDED ? "" : alarm ? "ALARM: " : "READY",
                d.state == STATE_LANDED || !alarm ? "" : alarm);
  Serial.printf(" BARO  AGL %.2f m  %.0f Pa  %.1f C  [%s]\n", d.agl_m, d.pressure_pa, d.baro_temp_c,
                d.baro_reading_valid ? "OK" : "STALE");
  Serial.printf(" IMU   %.2f %.2f %.2f |%.2f| g  [%s]\n", d.accel_x_g, d.accel_y_g, d.accel_z_g,
                d.accel_total_g, d.imu_reading_valid ? "OK" : "STALE");
  Serial.printf(" GPS   %s  sats %u  %.6f, %.6f\n", d.gps_fix ? "FIX" : "no fix", d.gps_sats,
                d.gps_lat, d.gps_lon);
  Serial.printf(" PWR   %.2f V  |  SD %d  LoRa %d\n", d.battery_v, d.sd_logging, d.lora_ok);
  Serial.printf(" PYRO  CH1 cont %d att %u  |  CH2 cont %d att %u  (drogue CH%d, main CH%d)\n",
                d.cont[0], d.attempts[0], d.cont[1], d.attempts[1],
                PYRO_DROGUE_CH + 1, PYRO_MAIN_CH + 1);
}
