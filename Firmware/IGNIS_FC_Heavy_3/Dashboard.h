/*
  ================================================================
  IGNIS v2 Flight Computer — Dashboard.h
  Periodic serial status block: sensors, GPS, telemetry, pyro, SD, power.

  This is purely a serial print — it does not affect the FSM, sensor
  loop, or logging. Include LAST in IGNIS_FC.ino: it reads static state
  owned by Sensors.h / DataLogger.h / Telemetry.h. Arduino builds the
  whole sketch as one translation unit, so these `static` globals from
  other headers are visible here as long as this file is included after
  them (already the case — see IGNIS_FC.ino include order).

  Call updateDashboard(fd, millis()) once per main loop() iteration; it
  self-throttles to DASHBOARD_INTERVAL_MS.
  ================================================================
*/

#pragma once
#include <Arduino.h>
#include "Config.h"
#include "FlightData.h"

static unsigned long lastDashboardMs = 0;

static void printDashboard(const FlightData& d) {
  unsigned long now = millis();

  Serial.println();
  Serial.println(F("============================================================"));
  Serial.printf( " IGNIS v2  |  STATE: %-16s  |  t+%lu ms\n",
                 flightStateName(d.state), d.timestamp_ms);
  Serial.println(F("------------------------------------------------------------"));

  Serial.printf(" BARO   AGL: %8.2f m   ABS: %8.2f m   T: %6.2f C   [%s]  ground-cal:%s\n",
                d.agl_m, d.baro_alt_m, d.baro_temp_c,
                d.baro_reading_valid ? "OK" : "STALE",
                groundPressureCaptured ? "done" : "waiting");

  Serial.printf(" IMU    accel X:%6.2f Y:%6.2f Z:%6.2f |%6.2f|g (filt:%6.2f)  gyro X:%7.1f Y:%7.1f Z:%7.1f dps  T:%5.1fC  [%s]\n",
                d.accel_x_g, d.accel_y_g, d.accel_z_g, d.accel_total_g, d.accel_total_g_filtered,
                d.gyro_x_dps, d.gyro_y_dps, d.gyro_z_dps, d.mpu_temp_c,
                d.imu_reading_valid ? "OK" : "STALE");

  Serial.printf(" SHT40  T: %6.2f C   RH: %5.1f %%              [%s]\n",
                d.sht_temp_c, d.humidity_pct, shtOk ? "OK" : "FAIL");

  if (d.gps_fix) {
    Serial.printf(" GPS    FIX  sats:%2u  lat:%10.6f  lon:%11.6f  alt:%8.2f m\n",
                  d.gps_sats, d.gps_lat, d.gps_lon, d.gps_alt_m);
  } else {
    Serial.printf(" GPS    NO FIX  sats:%2u\n", d.gps_sats);
  }

  Serial.printf(" PWR    battery: %5.2f V\n", d.battery_v);

  unsigned long sinceTxMs = loraOk ? (now - lastTxMs) : 0;
  Serial.printf(" LORA   %-8s  last TX: %-4s  %4lums ago  (#%lu)  RSSI/SNR: see ground station (TX-only here)\n",
                loraOk ? "OK" : "DISABLED",
                (loraOk && txCount > 0) ? (lastTxOk ? "OK" : "FAIL") : "-",
                sinceTxMs, (unsigned long)txCount);

  Serial.printf(" SD     %-8s  file: %s\n",
                sdReady ? "LOGGING" : "OFF", sdReady ? currentLogPath : "-");

  Serial.printf(" PYRO   CH1(drogue) cont:%-4s fired:%-3s   |   CH2(main) cont:%-4s fired:%-3s\n",
                d.pyro1_continuity ? "OK" : "OPEN", d.pyro1_fired ? "YES" : "no",
                d.pyro2_continuity ? "OK" : "OPEN", d.pyro2_fired ? "YES" : "no");

  Serial.println(F("============================================================"));
}

// Call once per loop() — self-throttled to DASHBOARD_INTERVAL_MS.
static void updateDashboard(const FlightData& d, unsigned long now) {
  if (now - lastDashboardMs >= DASHBOARD_INTERVAL_MS) {
    lastDashboardMs = now;
    printDashboard(d);
  }
}
