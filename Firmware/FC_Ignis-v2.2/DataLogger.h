// =============================================================================
// IGNIS v2.2 Flight Computer: DataLogger.h
// One CSV per flight: /FLIGHTnnn.CSV. After an in-flight reset the same file is
// reopened and appended to. Never closed: after landing it logs at 1 Hz.
// The first columns are the v2.2 ones, new columns are at the end.
// =============================================================================
#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include "Config.h"
#include "FlightData.h"
#include "FlightLogic.h"

static File     logFile;
static char     currentLogPath[24] = "";
static uint32_t lastLogFlushMs = 0;
static uint32_t lastMountAttemptMs = 0;
static uint32_t lastLandedLogMs = 0;

static const char CSV_HEADER[] =
  "timestamp_ms,state,"
  "pressure_pa,baro_alt_m,agl_m,baro_temp_c,baro_valid,"
  "sht_temp_c,humidity_pct,"
  "accel_x_g,accel_y_g,accel_z_g,accel_total_g,accel_total_g_filtered,gyro_x_dps,gyro_y_dps,gyro_z_dps,mpu_temp_c,imu_valid,"
  "gps_lat,gps_lon,gps_alt_m,gps_sats,gps_fix,"
  "battery_v,rssi_dbm,snr_db,"
  "pyro1_cont,pyro2_cont,pyro1_fired,pyro2_fired,"
  "boot,reset_reason,max_agl_m,baro_vel_mps,attempts1,attempts2,gate1,gate2,lora_ok,pulley";

static bool loggerOpen() {
  if (!SD.begin(SD_CS_PIN, SPI, SD_SPI_FREQ_HZ) || SD.cardType() == CARD_NONE) {
    SD.end();
    return false;
  }
  if (record.logIndex == 0) {              // logIndex n means FLIGHT(n-1).CSV
    for (uint16_t i = 0; i < 1000; i++) {
      snprintf(currentLogPath, sizeof(currentLogPath), "/FLIGHT%03u.CSV", i);
      if (!SD.exists(currentLogPath)) { record.logIndex = i + 1; break; }
    }
    if (record.logIndex == 0) return false;
    hwSaveFlight();
  }
  snprintf(currentLogPath, sizeof(currentLogPath), "/FLIGHT%03u.CSV", record.logIndex - 1);
  logFile = SD.open(currentLogPath, FILE_APPEND);
  if (!logFile) return false;
  if (logFile.size() == 0) logFile.println(CSV_HEADER);
  logFile.flush();
  Serial.printf("[SD] logging to %s\n", currentLogPath);
  return true;
}

static void loggerBegin(FlightData& d) {
  pinMode(SD_DETECT_PIN, INPUT);
  Serial.printf("[SD] SD_DETECT=%d (informational)\n", digitalRead(SD_DETECT_PIN));
  d.sd_logging = loggerOpen();
  lastMountAttemptMs = millis();
}

// Pad only: SD.begin() blocks ~2 s when there is no card.
static void loggerMaintain(FlightData& d) {
  if (d.sd_logging || d.state > STATE_ARMED || millis() - lastMountAttemptMs < SD_MOUNT_RETRY_MS) return;
  lastMountAttemptMs = millis();
  d.sd_logging = loggerOpen();
}

static void loggerWrite(FlightData& d, bool forceFlush) {
  if (!d.sd_logging) return;
  const uint32_t now = d.timestamp_ms;
  if (d.state == STATE_LANDED) {
    if (now - lastLandedLogMs < LOG_LANDED_MS) return;
    lastLandedLogMs = now;
  }
  size_t n = logFile.printf(
    "%lu,%u,"
    "%.1f,%.2f,%.2f,%.2f,%d,"
    "nan,nan,"
    "%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%d,"
    "%.6f,%.6f,%.2f,%u,%d,"
    "%.2f,0,0.0,"
    "%d,%d,%d,%d,"
    "%lu,%s,%.2f,%.2f,%u,%u,%d,%d,%d,%d\n",
    (unsigned long)now, d.state,
    d.pressure_pa, d.baro_alt_m, d.agl_m, d.baro_temp_c, d.baro_reading_valid,
    d.accel_x_g, d.accel_y_g, d.accel_z_g, d.accel_total_g, d.accel_total_g_filtered,
    d.gyro_x_dps, d.gyro_y_dps, d.gyro_z_dps, d.mpu_temp_c, d.imu_reading_valid,
    d.gps_lat, d.gps_lon, d.gps_alt_m, d.gps_sats, d.gps_fix,
    d.battery_v,
    d.cont[0], d.cont[1], d.attempts[0] > 0, d.attempts[1] > 0,
    (unsigned long)d.boot_count, resetReasonName(d.reset_reason), d.max_agl_m, d.baro_vel_mps,
    d.attempts[0], d.attempts[1], d.gate[0], d.gate[1], d.lora_ok, d.pulley_mode);
  if (n == 0) {
    logFile.close();
    d.sd_logging = false;
    Serial.println("[SD] write failed");
    return;
  }
  bool armedOrFlying = d.state >= STATE_ARMED && d.state <= STATE_MAIN_DESCENT;
  uint32_t every = pyroWindowOpen(now) ? LOG_FLUSH_PYRO_MS
                 : armedOrFlying ? LOG_FLUSH_FLIGHT_MS : LOG_FLUSH_MS;
  if (forceFlush || now - lastLogFlushMs >= every) {
    logFile.flush();
    lastLogFlushMs = now;
  }
}
