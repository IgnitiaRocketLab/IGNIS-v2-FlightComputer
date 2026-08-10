/*
  ================================================================
  IGNIS v2 Flight Computer — DataLogger.h
  SD card CSV logger. Same design as the standalone version you
  already have, adapted to log the shared FlightData struct directly
  so nothing has to be duplicated/kept in sync between modules.

  Pin map (CONFIRMED from schematic):
    SD_MOSI -> IO11, SD_MISO -> IO13, SD_SCK -> IO12,
    SD_CS -> IO42, SD_DETECT -> IO41 (assumed active-LOW = card present)
  ================================================================
*/

#pragma once
#include <SPI.h>
#include <SD.h>
#include "Config.h"
#include "FlightData.h"

#define SD_DETECT_ACTIVE_LOW true
// Dropped from 25MHz to 4MHz: if a trace on this bus is electrically
// marginal (nicked, partially bridged — a real possibility given this
// board's documented I2C solder-joint issues, and the SD bus is on the
// same PCB) rather than fully open/shorted, a slower clock is
// meaningfully more tolerant of poor signal integrity and may be the
// difference between a clean failure and a bus hang. This does NOT fix
// a genuine short or open trace — it only helps if the fault is
// marginal/high-impedance. If logging still fails at 4MHz, the problem
// is downstream of what a clock-speed change can address.
#define SD_SPI_FREQ_HZ         4000000
#define CSV_ROW_MAX_LEN         360

// Shared bus note: SD and RFM95W share SNS_SPI_MISO/MOSI/SCK (confirmed on
// schematic, R24-27 pull-ups feed both). The installed RadioHead build's
// RHHardwareSPI has NO constructor that accepts a custom SPIClass instance
// (only Frequency/BitOrder/DataMode) — so instead of a separate sdSPI
// object, we use Arduino's global default `SPI` object for BOTH SD and the
// radio. RH_RF95's default constructor already wraps this same global SPI
// internally, so as long as SPI.begin() is called once with our pins
// before either peripheral is used, both work over the same bus with their
// own CS pins. See Telemetry.h for the RF95 side of this.

static File   logFile;
static char   csvRowBuf[CSV_ROW_MAX_LEN];
static char   currentLogPath[32] = {0};
static bool   sdReady = false;
static bool   sdSessionEnded = false;  // true after closeLog() — stops maintainSDConnection() from re-mounting post-landing
static unsigned long lastLogFlushMs = 0;
static unsigned long lastMountAttemptMs = 0;

const char CSV_HEADER[] =
  "timestamp_ms,state,"
  "pressure_pa,baro_alt_m,agl_m,baro_temp_c,baro_valid,"
  "sht_temp_c,humidity_pct,"
  "accel_x_g,accel_y_g,accel_z_g,accel_total_g,accel_total_g_filtered,gyro_x_dps,gyro_y_dps,gyro_z_dps,mpu_temp_c,imu_valid,"
  "gps_lat,gps_lon,gps_alt_m,gps_sats,gps_fix,"
  "battery_v,rssi_dbm,snr_db,"
  "pyro1_cont,pyro2_cont,pyro1_fired,pyro2_fired";

static bool isCardPresent() {
  int level = digitalRead(SD_DETECT_PIN);
  return SD_DETECT_ACTIVE_LOW ? (level == LOW) : (level == HIGH);
}

static bool findNextLogPath(char* outPath, size_t outLen) {
  for (int i = 0; i < 1000; i++) {
    snprintf(outPath, outLen, "/FLIGHT%03d.CSV", i);
    if (!SD.exists(outPath)) return true;
  }
  return false;
}

// Attempts a mount unconditionally — SD_DETECT is logged for visibility
// but does NOT gate the attempt. This protects against SD_DETECT being
// wrong (e.g. a card seated but not registering as present, or a bad
// connection on that specific net) — we just try the real mount and
// let it succeed or fail on its own. It does NOT protect against
// SD.begin() hanging on a genuinely damaged SPI bus; that's a hardware
// fault no software retry can route around. If the board resets near a
// mount attempt, that's the bus, not this logic — go check the trace.
static bool attemptSDMount() {
  Serial.printf("[SD] SD_DETECT reads: %s (informational only, not gating)\n",
                isCardPresent() ? "CARD PRESENT" : "NO CARD");

  if (!SD.begin(SD_CS_PIN, SPI, SD_SPI_FREQ_HZ)) {
    Serial.println("[SD] SD.begin() failed — continuing without SD logging.");
    return false;
  }

  if (SD.cardType() == CARD_NONE) {
    Serial.println("[SD] Card type NONE — continuing without SD logging.");
    return false;
  }

  if (!findNextLogPath(currentLogPath, sizeof(currentLogPath))) {
    Serial.println("[SD] Could not allocate a log filename.");
    return false;
  }

  logFile = SD.open(currentLogPath, FILE_WRITE);
  if (!logFile) {
    Serial.printf("[SD] Failed to create %s\n", currentLogPath);
    return false;
  }

  logFile.println(CSV_HEADER);
  logFile.flush();
  lastLogFlushMs = millis();
  Serial.printf("[SD] Logging to %s\n", currentLogPath);
  return true;
}

static bool initDataLogger() {
  pinMode(SD_DETECT_PIN, INPUT); // external pull-up already on PCB (R28)

  // IMPORTANT: this bus is shared with the RFM95W (confirmed on schematic —
  // SNS_SPI_MISO/MOSI/SCK feed both the SD slot and the LoRa module, R24-27
  // pull-ups). SPI.begin() MUST run unconditionally, even if no SD card is
  // present, or Telemetry.h's rf95.init() will silently fail because the
  // SPI peripheral was never attached to these pins. Do NOT move this call
  // after the card-present check again.
  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);

  sdReady = attemptSDMount();
  lastMountAttemptMs = millis();
  return sdReady;
}

// Call once per loop() iteration. No-op if already logging, if the
// session has been intentionally ended (post-landing, see closeLog()),
// or if flight has actually started (see below for why).
//
// SAFETY NOTE: SD.begin() with no card physically present does NOT
// fail fast — the SD library's internal command handshake (CMD0/CMD8/
// ACMD41) retries waiting for a response that never comes, and the
// whole sequence blocks for ~1.8-2 SECONDS before giving up. That's
// tolerable on the pad (costs you a stale dashboard for 2s) but NOT
// once flying — a 2s stall during BOOST/COAST could directly delay
// apogee/main-deploy detection. So retries are gated on flight state:
// only attempted at/before STATE_ARMED, never once STATE_BOOST+.
static void maintainSDConnection(FlightState_t currentState) {
  if (sdReady || sdSessionEnded) return;
  if (currentState > STATE_ARMED) return; // already flying — don't risk the blocking stall
  unsigned long now = millis();
  if (now - lastMountAttemptMs < SD_MOUNT_RETRY_INTERVAL_MS) return;
  lastMountAttemptMs = now;
  Serial.println("[SD] Retry mount attempt...");
  sdReady = attemptSDMount();
}

static void buildCSVRow(const FlightData& d, char* buf, size_t bufLen) {
  snprintf(buf, bufLen,
    "%lu,%u,"
    "%.1f,%.2f,%.2f,%.2f,%d,"
    "%.2f,%.2f,"
    "%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%d,"
    "%.6f,%.6f,%.2f,%u,%d,"
    "%.2f,%d,%.1f,"
    "%d,%d,%d,%d",
    d.timestamp_ms, d.state,
    d.pressure_pa, d.baro_alt_m, d.agl_m, d.baro_temp_c, d.baro_reading_valid ? 1 : 0,
    d.sht_temp_c, d.humidity_pct,
    d.accel_x_g, d.accel_y_g, d.accel_z_g, d.accel_total_g, d.accel_total_g_filtered,
    d.gyro_x_dps, d.gyro_y_dps, d.gyro_z_dps, d.mpu_temp_c, d.imu_reading_valid ? 1 : 0,
    d.gps_lat, d.gps_lon, d.gps_alt_m, d.gps_sats, d.gps_fix ? 1 : 0,
    d.battery_v, d.rssi_dbm, d.snr_db,
    d.pyro1_continuity ? 1 : 0, d.pyro2_continuity ? 1 : 0,
    d.pyro1_fired ? 1 : 0, d.pyro2_fired ? 1 : 0
  );
}

// forceFlush: pass true on state transitions / pyro events.
static bool logFlightData(const FlightData& d, bool forceFlush = false) {
  if (!sdReady || !logFile) return false;

  buildCSVRow(d, csvRowBuf, sizeof(csvRowBuf));
  logFile.println(csvRowBuf);

  unsigned long now = millis();
  if (forceFlush || (now - lastLogFlushMs >= LOG_FLUSH_INTERVAL_MS)) {
    logFile.flush();
    lastLogFlushMs = now;
  }
  return true;
}

static void closeLog() {
  if (sdReady && logFile) {
    logFile.flush();
    logFile.close();
    sdReady = false;
  }
  sdSessionEnded = true;
}
