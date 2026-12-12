// =============================================================================
// IGNIS v2.2 Flight Computer: Telemetry.h
// RFM95W downlink: 915 MHz, SF9, BW 125 kHz, CR 4/5, sync 0x12, CRC on.
// Same bytes on air as v2.2: the 4-byte RadioHead header, then the 98-byte
// TelemetryPacket, so the existing ground station needs no change.
//
// Uses the "LoRa" library instead of RadioHead: nothing touches the shared SPI
// bus from an interrupt while the SD card is using it, and sending never blocks.
// =============================================================================
#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include "Config.h"
#include "FlightData.h"

struct __attribute__((packed)) TelemetryPacket {
  uint32_t seq;
  uint32_t timestamp_ms;
  uint8_t  state;
  float    pressure_pa;
  float    baro_alt_m;
  float    agl_m;
  float    baro_temp_c;
  uint8_t  baro_valid;
  float    sht_temp_c;       // no SHT40 on v2.2: NaN
  float    humidity_pct;     // NaN
  float    accel_x_g;
  float    accel_y_g;
  float    accel_z_g;
  float    accel_total_g;
  float    gyro_x_dps;
  float    gyro_y_dps;
  float    gyro_z_dps;
  float    mpu_temp_c;
  uint8_t  imu_valid;
  double   gps_lat;
  double   gps_lon;
  float    gps_alt_m;
  uint8_t  gps_sats;
  uint8_t  gps_fix;
  float    battery_v;
  uint8_t  pyro1_continuity;
  uint8_t  pyro2_continuity;
  uint8_t  pyro1_fired;
  uint8_t  pyro2_fired;
  uint8_t  sd_logging;
};
static_assert(sizeof(TelemetryPacket) == 98, "the ground station expects 98 bytes");

static uint32_t txSeq = 0;
static uint32_t txBusySinceMs = 0;

static void telemetryBegin(FlightData& d) {
  LoRa.setPins(RFM95_CS_PIN, RFM95_RST_PIN, RFM95_DIO0_PIN);
  LoRa.setSPI(SPI);
  LoRa.setSPIFrequency(LORA_SPI_HZ);
  d.lora_ok = LoRa.begin(LORA_FREQ_HZ);
  if (!d.lora_ok) return;
  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(LORA_BW_HZ);
  LoRa.setCodingRate4(LORA_CR_DENOM);
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.setPreambleLength(LORA_PREAMBLE);
  LoRa.setTxPower(LORA_TX_POWER_DBM, PA_OUTPUT_PA_BOOST_PIN);
  LoRa.enableCrc();
  LoRa.idle();
}

static void telemetrySend(const FlightData& d) {
  if (!d.lora_ok) return;
  if (!LoRa.beginPacket()) {                       // previous packet still on air
    if (txBusySinceMs == 0) txBusySinceMs = millis();
    else if (millis() - txBusySinceMs > LORA_TX_STUCK_MS) { LoRa.idle(); txBusySinceMs = 0; }
    return;
  }
  txBusySinceMs = 0;

  TelemetryPacket p{};
  p.seq = txSeq++;
  p.timestamp_ms = d.timestamp_ms;
  p.state = d.state;
  p.pressure_pa = d.pressure_pa;
  p.baro_alt_m = d.baro_alt_m;
  p.agl_m = d.agl_m;
  p.baro_temp_c = d.baro_temp_c;
  p.baro_valid = d.baro_reading_valid;
  p.sht_temp_c = NAN;
  p.humidity_pct = NAN;
  p.accel_x_g = d.accel_x_g;
  p.accel_y_g = d.accel_y_g;
  p.accel_z_g = d.accel_z_g;
  p.accel_total_g = d.accel_total_g;
  p.gyro_x_dps = d.gyro_x_dps;
  p.gyro_y_dps = d.gyro_y_dps;
  p.gyro_z_dps = d.gyro_z_dps;
  p.mpu_temp_c = d.mpu_temp_c;
  p.imu_valid = d.imu_reading_valid;
  p.gps_lat = d.gps_lat;
  p.gps_lon = d.gps_lon;
  p.gps_alt_m = d.gps_alt_m;
  p.gps_sats = d.gps_sats;
  p.gps_fix = d.gps_fix;
  p.battery_v = d.battery_v;
  p.pyro1_continuity = d.cont[0];
  p.pyro2_continuity = d.cont[1];
  p.pyro1_fired = d.attempts[0] > 0;
  p.pyro2_fired = d.attempts[1] > 0;
  p.sd_logging = d.sd_logging;

  static const uint8_t header[4] = {0xFF, 0xFF, 0x00, 0x00};   // to, from, id, flags
  LoRa.write(header, sizeof(header));
  LoRa.write((const uint8_t*)&p, sizeof(p));
  LoRa.endPacket(true);                            // returns at once
}
