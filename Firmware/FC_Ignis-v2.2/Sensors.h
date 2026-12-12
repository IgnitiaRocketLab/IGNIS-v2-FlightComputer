// =============================================================================
// IGNIS v2.2 Flight Computer: Sensors.h
// BMP180 and MPU6050 register drivers, GPS, battery, continuity.
// (v2.2 removed the SHT40, so it is gone from the code too.)
//
// Every read reports whether it worked. A failed read keeps the last good value
// and clears the *_valid flag, so a bad transfer never reaches the flight logic
// as a believable number.
//
// The I2C lines are preconditioned before Wire.begin() (BMP180 CSB problem on
// this hardware) and recovered if a slave holds SDA low.
// =============================================================================
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <TinyGPSPlus.h>
#include "Config.h"
#include "FlightData.h"

static TinyGPSPlus    gps;
static HardwareSerial gpsSerial(1);

static bool mpuOk = false;
static bool bmpOk = false;

static float gyroBias[3]  = {0, 0, 0};
static float accelBias[3] = {0, 0, 0};

// ---------------------------------------------------------------- I2C
static bool i2cWrite8(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static bool i2cRead(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

static void i2cPrecondition() {
  pinMode(I2C_SDA_PIN, OUTPUT);
  pinMode(I2C_SCL_PIN, OUTPUT);
  digitalWrite(I2C_SDA_PIN, HIGH);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delay(10);
  pinMode(I2C_SDA_PIN, INPUT);
  pinMode(I2C_SCL_PIN, INPUT);
  delay(10);
}

static void i2cRecoverBus() {
  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, OUTPUT);
  for (int i = 0; i < 9 && digitalRead(I2C_SDA_PIN) == LOW; i++) {
    digitalWrite(I2C_SCL_PIN, LOW);
    delayMicroseconds(10);
    digitalWrite(I2C_SCL_PIN, HIGH);
    delayMicroseconds(10);
  }
  pinMode(I2C_SCL_PIN, INPUT_PULLUP);
  delay(2);
}

static void i2cStart() {
  i2cRecoverBus();
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
}

// ---------------------------------------------------------------- BMP180
static int16_t  bmpAC1, bmpAC2, bmpAC3, bmpB1, bmpB2, bmpMB, bmpMC, bmpMD;
static uint16_t bmpAC4, bmpAC5, bmpAC6;
static int32_t  bmpB5 = 0;
static uint32_t bmpLastTempMs = 0;
static bool     bmpHaveTemp = false;

static bool bmpBegin() {
  uint8_t id = 0;
  if (!i2cRead(BMP180_ADDR, 0xD0, &id, 1) || id != 0x55) {
    Serial.printf("[BMP180] not detected (ID 0x%02X)\n", id);
    return false;
  }
  uint8_t c[22];
  if (!i2cRead(BMP180_ADDR, 0xAA, c, 22)) return false;
  for (int i = 0; i < 22; i += 2) {                 // datasheet: never 0x0000 or 0xFFFF
    uint16_t w = (c[i] << 8) | c[i + 1];
    if (w == 0x0000 || w == 0xFFFF) {
      Serial.println("[BMP180] bad calibration data");
      return false;
    }
  }
  auto s16 = [&](int i) { return (int16_t)((c[i] << 8) | c[i + 1]); };
  bmpAC1 = s16(0);  bmpAC2 = s16(2);  bmpAC3 = s16(4);
  bmpAC4 = (uint16_t)s16(6); bmpAC5 = (uint16_t)s16(8); bmpAC6 = (uint16_t)s16(10);
  bmpB1 = s16(12);  bmpB2 = s16(14);  bmpMB = s16(16);  bmpMC = s16(18);  bmpMD = s16(20);
  return true;
}

static bool bmpReadTemperature(float& tempC) {
  uint8_t b[2];
  if (!i2cWrite8(BMP180_ADDR, 0xF4, 0x2E)) return false;
  delay(5);
  if (!i2cRead(BMP180_ADDR, 0xF6, b, 2)) return false;
  int32_t ut = (b[0] << 8) | b[1];
  if (ut == 0 || ut == 0xFFFF) return false;
  int32_t x1 = ((ut - (int32_t)bmpAC6) * (int32_t)bmpAC5) >> 15;
  int32_t den = x1 + (int32_t)bmpMD;
  if (den == 0) return false;
  int32_t x2 = ((int32_t)bmpMC << 11) / den;
  float t = ((x1 + x2 + 8) >> 4) / 10.0f;
  if (t < -40.0f || t > 85.0f) return false;
  bmpB5 = x1 + x2;
  tempC = t;
  return true;
}

static bool bmpReadPressure(float& pressurePa) {
  const uint8_t oss = BMP180_OSS;
  uint8_t b[3];
  if (!i2cWrite8(BMP180_ADDR, 0xF4, 0x34 + (oss << 6))) return false;
  delay(2 + (3 << oss));
  if (!i2cRead(BMP180_ADDR, 0xF6, b, 3)) return false;
  int32_t up = (((int32_t)b[0] << 16) | ((int32_t)b[1] << 8) | b[2]) >> (8 - oss);

  int32_t b6 = bmpB5 - 4000;
  int32_t x1 = ((int32_t)bmpB2 * ((b6 * b6) >> 12)) >> 11;
  int32_t x2 = ((int32_t)bmpAC2 * b6) >> 11;
  int32_t x3 = x1 + x2;
  int32_t b3 = ((((int32_t)bmpAC1 * 4 + x3) << oss) + 2) / 4;
  x1 = ((int32_t)bmpAC3 * b6) >> 13;
  x2 = ((int32_t)bmpB1 * ((b6 * b6) >> 12)) >> 16;
  x3 = ((x1 + x2) + 2) >> 2;
  uint32_t b4 = ((uint32_t)bmpAC4 * (uint32_t)(x3 + 32768)) >> 15;
  if (b4 == 0) return false;
  uint32_t b7 = ((uint32_t)up - b3) * (uint32_t)(50000UL >> oss);
  int32_t p = (b7 < 0x80000000UL) ? (int32_t)((b7 * 2) / b4) : (int32_t)((b7 / b4) * 2);
  x1 = (p >> 8) * (p >> 8);
  x1 = (x1 * 3038) >> 16;
  x2 = (-7357 * p) >> 16;
  p += (x1 + x2 + 3791) >> 4;

  if (p < 30000 || p > 110000) return false;
  pressurePa = (float)p;
  return true;
}

// ---------------------------------------------------------------- MPU6050
// +/-16 g, +/-500 dps, DLPF ~21 Hz (unchanged from v2.2)
#define MPU_ACCEL_LSB_PER_G   2048.0f
#define MPU_GYRO_LSB_PER_DPS    65.5f

static bool mpuBegin() {
  uint8_t who = 0;
  if (!i2cRead(MPU6050_ADDR, 0x75, &who, 1)) return false;
  if (who != 0x68) Serial.printf("[IMU] WHO_AM_I 0x%02X (clone?), continuing\n", who);
  if (!i2cWrite8(MPU6050_ADDR, 0x6B, 0x01)) return false;
  delay(50);
  return i2cWrite8(MPU6050_ADDR, 0x1A, 4)
      && i2cWrite8(MPU6050_ADDR, 0x1B, 1 << 3)
      && i2cWrite8(MPU6050_ADDR, 0x1C, 3 << 3);
}

// Accel in g and gyro in dps, without bias correction.
static bool mpuReadRaw(float a[3], float g[3], float& tempC) {
  uint8_t b[14];
  if (!i2cRead(MPU6050_ADDR, 0x3B, b, 14)) return false;
  bool allOnes = true;
  for (int i = 0; i < 14; i++) allOnes &= (b[i] == 0xFF);
  if (allOnes) return false;                        // floating bus
  auto s16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  for (int i = 0; i < 3; i++) {
    a[i] = s16(2 * i) / MPU_ACCEL_LSB_PER_G;
    g[i] = s16(8 + 2 * i) / MPU_GYRO_LSB_PER_DPS;
  }
  tempC = s16(6) / 340.0f + 36.53f;
  return true;
}

// Board still, any orientation. Never run after an in-flight reset.
static void mpuCalibrateBias() {
  if (!mpuOk) return;
  float a[3], g[3], t;
  double pre[3] = {0, 0, 0};
  int n = 0;
  for (int i = 0; i < 30; i++) {
    if (mpuReadRaw(a, g, t)) { for (int k = 0; k < 3; k++) pre[k] += a[k]; n++; }
    delay(2);
  }
  if (n == 0) return;
  int axis = 0;
  for (int k = 1; k < 3; k++) if (fabs(pre[k]) > fabs(pre[axis])) axis = k;
  float target[3] = {0, 0, 0};
  target[axis] = pre[axis] >= 0 ? 1.0f : -1.0f;

  for (int k = 0; k < 3; k++) accelBias[k] = gyroBias[k] = 0;
  for (int iter = 0; iter < ACCEL_GYRO_CAL_MAX_ITERATIONS; iter++) {
    double sumA[3] = {0, 0, 0}, sumG[3] = {0, 0, 0};
    int valid = 0;
    for (int i = 0; i < ACCEL_GYRO_CAL_SAMPLES_PER_ITER; i++) {
      if (mpuReadRaw(a, g, t)) {
        for (int k = 0; k < 3; k++) { sumA[k] += a[k] - accelBias[k]; sumG[k] += g[k] - gyroBias[k]; }
        valid++;
      }
      delay(2);
    }
    if (valid == 0) continue;
    bool ok = true;
    for (int k = 0; k < 3; k++) {
      float errA = sumA[k] / valid - target[k];
      float errG = sumG[k] / valid;
      accelBias[k] += errA;
      gyroBias[k] += errG;
      ok = ok && fabsf(errA) <= ACCEL_CAL_DEADZONE_G && fabsf(errG) <= GYRO_CAL_DEADZONE_DPS;
    }
    if (ok) break;
  }
  Serial.printf("[IMU] bias: accel %.3f %.3f %.3f g | gyro %.2f %.2f %.2f dps\n",
                accelBias[0], accelBias[1], accelBias[2], gyroBias[0], gyroBias[1], gyroBias[2]);
}

// ---------------------------------------------------------------- public
static void sensorsBegin() {
  i2cPrecondition();
  i2cStart();
  mpuOk = mpuBegin();
  bmpOk = bmpBegin();
  analogSetAttenuation(ADC_11db);
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
}

static void pumpGPS() {
  while (gpsSerial.available() > 0) gps.encode(gpsSerial.read());
}

static void readBaro(FlightData& d) {
  bool ok = false;
  if (bmpOk) {
    if (!bmpHaveTemp || d.timestamp_ms - bmpLastTempMs >= BMP180_TEMP_EVERY_MS) {
      float t;
      bmpHaveTemp = bmpReadTemperature(t);
      if (bmpHaveTemp) { d.baro_temp_c = t; bmpLastTempMs = d.timestamp_ms; }
    }
    float p;
    if (bmpHaveTemp && bmpReadPressure(p)) {
      d.pressure_pa = p;
      d.baro_alt_m = altitudeFromPressure(p, SEA_LEVEL_PRESSURE_PA);
      ok = true;
    }
  }
  d.baro_reading_valid = ok;
}

static void readSensors(FlightData& d) {
  static uint8_t failTicks = 0;
  static uint32_t lastBmpTryMs = 0;
  d.timestamp_ms = millis();

  // A barometer that did not start at power-on gets another chance on the pad.
  if (!bmpOk && d.state <= STATE_ARMED && d.timestamp_ms - lastBmpTryMs >= BMP180_REINIT_MS) {
    lastBmpTryMs = d.timestamp_ms;
    bmpOk = bmpBegin();
  }
  readBaro(d);

  bool imuOk = false;
  if (mpuOk) {
    float a[3], g[3], t;
    if (mpuReadRaw(a, g, t)) {
      d.accel_x_g = a[0] - accelBias[0];
      d.accel_y_g = a[1] - accelBias[1];
      d.accel_z_g = a[2] - accelBias[2];
      d.accel_total_g = sqrtf(d.accel_x_g * d.accel_x_g + d.accel_y_g * d.accel_y_g +
                              d.accel_z_g * d.accel_z_g);
      d.accel_total_g_filtered = d.accel_total_g_filtered == 0
          ? d.accel_total_g
          : 0.2f * d.accel_total_g + 0.8f * d.accel_total_g_filtered;
      d.gyro_x_dps = g[0] - gyroBias[0];
      d.gyro_y_dps = g[1] - gyroBias[1];
      d.gyro_z_dps = g[2] - gyroBias[2];
      d.mpu_temp_c = t;
      imuOk = true;
    }
  }
  d.imu_reading_valid = imuOk;

  if ((bmpOk || mpuOk) && !d.baro_reading_valid && !imuOk) {
    if (++failTicks >= I2C_FAIL_RECOVERY) {
      failTicks = 0;
      Wire.end();
      i2cStart();
      Serial.println("[I2C] bus recovery");
    }
  } else {
    failTicks = 0;
  }

  pumpGPS();
  d.gps_fix = gps.location.isValid() && gps.location.age() < 3000;
  if (d.gps_fix) {                       // keeps the last position when the fix is lost
    d.gps_lat = gps.location.lat();
    d.gps_lon = gps.location.lng();
  }
  if (gps.altitude.isValid())   d.gps_alt_m = gps.altitude.meters();
  if (gps.satellites.isValid()) d.gps_sats  = gps.satellites.value();

  d.battery_v = analogReadMilliVolts(VBAT_MON_PIN) / 1000.0f / VBAT_DIVIDER_RATIO;
  d.cont[0] = digitalRead(PYRO1_CONT_PIN) == HIGH;
  d.cont[1] = digitalRead(PYRO2_CONT_PIN) == HIGH;
}
