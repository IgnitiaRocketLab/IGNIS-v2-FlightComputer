/*
  ================================================================
  IGNIS v2 Flight Computer — Config.h
  Ignitia Rocket Lab — LASC 2026 (Mission ID 22)
  ================================================================
  PSRAM RESERVED PINS — never assign these to anything, ever:
    IO35, IO36, IO37  (Octal PSRAM data/strapping)
    IO45 must float (strapping pin)

  Pins below marked CONFIRMED were read off your schematic images.
  Pins marked TODO are NOT in anything you've shared with me — they
  are wired to trigger a compile error until you fill them in from
  the schematic. This is deliberate, especially for the pyro pins.
  ================================================================
*/

#pragma once

// ---------------- CONFIRMED PINS (from schematic) ----------------
#define SD_MOSI_PIN       11   // net: SNS_SPI_MOSI
#define SD_MISO_PIN       13   // net: SNS_SPI_MISO
#define SD_SCK_PIN        12   // net: SNS_SPI_SCK
#define SD_CS_PIN         42   // net: SD_CS
#define SD_DETECT_PIN     41   // net: SD_DETECT

// CONFIRMED from full MCU pinout sheet (Microcontroller - ESP32-S3).
#define BUZZER_PIN        14   // net: BUZZER — also verified working standalone

// GPS UART pair — CONFIRMED pins from schematic, direction INFERRED from
// device-centric net naming convention (GPS_UART_TX = GPS module's own TX
// pin, GPS_UART_RX = GPS module's own RX pin — consistent with how
// RFM95W_CS/RFM95W_RESET etc. are named after the device side, not the
// ESP32 side). This means ESP32 RX = IO17, ESP32 TX = IO18 — the OPPOSITE
// of the previous placeholder. GPS is non-critical to flight logic
// (initSensors() doesn't require it), so verify on the bench: if no fix /
// no NMEA chatter, try swapping.
#define GPS_RX_PIN        17   // ESP32 RX <- GPS TX (net GPS_UART_TX)
#define GPS_TX_PIN        18   // ESP32 TX -> GPS RX (net GPS_UART_RX)

// ---------------- TODO PINS — fill in from schematic ----------------
#define I2C_SDA_PIN       21   // CONFIRMED: net SNS_I2C_SDA
#define I2C_SCL_PIN       38   // CONFIRMED: net SNS_I2C_SCL (NOT IO37 — verify against your board silk if unsure)

#define WS2812_DATA_PIN    6   // CONFIRMED: net WS2812B_DATA

#define PYRO1_FIRE_PIN     4   // CONFIRMED: net PYRO_CH1_GATE
#define PYRO2_FIRE_PIN     5   // CONFIRMED: net PYRO_CH2_GATE
#define PYRO1_CONT_PIN     1   // CONFIRMED: net PYRO_CH1_CONT (digital, opto per schematic)
#define PYRO2_CONT_PIN     2   // CONFIRMED: net PYRO_CH2_CONT

// NOT APPLICABLE on this hardware — CONFIRMED with Emilio: arming is
// purely physical, via the RBF pull-pin that cuts/restores battery power
// (ECS 7.2.2/9.1.6). There is no GPIO arm signal to read. By the time this
// firmware is running at all, the board is already live — see IGNIS_FC.ino,
// which now boots directly into STATE_ARMED at the end of setup() instead
// of polling a button that doesn't exist.

#define VBAT_MON_PIN       3   // CONFIRMED: net VBAT_MON

#define RFM95_CS_PIN      10   // CONFIRMED: net RFM95W_CS
#define RFM95_RST_PIN      8   // CONFIRMED: net RFM95W_RESET
#define RFM95_DIO0_PIN     7   // CONFIRMED: net RFM95W_INT
// CONFIRMED from schematic: RFM95W shares the SD SPI bus (SNS_SPI_MISO/
// MOSI/SCK, same nets/pull-ups R24-27 feed both the SD slot and the LoRa
// module) with its own CS pin. See DataLogger.h — SPI.begin() (the global
// SPI object) must run unconditionally regardless of SD card presence.
#define RFM95_SHARES_SD_SPI_BUS  true

// NOT WIRED INTO FIRMWARE YET — present on schematic, unused by this code:
//   MPU6050_INT -> IO9   (interrupt-driven IMU reads instead of polling)
//   FIX_GPS     -> IO35  *** CONFLICT: IO35 is a reserved Octal PSRAM pin
//                          on your N16R8 module. Do NOT connect/use this
//                          until you've confirmed with the schematic
//                          author whether this net actually needs moving. ***
//   BOOT        -> IO0   (standard strapping pin, not a general GPIO here)

#if (I2C_SDA_PIN < 0) || (I2C_SCL_PIN < 0)
#error "Config.h: set I2C_SDA_PIN / I2C_SCL_PIN from your schematic before compiling."
#endif
#if (WS2812_DATA_PIN < 0)
#error "Config.h: set WS2812_DATA_PIN from your schematic before compiling."
#endif
#if (PYRO1_FIRE_PIN < 0) || (PYRO2_FIRE_PIN < 0) || (PYRO1_CONT_PIN < 0) || (PYRO2_CONT_PIN < 0)
#error "Config.h: pyro pins are NOT SET. Confirm every pyro pin against the schematic yourself before compiling — this is not something to guess."
#endif
#if (VBAT_MON_PIN < 0)
#error "Config.h: set VBAT_MON_PIN from your schematic before compiling."
#endif
#if (RFM95_CS_PIN < 0) || (RFM95_RST_PIN < 0) || (RFM95_DIO0_PIN < 0)
#error "Config.h: set RFM95_CS_PIN / RFM95_RST_PIN / RFM95_DIO0_PIN from your schematic before compiling."
#endif

// ---------------- I2C addresses ----------------
#define MPU6050_ADDR      0x68   // AD0 tied GND
#define BMP180_ADDR       0x77
// SHT40 uses its library's default address (0x44) — no manual addr needed.

// ---------------- BMP180 raw-register driver ----------------
// Absolute altitude reference. AGL is NOT affected by this — AGL is now
// computed directly from the pressure ratio against a measured ground
// pressure (see FlightState.h), not from this constant. This only
// affects the logged/telemetered *absolute* altitude field. Update for
// launch-day QNH if that number needs to mean something to you.
#define SEA_LEVEL_PRESSURE_PA   101325.0f

// Oversampling trades read latency for resolution (datasheet approx.):
// OSS0 ~4.5ms, OSS1 ~7.5ms, OSS2 ~13.5ms, OSS3 ~25.5ms per pressure read.
// A single BMP180 read at OSS3 (~26ms) alone exceeds our 20ms sensor-loop
// budget, so we adapt: max precision while sitting on the pad (not time
// critical), faster/lower-latency once flying (apogee timing IS time
// critical, and the added resolution from OSS3 doesn't meaningfully
// improve a monotonic-falling trend detector the way lower latency does).
#define BMP180_OSS_IDLE          3   // PAD_IDLE / ARMED — ultra-high-res
#define BMP180_OSS_FLIGHT        1   // BOOST and beyond — high-res, ~8ms
#define GROUND_PRESSURE_CAL_SAMPLES  20   // valid (non-corrupt) samples averaged for ground reference

// ---------------- MPU6050 raw-register driver ----------------
// Accel+gyro bias calibration at boot, board assumed stationary
// (consistent with the existing ground-pressure-capture assumption).
// Iterative convergence (see mpuCalibrateBias() in Sensors.h) rather
// than a single pass — deadzones are in physical units, scaled to
// whatever range the sensor is actually configured for.
#define ACCEL_GYRO_CAL_MAX_ITERATIONS     8
#define ACCEL_GYRO_CAL_SAMPLES_PER_ITER  100
#define ACCEL_CAL_DEADZONE_G            0.01f   // ~10 mg
#define GYRO_CAL_DEADZONE_DPS           0.05f

// ---------------- LoRa (rocket FC link) ----------------
#define LORA_FREQ_MHZ     915.0
#define LORA_SYNC_WORD    0x12
#define LORA_SF           9
#define LORA_BW_KHZ       125.0
#define LORA_CR_DENOM     5      // 4/5
#define LORA_TX_POWER_DBM 17     // PA_BOOST

// ---------------- Power ----------------
#define VBAT_DIVIDER_RATIO   0.3007f   // per R5=43k substitution
#define ADC_REF_V             3.3f
#define ADC_MAX_COUNTS        4095.0f  // 12-bit ADC

// ---------------- Flight profile constants ----------------
// From the Rocket Challenge brief: target apogee 1000 m AGL, drogue at
// apogee, main at 450 m AGL via Tender Descender, T/W 15.9:1.
#define TARGET_APOGEE_M         1000.0f
#define MAIN_DEPLOY_ALT_AGL_M    450.0f

// Boost detection: T/W 15.9:1 implies high sustained accel at liftoff.
// 3g threshold is comfortably above ground vibration/handling noise and
// comfortably below the true liftoff accel — adjust after static-fire data.
#define BOOST_ACCEL_THRESHOLD_G   3.0f
#define BOOST_DEBOUNCE_MS           30

// Coast->apogee: motor burnout detected when total accel drops back near 1g.
#define BURNOUT_ACCEL_THRESHOLD_G  1.3f

// Apogee detection: N consecutive falling altitude samples after burnout.
#define APOGEE_FALLING_SAMPLES        4
#define APOGEE_MIN_SAMPLE_INTERVAL_MS 50

// Pyro fire pulse duration.
#define PYRO_FIRE_PULSE_MS   1000

// Landed detection: altitude change below this for LANDED_STABLE_MS.
#define LANDED_ALT_DELTA_M     2.0f
#define LANDED_STABLE_MS       5000

// ---------------- Timing ----------------
#define SENSOR_LOOP_INTERVAL_MS     20    // ~50 Hz sensor/state loop
#define TELEMETRY_INTERVAL_MS_PAD  1000    // 1 Hz on the pad — comfortably above ToA (~530ms), no change needed
// Was 200ms/5Hz — physically impossible for this packet size (~98 bytes)
// at SF9/BW125/CR4-5: measured time-on-air is ~530ms, not the "tens of
// ms" an earlier comment assumed. See Telemetry.h header for the math.
// 600ms is a starting point (~1.6Hz attempt rate, close to what ToA
// alone allows) — sendTelemetry() is non-blocking and skips a cycle if
// the previous send hasn't finished, so this is an upper bound on
// attempts, not a guarantee. Lower SF (shorter range) or a smaller
// packet would allow a faster rate if you want to trade for that.
#define TELEMETRY_INTERVAL_MS_FLT   600
#define LOG_FLUSH_INTERVAL_MS      1000
#define DASHBOARD_INTERVAL_MS       500    // serial status block refresh rate
#define SD_MOUNT_RETRY_INTERVAL_MS 10000   // retry SD mount on this timer if not currently logging
