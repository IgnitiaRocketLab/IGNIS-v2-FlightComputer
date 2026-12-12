// =============================================================================
// IGNIS v2.2 Flight Computer: Config.h
// Pins (checked against the v2.2 netlist) and every tunable number.
// =============================================================================
#pragma once

#define IGNIS_FW_VERSION "1.0.0"   // firmware version; the board is v2.2

// ---------------- Pins: ESP32-S3-WROOM-1 (MCU1) ----------------
#define I2C_SDA_PIN       21   // SNS_I2C_SDA
#define I2C_SCL_PIN       38   // SNS_I2C_SCL

#define SD_SCK_PIN        12   // SNS_SPI_SCK, shared by SD and LoRa
#define SD_MISO_PIN       13   // SNS_SPI_MISO
#define SD_MOSI_PIN       11   // SNS_SPI_MOSI
#define SD_CS_PIN         42   // SD_CS
#define SD_DETECT_PIN     41   // SD_DETECT, informational only

#define RFM95_CS_PIN      10   // RFM95W_CS
#define RFM95_RST_PIN      8   // RFM95W_RESET
#define RFM95_DIO0_PIN     7   // RFM95W_INT

#define GPS_RX_PIN        17   // ESP32 RX <- GPS TX (net GPS_UART_TX)
#define GPS_TX_PIN        18   // ESP32 TX -> GPS RX (net GPS_UART_RX)
// FIX_GPS is wired to IO35, which belongs to the module's octal PSRAM.
// Do not use it, and build with PSRAM disabled.

#define PYRO1_FIRE_PIN     4   // PYRO_CH1_GATE
#define PYRO2_FIRE_PIN     5   // PYRO_CH2_GATE
#define PYRO1_CONT_PIN     1   // PYRO_CH1_CONT, HIGH = e-match intact
#define PYRO2_CONT_PIN     2   // PYRO_CH2_CONT

#define VBAT_MON_PIN       3   // VBAT_MON
#define BUZZER_PIN        14   // BUZZER: NTS4001 switch, MLT-8530 (passive, needs a tone)
#define WS2812_DATA_PIN    6   // WS2812B_DATA
#define WS2812_COUNT       3

// ---------------- Which channel is which parachute ----------------
// 0 = CH1 (terminal P1 pins 3/4), 1 = CH2 (P1 pins 5/6).
// The rocket has the drogue on CH2 and the main on CH1, which is also what the
// Pyros.SchDoc titles say. IGNIS_FC_Heavy_3 had them the other way round.
// Check against the wiring before every assembly.
#define PYRO_DROGUE_CH     1
#define PYRO_MAIN_CH       0

// ---------------- Sensors ----------------
#define MPU6050_ADDR      0x68
#define BMP180_ADDR       0x77
#define I2C_CLOCK_HZ      100000   // kept slow: this board has had I2C trouble
#define I2C_TIMEOUT_MS    50
#define I2C_FAIL_RECOVERY 10       // ticks with both sensors failing before bus recovery
#define BMP180_OSS        1        // ~8 ms per pressure read, fits the 20 ms tick
#define BMP180_TEMP_EVERY_MS 1000
#define BMP180_REINIT_MS  5000     // pad only, if the barometer did not start
#define SEA_LEVEL_PRESSURE_PA 101325.0f

#define ACCEL_GYRO_CAL_MAX_ITERATIONS     8
#define ACCEL_GYRO_CAL_SAMPLES_PER_ITER 100
#define ACCEL_CAL_DEADZONE_G           0.01f
#define GYRO_CAL_DEADZONE_DPS          0.05f

// R5 on the schematic is 47k, which gives 47/147 = 0.3197. v2.2 used 0.3007
// (a 43k substitution). Kept; check against a multimeter.
#define VBAT_DIVIDER_RATIO  0.3007f
#define VBAT_LOW_V          7.0f   // pad alarm below this

// ---------------- Ground reference ----------------
#define GROUND_SETTLE_MS        2500    // BMP180 drifts during its first second
#define GROUND_CAL_SAMPLES      50
#define GROUND_TIMEOUT_MS       10000   // arm anyway without a barometer (alarm sounds)
#define GROUND_TRACK_ALPHA      0.002f  // follows weather while waiting on the rail
// v2.2 bench failure: ~497 hPa read where the air was ~830 hPa. Below this the
// pad check raises the alarm (600 hPa is about 4200 m above sea level).
#define GROUND_PRESSURE_MIN_PA  60000.0f

// ---------------- Flight logic ----------------
#define BOOST_ACCEL_G            1.8f   // v2.2: 3.0 g for 30 ms (a knock could trip it)
#define BOOST_DEBOUNCE_MS        250
#define BOOST_BARO_CLIMB_MPS     15.0f  // barometric liftoff backup (dead IMU)
#define BOOST_BARO_SUSTAIN_MS    300    // longer than one window: two windows must agree
#define BARO_VEL_WINDOW_MS       200

#define BURNOUT_ACCEL_G          1.3f
#define BURNOUT_TIMEOUT_MS       4000

#define APOGEE_FALLING_SAMPLES   4
#define APOGEE_SAMPLE_MS         50
// Re-tune before every flight: OpenRocket burnout-to-apogee time plus margin.
#define APOGEE_TIMEOUT_MS        20000

#define MIN_APOGEE_AGL_M         30.0f  // nothing fires below this peak
#define FALSE_LIFTOFF_CHECK_MS   3000   // still under 30 m this long after burnout: not a flight

// If the barometer dies in flight the 30 m check cannot pass. The apogee
// timeout then deploys only if the barometer has been silent this long AND the
// accelerometer saw a motor burn this long.
#define BARO_LOST_DEPLOY_MS      2000
#define BURN_CONFIRM_MS          500

#define MAIN_DEPLOY_ALT_AGL_M    450.0f
#define MAIN_CONFIRM_SAMPLES     3      // consecutive readings below that altitude
#define MAIN_ARM_DELAY_MS        1000   // ignore the drogue charge's pressure spike
#define MAIN_BARO_LOST_MS        5000   // barometer silent under drogue: open the main

#define LANDED_ALT_DELTA_M       2.0f
#define LANDED_STABLE_MS         5000

// ---------------- Pyro ----------------
#define PYRO_PULSE_MS            500    // v2.2: 1000, blocking
#define PYRO_RETRY_GAP_MS        500
#define PYRO_MAX_ATTEMPTS        3      // per channel, including the first
#define PYRO_RETRY_WINDOW_MS     10000  // no retry after this

// ---------------- Reset recovery ----------------
#define RESUME_SETTLE_MS         500
#define RESUME_CHECK_MS          1000
#define RESUME_MIN_SPEED_MPS     3.0f
#define RESUMED_MOTION_M         3.0f   // altitude change between two 1 s averages
#define RESUMED_GIVE_UP_MS       15000  // never moved: it was an old record, start over

// ---------------- Pulley test mode ("pulley" on USB serial) ----------------
#define PULLEY_BOOST_DEBOUNCE_MS  20
#define PULLEY_MIN_APOGEE_AGL_M   1.5f
#define PULLEY_MAIN_ALT_AGL_M     1.0f

// ---------------- LoRa (same on air as v2.2) ----------------
#define LORA_FREQ_HZ        915E6
#define LORA_SYNC_WORD      0x12
#define LORA_SF             9
#define LORA_BW_HZ          125E3
#define LORA_CR_DENOM       5
#define LORA_PREAMBLE       8
#define LORA_TX_POWER_DBM   17
#define LORA_SPI_HZ         4000000
#define LORA_TX_STUCK_MS    2000

// ---------------- Timing ----------------
#define TICK_MS                    20
#define TELEMETRY_INTERVAL_PAD_MS  1000
#define TELEMETRY_INTERVAL_FLT_MS  600   // a 102-byte packet is ~550 ms on air
#define LOG_LANDED_MS              1000
#define LOG_FLUSH_MS               1000
#define LOG_FLUSH_FLIGHT_MS        200
#define LOG_FLUSH_PYRO_MS          100
#define SD_SPI_FREQ_HZ             4000000
#define SD_MOUNT_RETRY_MS          10000
#define DASHBOARD_INTERVAL_MS      1000

// ---------------- Indicators ----------------
#define LED_BRIGHTNESS      60
#define BUZZER_FREQ_HZ      2700
#define READY_EVERY_MS      3000
#define ALARM_EVERY_MS      1500
