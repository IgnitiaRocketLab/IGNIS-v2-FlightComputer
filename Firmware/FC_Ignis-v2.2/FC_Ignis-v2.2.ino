/*
  =============================================================================
  IGNIS v2.2 Flight Computer
  Ignitia Rocket Lab

  HANDLE A POWERED BOARD AS LIVE PYRO. Arming is the RBF pin (it connects the
  battery). There is no software arm step.

  Arduino IDE: board "ESP32S3 Dev Module", USB CDC On Boot: Enabled,
  PSRAM: Disabled (FIX_GPS is wired to a PSRAM pin), Flash size: 8MB.
  Libraries: LoRa (Sandeep Mistry), TinyGPSPlus, Adafruit NeoPixel.

  Before each flight: check PYRO_DROGUE_CH / PYRO_MAIN_CH and set
  APOGEE_TIMEOUT_MS in Config.h.

  Files
    Config.h          pins and every number
    FlightData.h      shared data and the flight record
    FlightLogic.h     all flight and pyro decisions (also tested on a PC)
    Pyro.h            gate outputs with a hardware off timer
    Persist.h         flight record that survives a reset
    Sensors.h         BMP180, MPU6050, GPS, battery, continuity
    DataLogger.h      CSV on the microSD
    Telemetry.h       LoRa downlink
    StatusIndicator.h LEDs and buzzer
    Dashboard.h       serial printout on the pad
  =============================================================================
*/
#include <Arduino.h>
#include <SPI.h>
#include <esp_system.h>
#include "Config.h"
#include "FlightData.h"
#include "FlightLogic.h"
#include "Pyro.h"
#include "Persist.h"
#include "Sensors.h"
#include "DataLogger.h"
#include "Telemetry.h"
#include "StatusIndicator.h"
#include "Dashboard.h"

static FlightData fd;
static uint32_t lastTickMs = 0;
static uint32_t lastTelemetryMs = 0;

static void hwEvent(const char* msg) {
  Serial.printf("[FSM] %lu ms  %s  (AGL %.1f m)\n", (unsigned long)fd.timestamp_ms, msg, fd.agl_m);
}

// After a power-type reset with an in-flight record: still in the air? ~1.5 s.
static bool stillFlying(float flightGroundPa) {
  MotionFit fit;
  uint32_t t0 = millis(), last = 0;
  while (millis() - t0 < RESUME_SETTLE_MS + RESUME_CHECK_MS) {
    if (millis() - last < TICK_MS) { delay(1); continue; }
    last = millis();
    fd.timestamp_ms = last;
    bmpHaveTemp = false;                 // fresh temperature: the sensor is warming up
    readBaro(fd);
    if (!fd.baro_reading_valid || last - t0 < RESUME_SETTLE_MS) continue;
    fit.add((last - t0) / 1000.0, altitudeFromPressure(fd.pressure_pa, flightGroundPa));
  }
  Serial.printf("[BOOT] motion check: %.1f m, %.1f m/s (%d samples)\n", fit.height(), fit.speed(), fit.n);
  return fit.flying();
}

// "pulley" / "flight" on the USB serial, on the pad only.
static void handleSerialCommands() {
  static char line[16];
  static uint8_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (len < sizeof(line) - 1) line[len++] = tolower(c);
      continue;
    }
    if (len == 0) continue;
    line[len] = 0;
    len = 0;
    bool pulley = strcmp(line, "pulley") == 0;
    if (!pulley && strcmp(line, "flight") != 0) { Serial.println("[CMD] use: pulley, flight"); continue; }
    if (fd.state > STATE_ARMED || fd.resumed) { Serial.println("[CMD] only on the pad"); continue; }
    fd.pulley_mode = pulley;
    record.pulley = pulley;
    hwSaveFlight();
    Serial.println(pulley ? "[CMD] PULLEY TEST MODE. Channels REALLY FIRE at 1.5 m. Not for flight."
                          : "[CMD] flight mode");
  }
}

void setup() {
  pyroInitSafe();                          // FIRST: both gates LOW

  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);                // printing must never stall the flight loop
#endif
  delay(100);

  pyroTimersBegin();
  fd.reset_reason = (uint8_t)esp_reset_reason();
  BootKind boot = loadRecord(fd.reset_reason, fd.boot_count);

  // Shared SPI bus: both chip selects HIGH before anything talks on it.
  pinMode(SD_CS_PIN, OUTPUT);    digitalWrite(SD_CS_PIN, HIGH);
  pinMode(RFM95_CS_PIN, OUTPUT); digitalWrite(RFM95_CS_PIN, HIGH);
  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN);

  statusBegin();
  sensorsBegin();

  bool provenFlying = false;
  if (boot == BOOT_CHECK_MOTION) {
    provenFlying = stillFlying(candidate.groundPa);
    resolveCandidate(provenFlying);
    if (provenFlying) boot = BOOT_RESUME;
  }

  fd.timestamp_ms = millis();
  if (boot == BOOT_RESUME) {
    for (int k = 0; k < 3; k++) { gyroBias[k] = record.gyroBias[k]; accelBias[k] = record.accelBias[k]; }
    logicResume(fd);                       // also handles a reset on the pad
    if (provenFlying) logicConfirmMoving();
  }
  if (!fd.resumed) {                       // on the ground: calibrate
    mpuCalibrateBias();
    for (int k = 0; k < 3; k++) { record.gyroBias[k] = gyroBias[k]; record.accelBias[k] = accelBias[k]; }
    hwSaveFlight();
  }

  loggerBegin(fd);
  telemetryBegin(fd);

  Serial.println();
  Serial.printf("=== IGNIS %s | boot %lu | reset %s | %s ===\n", IGNIS_FW_VERSION,
                (unsigned long)fd.boot_count, resetReasonName(fd.reset_reason),
                fd.resumed ? "RESUMED FLIGHT" : "NEW FLIGHT");
  Serial.printf("BMP180=%d MPU6050=%d SD=%d LoRa=%d | drogue CH%d, main CH%d\n", bmpOk, mpuOk,
                fd.sd_logging, fd.lora_ok, PYRO_DROGUE_CH + 1, PYRO_MAIN_CH + 1);
  Serial.println("!!! Board powered = PYRO LIVE !!!");

  if (!fd.resumed) tone(BUZZER_PIN, BUZZER_FREQ_HZ, 150);
  enableLoopWDT();                         // a hung loop resets and resumes the flight
}

void loop() {
  uint32_t now = millis();
  pumpGPS();

  if (now - lastTickMs >= TICK_MS) {
    lastTickMs = now;
    FlightState_t before = fd.state;
    readSensors(fd);
    flightUpdate(fd);                      // decides and fires
    loggerWrite(fd, fd.state != before);
  }

  loggerMaintain(fd);

  uint32_t every = fd.state <= STATE_ARMED || fd.state == STATE_LANDED
                       ? TELEMETRY_INTERVAL_PAD_MS : TELEMETRY_INTERVAL_FLT_MS;
  if (now - lastTelemetryMs >= every) {
    lastTelemetryMs = now;
    telemetrySend(fd);
  }

  statusUpdate(fd, mpuOk, bmpOk);
  handleSerialCommands();
  updateDashboard(fd, now);
}
