/*
  ================================================================
  IGNIS v2 Flight Computer — Main Sketch
  Ignitia Rocket Lab — LASC 2026, Rocket Challenge (Mission ID 22)
  ================================================================
  BEFORE THIS COMPILES you must fill in every TODO pin in Config.h:
  I2C_SDA/SCL, WS2812_DATA, PYRO1/2_FIRE, PYRO1/2_CONT, VBAT_MON,
  RFM95_CS/RST/DIO0. Confirm each against your schematic — especially
  the pyro pins. Do not fly on guessed pins.

  Libraries required (Library Manager):
    Adafruit SHT4x Library, Adafruit Unified Sensor (SHT4x dependency),
    TinyGPSPlus, RadioHead, Adafruit NeoPixel
  (MPU6050 and BMP180 are now raw-register drivers in Sensors.h — no
   Adafruit_MPU6050 / Adafruit_BMP085 library needed for those two.)

  Flow: (power applied via RBF pull-pin = physically armed) -> boot ->
        STATE_ARMED -> BOOST -> COAST -> APOGEE (drogue fires) ->
        DROGUE_DESCENT -> (450m AGL, main fires) -> MAIN_DESCENT -> LANDED

  ARMING IS PHYSICAL, NOT SOFTWARE: this board arms via the RBF pull-pin
  cutting/restoring battery power (ECS 7.2.2/9.1.6). There is no GPIO arm
  button — CONFIRMED with Emilio. By the time this firmware is running,
  the board is already live, so setup() transitions straight to
  STATE_ARMED once init is complete. Handle a powered board as LIVE PYRO
  at all times, including on the bench.
  ================================================================
*/

#include "Config.h"
#include "FlightData.h"
#include "DataLogger.h"     // must run its SPI.begin() before Telemetry.h uses the radio
#include "Sensors.h"
#include "Pyro.h"
#include "FlightState.h"
#include "Telemetry.h"
#include "StatusIndicator.h"
#include "Dashboard.h"      // must be included last — reads static state from the modules above

static FlightData fd;
static unsigned long lastSensorLoopMs = 0;
static unsigned long lastTelemetryMs = 0;

// Arming is physical (RBF pull-pin), not a GPIO — see header comment.
// No armButtonPressed() needed; setup() transitions to STATE_ARMED directly.

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("=== IGNIS v2 Flight Computer — boot ===");
  Serial.println("!!! Board is physically armed via RBF pull-pin. If power is applied, pyro is LIVE. !!!");

  bool sensorsOk = initSensors();
  Serial.printf("[BOOT] Sensors: %s\n", sensorsOk ? "OK" : "DEGRADED");

  initPyro();
  checkPyroContinuity(fd);
  Serial.printf("[BOOT] Pyro continuity — CH1(drogue): %s  CH2(main): %s\n",
                fd.pyro1_continuity ? "OK" : "OPEN",
                fd.pyro2_continuity ? "OK" : "OPEN");

  bool sdOk = initDataLogger();
  Serial.printf("[BOOT] SD logging: %s\n", sdOk ? "OK" : "DISABLED (continuing)");

  bool loraInitOk = initTelemetry();
  Serial.printf("[BOOT] LoRa telemetry: %s\n", loraInitOk ? "OK" : "DISABLED (continuing)");

  initStatusIndicator();

  // No software arm step exists on this hardware — the RBF pull-pin is
  // the sole arm/safe gate, and it already happened before this code ran.
  // Go straight to ARMED so the LED/buzzer correctly reflect LIVE PYRO
  // from the moment boot completes.
  fd.state = STATE_ARMED;
  updateStatusIndicator(fd); // red: ARMED, LIVE PYRO
  beep(150);

  Serial.println("=== Boot complete — ARMED (LIVE PYRO). ===");
}

void loop() {
  unsigned long now = millis();

  // ---- Main sensor / state loop (~50 Hz) ----
  if (now - lastSensorLoopMs >= SENSOR_LOOP_INTERVAL_MS) {
    lastSensorLoopMs = now;

    FlightState_t stateBefore = fd.state;

    readSensors(fd);
    checkPyroContinuity(fd);
    // RSSI/SNR intentionally NOT read here — CONFIRMED via bench test to
    // always read the register reset value (-157dBm / 0.0dB, unvarying)
    // because this radio only ever transmits; RegRssiValue/RegPktSnrValue
    // only update in RX mode. Real link-quality numbers live on the
    // ground station (IGNIS_GroundStation.ino), which is the actual
    // receiver. fd.rssi_dbm/snr_db are left at 0 — see FlightData.h.

    updateFlightState(fd);

    bool stateChanged = (fd.state != stateBefore);
    logFlightData(fd, stateChanged); // force flush on any state transition
    updateStatusIndicator(fd);
  }

  // ---- SD retry-on-timer (no-op if already logging or session ended) ----
  maintainSDConnection(fd.state);

  // ---- Telemetry loop (rate depends on phase) ----
  unsigned long telInterval = (fd.state <= STATE_ARMED)
                                 ? TELEMETRY_INTERVAL_MS_PAD
                                 : TELEMETRY_INTERVAL_MS_FLT;
  if (now - lastTelemetryMs >= telInterval) {
    lastTelemetryMs = now;
    sendTelemetry(fd);
  }

  // ---- Terminal state: keep logging/telemetry alive, close file once stable ----
  static bool logClosed = false;
  if (fd.state == STATE_LANDED && !logClosed) {
    closeLog();
    logClosed = true;
    Serial.println("[SD] Log closed — safe for recovery.");
  }

  // ---- Live status dashboard (self-throttled, see Dashboard.h) ----
  updateDashboard(fd, now);
}
