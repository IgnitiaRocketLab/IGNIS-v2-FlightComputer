// =============================================================================
// IGNIS v2.2 Flight Computer: Persist.h
// Flight record that survives a reset (seen on a test flight: a reset in flight
// started over, measured "ground" in the air and opened a new file).
//
// Two copies: RTC memory (instant) and NVS flash (survives a brownout that
// wipes RTC memory). The newest valid one wins.
//
// Crash-type resets (panic, watchdog, brownout) continue the flight directly.
// Every other reset (power-on, EN button, USB upload) may be a new day on the
// bench, so the flight continues only if the barometer shows the board high
// and moving.
// =============================================================================
#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include <esp_system.h>
#include <esp_attr.h>
#include <stddef.h>
#include <string.h>
#include "FlightData.h"
#include "FlightLogic.h"

static const uint32_t RECORD_MAGIC = 0x49474E53;   // "IGNS"
RTC_NOINIT_ATTR static FlightRecord rtcRecord;
static Preferences prefs;
static FlightRecord candidate;            // in-flight record waiting for the motion check

static uint32_t recordChecksum(const FlightRecord& r) {
  const uint8_t* p = (const uint8_t*)&r;
  uint32_t h = 2166136261u;                                   // FNV-1a
  for (size_t i = 0; i < offsetof(FlightRecord, checksum); i++) h = (h ^ p[i]) * 16777619u;
  return h;
}
static bool recordValid(const FlightRecord& r) {
  return r.magic == RECORD_MAGIC && r.checksum == recordChecksum(r);
}
static bool recordInFlight(const FlightRecord& r) {
  return r.state >= STATE_BOOST && r.state <= STATE_MAIN_DESCENT && r.groundPa > 0;
}

static void hwSaveFlight() {
  record.magic = RECORD_MAGIC;
  record.seq++;
  record.checksum = recordChecksum(record);
  rtcRecord = record;
  prefs.putBytes("rec", &record, sizeof(record));
}

static bool crashReset(uint8_t reason) {
  return reason == ESP_RST_PANIC || reason == ESP_RST_INT_WDT || reason == ESP_RST_TASK_WDT ||
         reason == ESP_RST_WDT || reason == ESP_RST_BROWNOUT;
}

enum BootKind { BOOT_NEW, BOOT_RESUME, BOOT_CHECK_MOTION };

static BootKind loadRecord(uint8_t reason, uint32_t& bootCount) {
  prefs.begin("ignis", false);
  bootCount = prefs.getUInt("boots", 0) + 1;
  prefs.putUInt("boots", bootCount);

  FlightRecord nvs{};
  bool nvsOk = prefs.getBytes("rec", &nvs, sizeof(nvs)) == sizeof(nvs) && recordValid(nvs);
  bool rtcOk = reason != ESP_RST_POWERON && recordValid(rtcRecord);

  FlightRecord newest{};
  bool have = nvsOk || rtcOk;
  if (rtcOk && (!nvsOk || rtcRecord.seq >= nvs.seq)) newest = rtcRecord;
  else if (nvsOk) newest = nvs;

  if (have && crashReset(reason) && recordInFlight(newest)) {
    record = newest;
    return BOOT_RESUME;
  }

  // Keep an in-flight record aside until the motion check decides. It stays in
  // "cand" so a contact that bounces several times does not lose it.
  if (have && recordInFlight(newest)) prefs.putBytes("cand", &newest, sizeof(newest));
  bool haveCand = prefs.getBytes("cand", &candidate, sizeof(candidate)) == sizeof(candidate) &&
                  recordValid(candidate) && recordInFlight(candidate);

  // Crash on the pad with nothing pending: keep its settings and log file.
  if (have && !haveCand && crashReset(reason)) {
    record = newest;
    return BOOT_RESUME;
  }

  memset(&record, 0, sizeof(record));
  hwSaveFlight();
  return haveCand ? BOOT_CHECK_MOTION : BOOT_NEW;
}

static void resolveCandidate(bool flying) {
  if (flying) {
    record = candidate;
    record.pulley = 0;                  // this path always uses the flight values
    hwSaveFlight();
  }
  prefs.remove("cand");
}

static const char* resetReasonName(uint8_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "POWERON";
    case ESP_RST_EXT:      return "EXT";
    case ESP_RST_SW:       return "SW";
    case ESP_RST_PANIC:    return "PANIC";
    case ESP_RST_INT_WDT:  return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT:      return "WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    default:               return "OTHER";
  }
}
