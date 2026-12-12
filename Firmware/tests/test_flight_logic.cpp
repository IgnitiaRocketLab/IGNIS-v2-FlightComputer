// =============================================================================
// Simulated flights against the real FlightLogic.h (no copy of the logic).
// No hardware: the pyro "gates" are variables. Run with: node run_tests.js
// =============================================================================
#include <stdint.h>
#include <string.h>
#include "../FC_Ignis-v2.2/FlightLogic.h"

// ---------------- output (handled by run_tests.js) ----------------
static void sys(int number, int arg) {
  register int a0 asm("a0") = arg;
  register int a7 asm("a7") = number;
  asm volatile("ecall" : : "r"(a0), "r"(a7) : "memory");
}
static void print(const char* s) { while (*s) sys(1, *s++); }
static void printNum(long v) {
  char b[16]; int i = 0;
  if (v < 0) { sys(1, '-'); v = -v; }
  do { b[i++] = '0' + v % 10; v /= 10; } while (v);
  while (i) sys(1, b[--i]);
}

extern "C" int* __errno() { static int e; return &e; }   // powf wants it

// ---------------- the hooks FlightLogic.h needs ----------------
struct Fire { uint32_t t; uint8_t ch; float agl; };
static Fire fires[16];
static int fireCount = 0;
static uint32_t gateOnMs[2], pulseMs[2];
static bool gate[2], bothOn = false;
static FlightData d;
static float trueAgl = 0;

static void hwPyroGate(uint8_t ch, bool on) {
  if (on && !gate[ch]) {
    if (fireCount < 16) fires[fireCount++] = {d.timestamp_ms, ch, trueAgl};
    gateOnMs[ch] = d.timestamp_ms;
  }
  if (!on && gate[ch]) pulseMs[ch] = d.timestamp_ms - gateOnMs[ch];
  gate[ch] = on;
  if (gate[0] && gate[1]) bothOn = true;
}
static void hwSaveFlight() {}
static void hwEvent(const char*) {}

// ---------------- the simulated world ----------------
struct World {
  float groundPa = 83000;
  float boostG = 8;          // accelerometer reading while the motor burns
  float burnS = 2.5f;
  float drogueMps = 22, mainMps = 6;
  float noiseM = 0;
  bool matchBurns = true;    // e-match opens after firing
  uint32_t baroDiesAt = 0xFFFFFFFF, imuDiesAt = 0xFFFFFFFF;
  uint32_t liftoffAt = 0xFFFFFFFF;
  uint32_t knockAt = 0xFFFFFFFF, knockMs = 0;
  uint32_t glitchAt = 0xFFFFFFFF, glitchMs = 0;
  float glitchM = 0;         // apparent altitude error
  // state
  float h = 0, v = 0, apogee = 0;
  uint32_t apogeeAt = 0;
  bool drogueOut = false, mainOut = false, landed = false;
  uint32_t rng = 1;
};
static World w;
static uint32_t now = 0;

static float noise() {
  w.rng = w.rng * 1103515245u + 12345u;
  uint32_t a = (w.rng >> 16) & 1023;
  w.rng = w.rng * 1103515245u + 12345u;
  uint32_t b = (w.rng >> 16) & 1023;
  return ((int)(a + b) - 1023) / 1023.0f * w.noiseM * 2;
}

static void step() {
  now += TICK_MS;
  const float dt = TICK_MS / 1000.0f;
  float accelG = 1.0f;
  bool flying = now >= w.liftoffAt && !w.landed;
  if (flying) {
    float t = (now - w.liftoffAt) / 1000.0f;
    bool burning = t < w.burnS;
    if (burning) { w.v += (w.boostG - 1) * 9.81f * dt; accelG = w.boostG; }
    else if (w.mainOut)   { w.v = -w.mainMps; accelG = 1.0f; }
    else if (w.drogueOut) { w.v = -w.drogueMps; accelG = 1.0f; }
    else { w.v -= 9.81f * dt; accelG = 0.1f; }
    w.h += w.v * dt;
    if (w.h > w.apogee) { w.apogee = w.h; w.apogeeAt = now; }
    if (!burning && w.h <= 0 && w.v < 0) { w.h = 0; w.v = 0; w.landed = true; }
  }
  if (now >= w.knockAt && now < w.knockAt + w.knockMs) accelG = 3.5f;
  trueAgl = w.h;

  float seen = w.h + noise();
  if (now >= w.glitchAt && now < w.glitchAt + w.glitchMs) seen += w.glitchM;

  d.timestamp_ms = now;
  d.baro_reading_valid = now < w.baroDiesAt;
  if (d.baro_reading_valid) {
    d.pressure_pa = w.groundPa * powf(1.0f - seen / 44330.0f, 5.255f);
    d.baro_alt_m = altitudeFromPressure(d.pressure_pa, SEA_LEVEL_PRESSURE_PA);
  }
  d.imu_reading_valid = now < w.imuDiesAt;
  if (d.imu_reading_valid) d.accel_total_g = accelG;

  flightUpdate(d);

  for (int i = 0; i < fireCount; i++) {
    if (fires[i].ch == PYRO_DROGUE_CH) w.drogueOut = true;
    if (fires[i].ch == PYRO_MAIN_CH) w.mainOut = true;
    if (w.matchBurns && !gate[fires[i].ch]) d.cont[fires[i].ch] = false;
  }
}

static void run(uint32_t ms) { for (uint32_t i = 0; i < ms; i += TICK_MS) step(); }

static void fresh() {
  w = World();
  d = FlightData();
  d.cont[0] = d.cont[1] = true;
  logicReset();
  memset(&record, 0, sizeof(record));
  fireCount = 0;
  gate[0] = gate[1] = false;
  pulseMs[0] = pulseMs[1] = 0;
  bothOn = false;
  now = 0;
  trueAgl = 0;
}

// Power cycle / crash in flight: RAM is lost, the record and the world remain.
static void reboot(uint32_t downMs) {
  hwPyroGate(0, false);
  hwPyroGate(1, false);
  for (uint32_t i = 0; i < downMs; i += TICK_MS) {   // the rocket keeps flying
    now += TICK_MS;
    w.v = w.mainOut ? -w.mainMps : w.drogueOut ? -w.drogueMps : w.v - 9.81f * TICK_MS / 1000.0f;
    w.h += w.v * TICK_MS / 1000.0f;
    if (w.h > w.apogee) { w.apogee = w.h; w.apogeeAt = now; }
    if (w.h < 0) w.h = 0;
  }
  bool c0 = d.cont[0], c1 = d.cont[1];
  d = FlightData();
  d.cont[0] = c0; d.cont[1] = c1;
  d.timestamp_ms = now;
  logicReset();
  logicResume(d);
}

// ---------------- checks ----------------
static int failures = 0, checks = 0;
static const char* current = "";
static void scenario(const char* name) { current = name; print("- "); print(name); print("\n"); fresh(); }
#define CHECK(cond) do { checks++; if (!(cond)) { failures++; \
    print("    FAIL line "); printNum(__LINE__); print(": " #cond "  [state "); \
    print(flightStateName(d.state)); print(", fires "); printNum(fireCount); print("]\n"); } } while (0)

static int count(uint8_t ch) {
  int n = 0;
  for (int i = 0; i < fireCount; i++) n += fires[i].ch == ch;
  return n;
}
static const Fire& first(uint8_t ch) {
  static const Fire none = {0, 255, -1};
  for (int i = 0; i < fireCount; i++) if (fires[i].ch == ch) return fires[i];
  return none;
}

static void nominalChecks() {
  CHECK(count(PYRO_DROGUE_CH) == 1);
  CHECK(count(PYRO_MAIN_CH) == 1);
  CHECK(first(PYRO_DROGUE_CH).t + 300 >= w.apogeeAt);
  CHECK(first(PYRO_DROGUE_CH).t <= w.apogeeAt + 1500);
  CHECK(first(PYRO_MAIN_CH).agl <= MAIN_DEPLOY_ALT_AGL_M + 5);
  CHECK(first(PYRO_MAIN_CH).agl >= MAIN_DEPLOY_ALT_AGL_M - 30);
  CHECK(!bothOn);
}

// ---------------- scenarios ----------------
static void tests() {
  scenario("nominal dual deploy, then landing locks the pyro");
  w.liftoffAt = 5000;
  run(200000);
  nominalChecks();
  CHECK(fires[0].ch == 1);                  // wiring: drogue on CH2 ...
  CHECK(fires[1].ch == 0);                  // ... main on CH1
  CHECK(w.apogee > 600);
  CHECK(d.state == STATE_LANDED);
  CHECK(pulseMs[0] == PYRO_PULSE_MS && pulseMs[1] == PYRO_PULSE_MS);

  scenario("nominal with barometer noise, 8 seeds");
  for (uint32_t seed = 1; seed <= 8; seed++) {
    fresh();
    w.rng = seed; w.noiseM = 0.6f; w.liftoffAt = 5000;
    run(200000);
    nominalChecks();
    CHECK(d.state == STATE_LANDED);
  }

  scenario("short knock on the pad: no liftoff");
  w.knockAt = 6000; w.knockMs = 120;
  run(40000);
  CHECK(fireCount == 0);
  CHECK(d.state == STATE_ARMED);

  scenario("long knock on the pad: back to ARMED, nothing fired");
  w.knockAt = 6000; w.knockMs = 400;
  run(40000);
  CHECK(fireCount == 0);
  CHECK(d.state == STATE_ARMED);

  scenario("one bad pressure window on the pad: no liftoff");
  w.glitchAt = 6000; w.glitchMs = 100; w.glitchM = 20;
  run(40000);
  CHECK(fireCount == 0);
  CHECK(d.state == STATE_ARMED);

  scenario("low flight: main at least 1 s after drogue");
  w.burnS = 1.0f; w.boostG = 7; w.liftoffAt = 5000;
  run(90000);
  CHECK(w.apogee > 100 && w.apogee < 450);
  CHECK(count(PYRO_DROGUE_CH) == 1 && count(PYRO_MAIN_CH) == 1);
  CHECK(first(PYRO_MAIN_CH).t >= first(PYRO_DROGUE_CH).t + MAIN_ARM_DELAY_MS);
  CHECK(!bothOn);

  scenario("drogue charge pressure spike does not open the main early");
  w.liftoffAt = 5000;
  run(5000);
  while (fireCount == 0 && now < 60000) step();
  w.glitchAt = now; w.glitchMs = 700; w.glitchM = -1000;
  run(2000);
  CHECK(count(PYRO_MAIN_CH) == 0);
  run(100000);
  nominalChecks();

  scenario("e-match that does not burn: 3 attempts per channel, no more");
  w.matchBurns = false; w.liftoffAt = 5000;
  run(200000);
  CHECK(count(PYRO_DROGUE_CH) == PYRO_MAX_ATTEMPTS);
  CHECK(count(PYRO_MAIN_CH) == PYRO_MAX_ATTEMPTS);
  CHECK(!bothOn);

  scenario("barometer dies during boost: timeout deploys");
  w.liftoffAt = 5000; w.baroDiesAt = 5300;
  run(60000);
  CHECK(count(PYRO_DROGUE_CH) == 1);
  CHECK(count(PYRO_MAIN_CH) == 1);
  CHECK(first(PYRO_DROGUE_CH).t >= 5000 + 2500 + APOGEE_TIMEOUT_MS - 1000);

  scenario("knock with a dead barometer: nothing fired");
  w.baroDiesAt = 5000; w.knockAt = 6000; w.knockMs = 400;
  run(60000);
  CHECK(fireCount == 0);
  CHECK(d.state == STATE_ARMED);

  scenario("barometer dies under drogue: main after 5 s");
  w.liftoffAt = 5000;
  run(5000);
  while (fireCount == 0 && now < 60000) step();
  w.baroDiesAt = now + 2000;
  run(30000);
  CHECK(count(PYRO_MAIN_CH) == 1);
  CHECK(first(PYRO_MAIN_CH).t >= w.baroDiesAt + MAIN_BARO_LOST_MS - 100);

  scenario("IMU dead: barometer detects liftoff, both deploy");
  w.imuDiesAt = 0; w.liftoffAt = 5000;
  run(200000);
  nominalChecks();

  scenario("crash reset while coasting up: both deploy");
  w.liftoffAt = 5000;
  run(9000);
  reboot(1500);
  run(150000);
  nominalChecks();

  scenario("reset just after apogee, drogue not fired yet");
  w.liftoffAt = 5000;
  run(5000);
  while (now < 60000 && !(w.v < 0 && now > 9000)) step();
  CHECK(fireCount == 0);
  reboot(1500);
  run(150000);
  CHECK(count(PYRO_DROGUE_CH) == 1 && count(PYRO_MAIN_CH) == 1);
  CHECK(first(PYRO_MAIN_CH).agl <= MAIN_DEPLOY_ALT_AGL_M + 5);

  scenario("reset under drogue: main still fires, drogue not repeated");
  w.liftoffAt = 5000;
  run(5000);
  while (fireCount == 0 && now < 60000) step();
  run(5000);
  reboot(2000);
  run(150000);
  nominalChecks();

  scenario("old in-flight record on the bench: never fires, starts over");
  record.state = STATE_DROGUE_DESCENT;
  record.groundPa = 86000;          // today the same spot reads ~300 m "up"
  logicResume(d);
  run(14000);
  CHECK(fireCount == 0);
  run(10000);
  CHECK(fireCount == 0);
  CHECK(d.state == STATE_ARMED);
  CHECK(!d.resumed);
  CHECK(record.attempts[0] == 0 && record.attempts[1] == 0);

  scenario("old record, then a real flight on the same boot");
  record.state = STATE_COAST;
  record.attempts[PYRO_DROGUE_CH] = 2;
  record.groundPa = 86000;
  logicResume(d);
  w.liftoffAt = 40000;
  run(200000);
  nominalChecks();

  scenario("old LANDED record does not lock out the next flight");
  record.state = STATE_LANDED;
  record.attempts[0] = record.attempts[1] = 1;
  record.groundPa = 83000;
  logicResume(d);
  w.liftoffAt = 5000;
  run(200000);
  nominalChecks();

  scenario("pulley mode: 3 m up and down fires both, then re-arms");
  d.pulley_mode = true;
  w.groundPa = 83000;
  run(5000);
  for (int i = 0; i < 100; i++) { w.h += 0.03f; if (i < 5) w.knockAt = now, w.knockMs = 100; step(); }
  for (int i = 0; i < 100; i++) { w.h -= 0.03f; step(); }
  w.h = 0;
  run(15000);
  CHECK(count(PYRO_DROGUE_CH) == 1);
  CHECK(count(PYRO_MAIN_CH) == 1);
  CHECK(d.state == STATE_ARMED);
}

extern void (*__init_array_start[])();
extern void (*__init_array_end[])();

extern "C" __attribute__((naked, section(".text.start"))) void _start() {
  asm volatile(".option push\n.option norelax\nla gp, __global_pointer$\n.option pop\n"
               "li sp, 0x00F00000\njal testMain");
}

extern "C" void testMain() {
  for (void (**f)() = __init_array_start; f != __init_array_end; f++) (*f)();
  tests();
  print("\n");
  printNum(checks - failures); print(" / "); printNum(checks); print(" checks passed\n");
  sys(93, failures != 0);
  for (;;) {}
}
