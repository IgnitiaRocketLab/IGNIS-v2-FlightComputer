# FC_Ignis-v2.2: IGNIS flight computer firmware, version 1.0.0

Dual deploy (drogue at apogee, main at 450 m AGL) for the IGNIS v2.2 board.
Built on the previous firmware (`IGNIS_FC_Heavy_3`, called "previous" below),
with the lessons written down in the VEGA v1.3 firmware.

**Status: compiles and passes the simulated flights. Not flashed, not tested on
hardware, pyro changes not reviewed yet. Do not fly it before that.**

## Build

Arduino IDE, ESP32 core 3.3.x, board **ESP32S3 Dev Module**:

| Option | Value | Why |
|---|---|---|
| USB CDC On Boot | Enabled | the board only has native USB |
| PSRAM | Disabled | FIX_GPS is wired to IO35, a PSRAM pin |
| Flash Size | 8MB | |

Libraries: `LoRa` (Sandeep Mistry), `TinyGPSPlus`, `Adafruit NeoPixel`.

## Check before every flight

1. **Drogue on CH2** (P1 pins 5/6), **main on CH1** (P1 pins 3/4), as set by
   `PYRO_DROGUE_CH` / `PYRO_MAIN_CH` in `Config.h`. The previous firmware had
   them reversed. In telemetry and CSV, `pyro1_*` and `pyro2_*` are channel
   numbers, so `pyro1` is the main.
2. `APOGEE_TIMEOUT_MS`: OpenRocket burnout-to-apogee time plus margin.
3. Listen on the pad: one chirp every 3 s is ready, three beeps every 1.5 s is
   not. Connect USB to read which check fails.

## What changed

| Failure it covers | Previous | 1.0.0 |
|---|---|---|
| Reset in flight | starts over, measures "ground" in the air | state, ground pressure and pyro attempts survive; same log file |
| Knock on the rail | 3 g for 30 ms is a liftoff; drogue and main could fire on the ground | 1.8 g for 250 ms, and nothing fires below 30 m |
| Apogee not seen | no backstop | 20 s timeout |
| IMU dead | no liftoff | barometer detects liftoff |
| Barometer dies | main never fires | timeout drogue after a confirmed burn; main 5 s after the barometer goes silent |
| Ejection pressure spike | one sample opens the main | main waits 1 s and needs 3 readings |
| Bad e-match contact | one pulse | up to 3, only while continuity remains |
| Slow loop during firing | `delay(1000)` | non-blocking 500 ms, hardware timer turns the gate off |
| Bad ground reading (497 hPa) | armed silently | pad alarm |
| Buzzer only clicked | pin held high | `tone()` at 2.7 kHz |
| Radio interrupt on the SD bus | RadioHead | `LoRa` library, same bytes on air |

## Pyro changes to review

Safety critical. Read `FlightLogic.h` (sections "pyro" and `flightUpdate`),
`Pyro.h` and `Persist.h`.

- **Changed: drogue CH1 -> CH2, main CH2 -> CH1.**
- Unchanged: gate pins, gates LOW at boot, a first pulse is sent even without
  continuity, main altitude.
- Pulse 1000 ms -> 500 ms.
- New: retries (3 per channel, 10 s window, 500 ms gap).
- New: the two gates are never on together.
- New: nothing fires under 30 m peak altitude, except the timeout with a dead
  barometer after a confirmed 500 ms burn.
- New: main can fire without altitude if the barometer is silent for 5 s.
- New: after a reset in flight, firing needs the barometer to show the board
  above 30 m and moving. A record that never moves is dropped after 15 s.
- New: pulley test mode (type `pulley` on serial) **really fires at 1.5 m**.
  A power cycle clears it.

## Pad and bench

- `pulley` / `flight` on USB serial, pad only. In pulley mode the buzzer plays
  Jingle Bells and LED3 is purple.
- LEDs: LED1 sensors, LED2 SD + LoRa, LED3 flight state.
- Test with LEDs or dummy loads in place of e-matches.

## Simulated flights

    cd Firmware/tests
    node run_tests.js

Runs the real `FlightLogic.h` (compiled for RISC-V, interpreted in Node). It
takes about 2.5 minutes. It does not cover the sensor drivers, `Persist.h`,
the gate timer, SD, LoRa, timing on the real chip or any electrical behaviour.

## Known limits

- A power-on reset within about a second of apogee can fail the motion check
  (the board is not moving) and start a new flight.
- If the board loses power and does not get it back, nothing deploys. The COTS
  altimeter stays the independent backup.
- `SD_DETECT` is read and printed only; its polarity is not verified.
- VBAT uses the 0.3007 divider ratio from the previous firmware; the schematic values give
  0.3197. Compare with a multimeter.
