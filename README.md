# IGNIS v2 — Flight Computer
### Ignitia Rocket Lab · Tecnológico de Monterrey GDL · LASC 2026

---

> *Designed to survive a rocket. Built by students who refused to buy one off the shelf.*

<p align="center">
  <img src="docs/images/ignis-v2-board.png" alt="IGNIS v2 flight computer, assembled" width="720">
</p>

---

## Which version should I use?

Use this branch (`main`). It is v2.2, so start any new design from these schematics, libraries and firmware. The first v2 files are in [`Archive_v2/`](Archive_v2/) and under the `v2.0-final` tag, but only as history: they have the problems listed in [What changed in v2.2](#what-changed-in-v22).

---

## What is this?

IGNIS v2 is the second generation SRAD (Student Researched and Developed) flight computer
for Ignitia Rocket Lab's entry in the **Latin American Space Challenge 2026**, held in Brazil.

It handles everything from liftoff to recovery — sensor fusion, apogee detection,
pyrotechnic deployment, real-time LoRa telemetry, and full flight data logging.
At LASC 2026 a commercial RRC3 altimeter flew alongside it as an independent backup.

---

## Flown at LASC 2026

IGNIS v2.2 is the revision that flew. It was the primary flight computer at the Latin American Space Challenge 2026 in Brazil, where Ignitia Rocket Lab placed 9th of 45 scored entries in the Rocket Challenge (1 km).

| Competition | Name | Location | Revision flown |
|---|---|---|---|
| LASC 2026 | Latin American Space Challenge | Brazil | IGNIS v2.2 |

The photos below show the v2 board. v2.2 is the corrected version of it.

---

## What changed in v2.2

The first assembled v2 boards had problems on the bench. v2.2 fixes them:

- Barometer: one of its interface pins on the I²C bus was left floating, so it read about 497 hPa instead of about 830 hPa. It is now configured correctly.
- RGB LEDs: the footprint didn't match the real part. Fixed.
- Recovery channels: added a continuity LED to each one, so you can check them by eye on the board.
- SHT40 removed. Humidity isn't useful for avionics, and the barometer already gives temperature.

What we learned from v2.2's bench tests and flight went into the later revisions. The latest is [IGNIS v5](https://github.com/Emilio-Guadarrama/IGNIS-v5-FlightComputer).

---

## Hardware at a Glance

| Block | Component |
|---|---|
| MCU | ESP32-S3-WROOM-1-N8R8 |
| RF Telemetry | RFM95W — 915 MHz LoRa |
| Barometer | BMP180 |
| IMU | MPU-6050 (6-DOF) |
| GPS | Adafruit GPS Breakout |
| Storage | MicroSD — SPI |
| Power | Dual AMS1117 series · VBAT → 5V → 3.3V |
| Pyro | 2-channel MOSFET deployment |
| PCB | 4-layer · Altium Designer · JLCPCB fab |
| Target apogee | 1,000 m — LASC Rocket Challenge |

---

## Gallery

### The board

<table>
  <tr>
    <td width="50%"><img src="docs/images/pcb-3d-top.jpg" alt="IGNIS v2 3D render, top side"><br><sub>Top side: 3D render from Altium Designer</sub></td>
    <td width="50%"><img src="docs/images/pcb-bottom-assembled.jpg" alt="IGNIS v2 assembled board, bottom side"><br><sub>Bottom side: assembled: pyro drivers, regulators and microSD</sub></td>
  </tr>
  <tr>
    <td colspan="2"><img src="docs/images/ignis-v2-assembled.jpg" alt="IGNIS v2 assembled with GPS, IMU and pyro terminals wired"><br><sub>Assembled: GPS breakout, IMU and pyro terminal block with leads connected</sub></td>
  </tr>
</table>

### 4-layer stackup

<table>
  <tr>
    <td width="50%"><img src="docs/images/layer-top.jpg" alt="Top copper layer"><br><sub>Top layer</sub></td>
    <td width="50%"><img src="docs/images/layer-gnd.jpg" alt="Ground plane layer"><br><sub>Ground layer</sub></td>
  </tr>
  <tr>
    <td width="50%"><img src="docs/images/layer-pwr.jpg" alt="Power plane layer"><br><sub>Power layer</sub></td>
    <td width="50%"><img src="docs/images/layer-bottom.jpg" alt="Bottom copper layer"><br><sub>Bottom layer</sub></td>
  </tr>
</table>

### Schematic

<img src="docs/images/schematic-main.jpg" alt="IGNIS v2 main schematic: hierarchical connections and ESP32-S3 microcontroller" width="100%">

---

## System Architecture

```mermaid
flowchart TD
    BAT[VBAT<br/>vehicle battery]

    BAT --> LDO5[AMS1117-5.0<br/>VBAT to 5 V]
    LDO5 --> RAIL5[5 V rail]
    RAIL5 --> LDO33[AMS1117-3.3<br/>5 V to 3.3 V]
    LDO33 --> RAIL33[3.3 V rail]

    USB[USB-C] --> MCU[ESP32-S3-WROOM-1-N8R8<br/>8 MB Flash / 8 MB PSRAM]

    RAIL33 --> IMU[MPU-6050 IMU]
    RAIL33 --> BARO[BMP180 barometer]
    RAIL33 --> GPS[Adafruit Ultimate GPS<br/>breakout]
    RAIL33 --> LORA[RFM95W LoRa<br/>915 MHz]
    RAIL33 --> SD[MicroSD<br/>SPI]

    IMU --> MCU
    BARO --> MCU
    GPS --> MCU
    MCU <--> LORA
    MCU <--> SD
    LORA --> ANT[SMA antenna]

    MCU --> PYRO[2 × MOSFET<br/>pyro channels]
    BAT --> PYRO
    PYRO --> CONT[Continuity LEDs]

    MCU --> IND[3 × WS2812B RGB<br/>piezo buzzer]
```

---

## Project Structure

```
IGNIS-v2-FlightComputer/
├── PCB_Project_IGNIS-v2.2/     Altium project, open PCB_Project_IGNIS_v2_2.PrjPcb
│   ├── *.SchDoc                Main, Power, RF_LoRa_&_GPS, Sensors, Storage, Pyros, Indicators
│   ├── PCB1_IGNIS_v2_2.PcbDoc  4-layer board
│   ├── Components/             symbols, footprints and 3D models
│   ├── Images/                 logos
│   └── Fabrication/            Gerbers, NC drill, stencil outlines and the fab zip
├── Firmware/
│   ├── FC_Ignis-v2.2/          current firmware 1.0.0, not tested on hardware yet
│   ├── tests/                  simulated flights: node run_tests.js
│   └── IGNIS_FC_Heavy_3/       previous firmware: drogue and main channels are reversed
├── Archive_v2/                 original v2 files, do not use for new designs
└── docs/images/                photos used in this README
```

---

## Design & Development

**Lead Designer & Author** — [Emilio Guadarrama](https://github.com/Emilio-Guadarrama)  
Vice President, Ignitia Rocket Lab · Avionics & Electronics Lead

**Pyro Circuit** — Aristoteles Prieto  
**Team President** — Maximiliano Funoy Serrano  
**Faculty Advisor** — Dr. José Luis Henríquez Mercado

## Team

**Ignitia Rocket Lab**
Tecnológico de Monterrey — Campus Guadalajara

📧 ignitia.rocketlab@gmail.com

---

*IGNIS v2 is a fully student-designed system.
Every trace routed, every component chosen, every test run — by the team.*

