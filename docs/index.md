# 2vs2 Soccer Robot

Documentation of the **2vs2 LWL soccer robot** of RoboterAG Markdorf (Bodensee Koalas, season 2027).

We compete in RoboCupJunior in the **Soccer 2v2 Lightweight** league. These docs describe only the two code repositories from the GitLab group `koalas/2vs2_soccer`:

| Computer | Repo | Role (per code) |
|---|---|---|
| **Teensy 4.0** | [teensy_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code) | IR ring, lines, drives (ESCON), kicker/dribbler, A* tactics, PDS telemetry |
| **ESP32-S3** | [esp32_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code) | Position from odometry + 4x XM125 radar (fusion) + BNO055, SensorGuard, ESP-NOW link to the partner robot |

## Chapters

- [Architecture](architecture.md) — the real data paths: Teensy ↔ ESP32 (serial, `DataSync`) and ESP32 ↔ ESP32 (ESP-NOW), SensorGuard, timing constants
- [Teensy Code](teensy-code.md) — `systemlib`, PlatformIO configuration, CPU clock, PDS telemetry, CI, movement API
- [Teensy Tactics](teensy-tactics.md) — the game program in detail: world model, line guards, ball approach, attacking, state machine
- [Sensor Libraries](sensors.md) — every sensor library in detail: bus, pins, addresses, init, reading, API (IR ring, LineDetector, expanders, buttons/start/RCJ, INA219, Cam, BNO055, XM125, …)
- [ESP32 Code](esp32-code.md) — `Main.cpp`, position fusion (odometry + radar), `RadarArray`, `esp_link`

## Key sources inside the code

Both repos document themselves to a large extent — these docs link directly into them:

- [`lib/systemlib/systemlib.md`](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/systemlib/systemlib.md) — main library (hardware abstraction), instances, controllers, position calculation
- [`lib/systemlib/Bewegungsfunktionen.md`](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/systemlib/Bewegungsfunktionen.md) — driving/movement API (German)
- [`lib/README`](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/README) — library conventions

!!! note "Work in progress"
    These docs are being built up step by step. All statements come directly from the code of the two repos (state of branch `master`).
