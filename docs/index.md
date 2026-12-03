---
hide:
  - navigation
  - toc
---

# 2vs2 Soccer Robot

Documentation of the **2vs2 LWL soccer robot** of RoboterAG Markdorf (Bodensee Koalas, season 2027).

We compete in RoboCupJunior in the **Soccer 2v2 Lightweight** league. These docs describe only the two code repositories from the GitLab group `koalas/2vs2_soccer`:

| Computer | Repo | Role (per code) |
|---|---|---|
| **Teensy 4.0** | [teensy_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code) | IR ring, lines, drives (ESCON), kicker/dribbler, A* tactics, PDS telemetry |
| **ESP32-S3** | [esp32_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code) | Position from odometry + 4x XM125 radar (fusion) + BNO055, SensorGuard, ESP-NOW link to the partner robot |

<div class="grid cards" markdown>

-   :material-sitemap:{ .lg .middle } **[Architecture](architecture.md)**

    ---

    Data paths Teensy ↔ ESP32 ↔ partner robot, `DataSync`, ESP-NOW, SensorGuard, cycle times

-   :material-memory:{ .lg .middle } **[Teensy Code](teensy-code.md)**

    ---

    `systemlib`, PlatformIO, PDS telemetry, heading controllers, movement API

-   :material-soccer:{ .lg .middle } **[Teensy Tactics](teensy-tactics.md)**

    ---

    The game program in detail: world model, line guards, ball approach, attacking, state machine

-   :material-radar:{ .lg .middle } **[Sensor Libraries](sensors/index.md)**

    ---

    Every sensor library: bus, pins, addresses, wiring, API, pitfalls

-   :material-chip:{ .lg .middle } **[ESP32 Code](esp32-code.md)**

    ---

    `Main.cpp`, position fusion (odometry + radar), `RadarArray`, `esp_link`

</div>

## Key sources inside the code

Both repos include useful documentation and code references — these docs link directly into them:

- [`lib/systemlib/systemlib.h`](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/systemlib/systemlib.h) and [`systemlib.cpp`](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/systemlib/systemlib.cpp) — main library interface and implementation
- [`lib/systemlib/Bewegungsfunktionen.md`](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/systemlib/Bewegungsfunktionen.md) — driving/movement API (German)
- [`lib/README`](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/README) — library conventions

!!! note "Work in progress"
    These docs are being built up step by step. All statements come directly from the code of the two repos (state of branch `master`).
