# 2vs2 Soccer Robot

Documentation of the **2vs2 LWL soccer robot** of RoboterAG Markdorf (Bodensee Koalas).

We compete in RoboCup in the **Soccer 2v2 Lightweight** league.

## System overview

The robot consists of two computers connected via SPI:

| Computer | Purpose | Code |
|---|---|---|
| **Teensy 4.0** | Sensor fusion (particle filter + EKF), 100 Hz control, sensors | [teensy_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code) |
| **ESP32-S3** | Pathfinding, tactics, multithreading (FreeRTOS, dual core) | [esp32_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code) |

Key topics in these docs:

- [Architecture](architecture.md) — overall design and data exchange
- [Teensy Code](teensy-code.md) — modules and program layout
- [ESP32 Code](esp32-code.md) — modules and program layout
- [Sensor Fusion & Navigation](sensorfusion.md) — particle filter, EKF, SPI protocol
- [Pathfinding](pathfinding.md) — A* library on a weighted field map
- [GitLab Project Overview](gitlab-projects.md) — all related repositories

## Source of truth

All code repositories live on the self-hosted GitLab instance at [git.markdorf-robotics.de](https://git.markdorf-robotics.de). These docs describe the state of the `master` branches.

!!! note "Work in progress"
    These docs are being built up step by step. Chapters that still need work are marked with placeholders.
