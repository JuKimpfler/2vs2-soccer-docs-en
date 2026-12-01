# Architecture

Description strictly according to the code of the two repos.

## Two boards per robot

```
        Teensy 4.0 (teensy_code)              ESP32-S3 (esp32_code)
  ┌─────────────────────────────┐        ┌──────────────────────────────┐
  │  tactics (A* pathfinding)   │        │  position from 4x XM125      │
  │  IR ring, lines (ADC)       │◀══════▶│  radar + BNO055              │
  │  drives (ESCON, expanders)  │  serial link                   │
  │  kicker / dribbler          │  (DataSync / comProtokoll)     │
  │  PDS telemetry (UART)       │        │  SensorGuard (time budget)   │
  └─────────────────────────────┘        │  buzzer, switch              │
                                         └──────────────┬───────────────┘
                                                        │ ESP-NOW (esp_link)
                                                        ▼
                                         the partner robot's ESP32
```

- The **ESP32-S3** measures heading (BNO055) and the 4 wall distances (XM125 radar) and computes the field position from them (`calculatePosition()`). It also reads the switch board.
- The **Teensy 4.0** receives position and heading from the ESP32, reads the IR ring and lines, controls the heading with ADRC/PID, drives the motors and plays the tactics including A* pathfinding and kicking.
- The **two robots** of the team exchange positions, ball, `hasBall`, battery voltage and strategy over the ESP-NOW bridge (`esp_link`).

## Teensy ↔ ESP32: `DataSync` (comProtokoll)

`lib/comProtokoll/comProtokoll.h` defines the `DataSync` class — the **same interface on both devices**, with the implementation in a per-device `.cpp` (including `Serialsync.h`). Directions per code:

**ESP32 → Teensy:**

| Field | Content |
|---|---|
| `PositionX`, `PositionY` | field position [cm] from the radar values |
| `Position_Cert` | plausibility of the position (0…1) |
| `Position_AtGoal`, `Position_XVal`, `Position_YVal` | goal correction valid / axis valid |
| `BNO_Heading` | heading in degrees (±180, with decimals) |
| `BNO_Calib` | BNO055 calibration status |
| `SW_Bits` | switch board state (ESP reads IC1/IC2, Teensy evaluates) |
| `Sensor_Mask` | which sensors the SensorGuard switched off on the ESP |
| `Cycle_min/avg/max`, `Cycle_time` | ESP32 loop times in µs (1 s window) — the Teensy prints them |

**Teensy → ESP32:**

| Field | Content |
|---|---|
| `Motor_SpeedVL/VR/HL/HR` | target speeds of the four wheels |
| `BallPositionX`, `BallPositionY` | ball position in the field (from the IR ring) |
| `hasBall` | ball in the catchment zone (LDR) |
| `Strategie` | current strategy |
| `BatteryVoltage` | battery voltage [V] |
| `BallPath` | A* path length to the ball [cm], −1 = unknown |

## ESP32 ↔ ESP32: `esp_link` (ESP-NOW)

`lib/esp_link/esp_link.h` in esp32_code — an **ESP-ESP WiFi bridge** for the team exchange:

- Packet types: `MSG_HELLO` (search via broadcast, every 200 ms), `MSG_ACK` (reply, unicast), `MSG_DATA` (payload, every 10 ms while connected)
- Timeout: 1000 ms without reception → connection considered lost
- Channel: `LINK_CHANNEL 1`, must be identical on both boards; `DEVICE_NAME` is adjusted per board
- `LinkPacket` (packed): `magic`, `type`, own position `x/y`, ball position `ball_x/ball_y`, `battery`, `ballPath`, `strategie`, `hasBall` — both ESPs must be flashed with the same packet version, wrong lengths are discarded
- Reception runs from the WiFi callback into a spinlock-protected buffer and is processed in `update()`; a status LED shows the connection state (blinking when disconnected)

## SensorGuard

Both programs use `SensorGuard` (present in both repos): every expensive sensor operation gets a time budget in µs. When a cycle exceeds the warning threshold, the culprit among the sensors is switched off (`sys.guards.endCycle(...)`). On the ESP32 this can shut down the ESP-NOW update; the Teensy learns about it through `Sensor_Mask` in the `DataSync`.

## Tactics state machine (Teensy)

The main program `src/claudeTactic_Standard_NoDribbler.cpp` works per cycle in this priority:

1. **STOP** — start switch/RCJ module not active → halt everything
2. **LINE** — a line sensor sees white → override *everything* and drive away from the line (hard boundary, `lineGuard`)
3. **GOAL** — ball in the catchment zone (`hasBall`) → drive toward the goal, align, shoot as soon as the shot points between the posts
4. **BALL** — ball seen (up to 400 ms after last sighting) → approach it: far away via A* pathfinding to a point behind the ball, close up by orbiting according to the IR angle
5. **SEARCH** — no ball in sight → drive to the waiting position
