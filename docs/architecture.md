# Architecture

Description strictly based on the code of the two repos teensy_code and esp32_code.

> Detailed UML class diagrams (visibilities `+`/`-`, methods, attributes) are available on [UML diagrams](uml.md).

## Division of labor: why two boards?

``` mermaid
--8<-- "diagrams/system-architecture.mmd"
```

[:material-download: download `system-architecture.mmd`](diagrams/system-architecture.mmd){: download }

- The **ESP32-S3** measures heading (BNO055) and the 4 wall distances (XM125 radar) and **fuses the field position from odometry (measured wheel speeds) + radar** — 1D Kalman per axis (`calculatePosition()`). It also operates the radio link to the partner robot.
- The **Teensy 4.0** receives position and heading from the ESP32, reads the IR ring and lines, controls heading with ADRC/PID, drives the motors and plays the tactics including A* pathfinding and shooting.
- The **two robots** of the team exchange positions, ball, `hasBall`, battery voltage and strategy via the ESP-NOW bridge (`esp_link`).

The split follows the code: everything that needs time budgets on the Teensy (tactics, A*, controllers, motor PWM) stays there; everything about radar timing and the IMU lives on the ESP32. Both boards include the same `systemlib`, but with different building blocks active (Teensy: IR/lines/motors; ESP32: radar/BNO).

## Data flow at a glance

``` mermaid
--8<-- "diagrams/data-path.mmd"
```

[:material-download: download `data-path.mmd`](diagrams/data-path.mmd){: download }

## Teensy ↔ ESP32: `DataSync` (comProtokoll)

`lib/comProtokoll/comProtokoll.h` defines the `DataSync` class — **the same interface on both devices**, the implementation lives per device in its own `.cpp` (including `Serialsync.h` as the serial transport). Both sides maintain the same fields; one board writes, the other reads. This keeps the structures guaranteed in sync.

The serial packet format stays 8 bytes. Changed values are queued by their `SyncPrio` and sent by the scheduler with the earliest deadline first; minimum intervals per value limit frequent changes. A token bucket limits the send rate to **40,000 bytes/s** with an **80-byte burst** by default. Before writing, the sender checks `availableForWrite()` so a full TX buffer does not block the loop. The priority classes range from CRITICAL (e.g. position, heading, wheel speeds) via HIGH (states and ball position) and NORMAL (partner data) to LOW (diagnostic values such as cycle times and battery voltage).

SerialSync can register up to **64 variables**; the current link registers **49 values** (IDs 1–49). Rejected registrations are counted by `regFailed()` and reported once by the Teensy as a PDS error.

The default values for minimum interval and deadline are:

| Priority | Minimum interval per value | Deadline |
|---|---:|---:|
| CRITICAL | 2 ms | 3 ms |
| HIGH | 5 ms | 15 ms |
| NORMAL | 20 ms | 60 ms |
| LOW | 100 ms | 400 ms |

``` mermaid
--8<-- "diagrams/datasync-sequence.mmd"
```

[:material-download: download `datasync-sequence.mmd`](diagrams/datasync-sequence.mmd){: download }

### ESP32 → Teensy

| Field | Content |
|---|---|
| `PositionX`, `PositionY` | field position [cm], fused on the ESP32 from odometry + radar (1D Kalman) |
| `Position_Cert` | plausibility of the position (0…1) |
| `Position_AtGoal`, `Position_XVal`, `Position_YVal` | goal correction valid / axis valid |
| `BNO_Heading` | heading in degrees (±180, with decimals) |
| `BNO_Calib` | BNO055 calibration status |
| `SW_Bits` | SwitchBoard state (ESP reads IC1/IC2, Teensy evaluates) |
| `Sensor_Mask` | which sensors the SensorGuard on the ESP has switched off |
| `Cycle_min/avg/max`, `Cycle_time` | loop times of the ESP32 in µs (1 s window) — the Teensy outputs them |
| `Radar_Dist[4]`, `Radar_Strenght[4]`, `Radar_Peaks[4]`, `Radar_Con[4]` | XM125 values for front, right, back and left (SerialSync IDs 34–49) |

The Teensy's PDS channels 140–155 mirror the radar values; motor diagnostics use 156–167, and sketch channels start at 168.

### Teensy → ESP32

| Field | Content |
|---|---|
| `Motor_SpeedVL/VR/HL/HR` | **measured** wheel speeds (`Speed_real`) — feed the position fusion on the ESP32 |
| `BallPositionX`, `BallPositionY` | ball position on the field (from the IR ring) |
| `hasBall` | ball in the capture zone (LDR) |
| `Strategie` | current strategy |
| `BatteryVoltage` | battery voltage [V] |
| `BallPath` | A* path length to the ball [cm], −1 = unknown |

### Robot ↔ robot (fields 2)

The ESP-NOW bridge puts the partner data into the same `DataSync` fields with suffix `2`:

`espCon` (link up), `PositionX2/Y2`, `BallPositionX2/Y2`, `hasBall2`, `Strategie2`, `BatteryVoltage2`, `BallPath2`. The tactics could derive agreements from this (e.g. who takes the ball); the current tactics program reads the partner values but does not yet use them in decisions.

## ESP32 ↔ ESP32: `esp_link` (ESP-NOW)

`lib/esp_link/esp_link.h` in esp32_code — an **ESP-ESP WiFi bridge** for the team exchange:

- Packet types: `MSG_HELLO` (search via broadcast, every 200 ms), `MSG_ACK` (reply, unicast), `MSG_DATA` (payload, every 10 ms while connected)
- Timeout: 1000 ms without reception → link counts as disconnected
- Channel: `LINK_CHANNEL 1`, must be the same on both boards; `DEVICE_NAME` is adapted per board (default `"ESP2"`)
- `LinkPacket` (packed struct): `magic 0xA5`, `type`, own position `x/y`, ball position `ball_x/ball_y`, `battery`, `ballPath`, `strategie (int32)`, `hasBall (u8)`. Both ESPs must be flashed with the same packet version — packets with the wrong length are discarded.
- Reception runs from the WiFi callback into a buffer (`rxPending`) and is processed in `update()` — the callback itself stays short.
- Status LED: pin 21 on the XIAO, **active low**; blinks every 250 ms when disconnected.

## SensorGuard: time budgets instead of blockades

Both programs use `SensorGuard` (present in both repos):

1. Every expensive sensor operation is registered with a budget in µs — e.g. `sys.guards.add(gLink, SB_ESP_LINK)` for the ESP-NOW update on the ESP32.
2. The operation is wrapped in `guard.begin()` … `guard.end()` for measurement. `allow()` asks beforehand whether the budget was exceeded in the last cycle.
3. At the end of the cycle `sys.guards.endCycle(...)` reports the total cycle time. If a culprit exceeds the warning threshold, it is **switched off** for the following cycles — the robot keeps running, only the expensive sensor pauses.
4. The Teensy sees via `Sensor_Mask` in the `DataSync` which ESP sensors are currently throttled — the position rating (certainty) can account for that.

Consequence for your own extensions: new code should also wrap expensive blocks in a budget, otherwise it can blow up the cycle time and switch off a sensor.

## Cycle-time monitoring (all the way to the GUI)

The path of the cycle time in the code:

1. The ESP32 stops the cycle time in `loop()` (`elapsedMicros cycle_tim`).
2. `sys.guards.endCycle(...)` maintains min/avg/max over a 1 s window.
3. The values land as `Cycle_min/avg/max/Cycle_time` in the `DataSync`.
4. The Teensy outputs them via PDS (system channels 0–138, radar 140–155, motor diagnostics 156–167; sketch channels from 168) — so you can see on the debug/GUI client immediately when the ESP stumbles.

## Tactics state machine (Teensy)

The main program `src/claudeTactic_Standard_NoDribbler.cpp` works per cycle in this priority (details: [Teensy Tactics](teensy-tactics.md)):

1. **STOP** — start switch/RCJ module not active → stop everything
2. **LINE** — line sensor sees white → override *everything* and drive away from the line (hard boundary, `lineGuard`)
3. **GOAL** — ball in the capture zone (`hasBall`) → drive toward the goal, aim, shoot as soon as the shot points between the posts
4. **BALL** — ball seen → approach: far away via A* pathfinding to a point behind the ball, close via orbiting by IR angle
5. **SEARCH** — no ball in sight → drive to the waiting position

## Important timing constants in the interplay

| Timer | Value | Effect |
|---|---|---|
| ESP-NOW `MSG_HELLO` | 200 ms | searching for the partner while disconnected |
| ESP-NOW `MSG_DATA` | 10 ms | team data rate while connected |
| ESP-NOW timeout | 1000 ms | afterwards the link counts as disconnected |
| DataSync (serial) | every cycle | both sides fill/read in every loop |
| Kicker pulse | 30 ms | `KICK_PULSE_MS`, then stop in every cycle |
| Kicker cooldown | 1200 ms | no second shot before it |
| Line-guard active window | 180 ms | escape angle stays effective after the last white |
| A* replanning | 300 ms | plus on target change / obstacle movement > 8 cm |
| Position age | 1000 ms | afterwards certainty falls to 0 |
