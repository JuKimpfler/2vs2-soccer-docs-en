# Teensy Code

Repo: [koalas/2vs2_soccer/teensy_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code) (branch `master`)

PlatformIO project for the **Teensy 4.0**.

## Repository layout

```
src/                    current program (only ONE sketch may live here)
lib/                    libraries (built automatically)
test/                   tests
docs/                   doc files inside the repo (incl. PDS channel map)
tools/                  helper scripts (e.g. sync_pds.py)
pcbs/                   references to the PCBs
platformio.ini          PlatformIO configuration
extra_script.py         registers custom targets (build+BT upload Node1/2/both)
```

## PlatformIO configuration (`platformio.ini`)

- Board `teensy40`, upload via `teensy-cli`, monitor at 250 000 baud
- `board_build.f_cpu = 600000000L` — 600 MHz is the nominal frequency of the i.MX RT1062. Overclockable to 720–1008 MHz; **912 MHz** is the highest clock verified by the team (pathfinding measurement series) but runs at a constant ~80 °C in games — otherwise use 816 MHz or add a heatsink. Chip temperature is in PDS channel 6 (`CPU_Temp`).
- PDS telemetry: channels 0–139 are permanently assigned by `systemlib::setupPDS()`, the sketch gets channels from `PDS_AUTO_CHANNEL_BASE=140` on
- Debug UART: `UART_DBG=Serial1` (DBG-INTERCON on Teensy 0/1, Main V2.0)
- Two build modes: **Game** (no debug signals, runtime-optimized) and **Test** (with PDS/serial output, may cost runtime) — switched via `-DPDS_Mode`
- Versioning via `BUILD_DATE`/`BUILD_TIME`/`BUILD_VERSION`

## Main program: `src/claudeTactic_Standard_NoDribbler.cpp`

Standard tactics **without dribbler** (the dribbler variant is identical except for `TACTIC_USE_DRIBBLER` — always carry changes into both files). To flash it, copy it into `src/`; only one sketch may live there.

### Flow per `loop()` cycle

```cpp
sys.readSensors();   // sensors + controller + motors + debug (from systemlib)
worldUpdate();       // fill the world model (position, ball, lines, ...)
kickerUpdate();      // kicker/dribbler recharge
debugPrint();        // optional: status line every 200 ms (TACTIC_DEBUG=1)

// 1. STOP   no start (RCJ module/start switch) -> halt everything
// 2. LINE   line sensor sees white -> override everything, drive away
// 3. GOAL   hasBall -> drive to the goal, align, shoot
// 4. BALL   ball seen -> approach (A* or orbiting)
// 5. SEARCH no ball -> waiting position (HOME_X/HOME_Y)
```

### Ball approach (`goForBall`)

- **Ball far away** (and position + ball position valid): A* pathfinding (`pathTo` → `moveToPointAvoid` in `systemlib`) to a point **behind** the ball, which is set as an obstacle.
- **Ball close** (hysteresis: enter at 38 cm, exit at 50 cm): orbit and capture directly by the IR angle — works even without any position.
- The orbiting side is latched when the robot stands *in front of* the ball; it then drives on the side of the field center so an accidentally pushed ball rolls outward.
- Without dribbler, the robot already faces the goal while capturing (`pref`), because pushing only works straight ahead.

### Goal approach (`attack`)

- Drive to the goal with the ball, dribbler on, `aimHeading` limits the rotation toward the goal (`AIM_MAX_DEG`).
- The kick fires when `shotOnGoal()` computes a hit between the posts (with `KICK_GOAL_MARGIN_CM` clearance), the heading matches, and the ball is closer than `KICK_RANGE_CM` to the goal line.
- Without position: blind straight ahead toward the opponent goal, shoot after `BLIND_KICK_MS`.
- If the ball is stuck for longer than `ATTACK_TIMEOUT_MS`, it shoots anyway as soon as the shot direction roughly points at the goal.

### Line handling

- **Soft boundary** (`fieldGuard`): target points are pulled into the allowed field, direct drives toward the line are decelerated. The robot center stays inside the line (`SOFT_MARGIN`) and outside both penalty areas (80 × 25 cm) — otherwise "out of bounds" costs 1 minute.
- **Hard boundary** (`lineGuard`): when a line sensor sees white (48 sensors in a 7.5° grid), *everything* is overridden and the robot drives away at `LINE_ESCAPE_SPEED`, sustained for `LINE_CLEAR_MS`. A sensor reporting white continuously for longer than `LINE_STUCK_MS` is ignored.

### Settings

All tuning knobs live in the `cfg` namespace at the top of the file, grouped by field (182 × 243 cm, goals 60 cm, penalty areas), line sensors, IR ring (`IR_ANGLE_SIGN`, `IR_DIST_TO_CM`, …), kicker/dribbler (`KICK_PULSE_MS`, `KICK_COOLDOWN_MS`, …), driving (speeds, hystereses) and waiting position. The comment block at the top of the file lists the checks before the first game (signs of IR angle/line sensors, `KICK_PULSE_MS`, …).

### Angle convention

Degrees, **0 = toward the opponent goal (+Y)**, positive = counterclockwise (left) — the convention of `systemlib::moveToPoint()`.

## `systemlib` (main library)

The tactics work exclusively against `systemlib` — it creates all sensor/actuator instances, initializes and reads them cyclically. The detailed documentation lives in the repo:

- [lib/systemlib/systemlib.md](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/systemlib/systemlib.md) — instances (I2C buses, expanders, ADCs), heading controller (ADRC/PID), `readSensors()` flow, MotorData, API overview, known issues (German)
- [lib/systemlib/Bewegungsfunktionen.md](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/systemlib/Bewegungsfunktionen.md) — driving/movement API (German)
- [lib/README](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/README) — conventions: sublibs have exactly two files, `give`/`set` functions; parameters in `lib/include/`

Quick overview of the libraries attached to `systemlib` (from the repo tree):

| Library | Purpose |
|---|---|
| `IR` | IR ball sensing (IR ring) |
| `ADC108S102` | 8-channel ADC (motor currents, 6x line ADCs) |
| `LineDetector` | line/field boundary detection |
| `SRF08` | ultrasonic distance sensor |
| `INA219` | voltage/current measurement (main/motor circuit) |
| `TCA9534DW` | GPIO expanders (motors, power enables, switch board) |
| `Regler` | PID/ADRC heading controller |
| `Cam` | camera connection |
| `PMW3389` | optical flow mouse |
| `PDS` | telemetry/remote control over UART (copy of the `Robotic_PDS` repo, synced via `tools/sync_pds.py`, channel map in `docs/PDS_Belegung.md`) |
| `ConfigMenu` | settings/config menu |
| `fancyBTN` | button handling |
| `SensorGuard` | time budgets per sensor, shutdown on cycle overruns |
| `comProtokoll` | `DataSync` interface to the ESP32 (see [Architecture](architecture.md)) |
| `pathfinding` | A* pathfinding, used by the tactics (`BallPath` = path length to the ball) |
| `Utils` | helpers |
| `systemlib` | see above |

## Build and flash

```bash
pio run              # build
pio run -t upload    # flash
pio device monitor   # serial output
```

The PlatformIO sidebar additionally offers custom targets for build + BT upload to Node1/Node2/both (via `extra_script.py`). CI runs as a GitLab pipeline (`.gitlab-ci.yml`).
