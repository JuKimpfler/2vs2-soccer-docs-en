# Teensy Code

Repo: koalas/2vs2_soccer/teensy_code (branch `master`)

PlatformIO project for the **Teensy 4.0**. This chapter covers project structure, build system, CI and the `systemlib`. The tactics themselves are described in their own chapter, [Teensy Tactics in Detail](teensy-tactics.md).

## Repository layout

```
src/                    current program (only ONE sketch may live here —
                        two at once cause a linker error, setup defined multiple times)
lib/                    libraries (PlatformIO builds everything under lib/ automatically)
test/                   tests
docs/                   doc files inside the repo (incl. PDS channel map)
tools/                  helper scripts (e.g. sync_pds.py)
pcbs/                   references to the PCBs
platformio.ini          PlatformIO configuration
extra_script.py         registers custom targets (build+BT upload Node1/2/both)
.gitlab-ci.yml          CI: firmware build + cppcheck
```

## PlatformIO configuration (`platformio.ini`)

| Setting | Value | Meaning |
|---|---|---|
| Board | `teensy40` | Teensy 4.0 |
| Upload | `teensy-cli` | flashing via the Teensy CLI |
| Monitor | 250 000 baud | serial output |
| `board_build.f_cpu` | `600000000L` | CPU clock, see below |
| `lib_deps` | Adafruit SSD1306, Adafruit GFX | display connection |

### CPU clock

600 MHz is the nominal frequency of the i.MX RT1062; anything above is overclocking. The Teensy core raises the core voltage for it (816 MHz = 1.425 V, 912 MHz = 1.525 V, 1008 MHz = 1.575 V; NXP recommends max. 1.3 V). Selectable: 600 / 720 / 816 / 912 / 960 / 1008 MHz.

- **912 MHz** is the highest clock with evidence in the team (pathfinding measurement series) — but pushes `CPU_Temp` to ~80 °C permanently during a game.
- Otherwise: take 816 MHz or attach heatsinks; 960/1008 MHz only with heatsinks.
- At 85/90 °C the core raises an alarm or halts.
- Chip temperature is available in **PDS channel 6 (`CPU_Temp`)**.

### Build flags (selection)

| Flag | Meaning |
|---|---|
| `BUILD_DATE`/`BUILD_TIME`/`BUILD_VERSION` | versioning variables |
| `-O2` | optimization level 2 |
| `-Wall` | enable warnings |
| `ACTIVE_CHANNELS=200` | PDS channels with names/binding (≤ `MAX_FLOATS=200`) |
| `PDS_AUTO_CHANNEL_BASE=168` | channels below 168 are reserved for `systemlib::setupPDS()` (radar on 140–155 and motor diagnostics on 156–167); the sketch gets its own automatically from 168. Without this flag the sketch would overwrite the system channels; a too-small value aborts the build (`static_assert` in `setupPDS()`) |
| `UART_DBG=Serial1` | debug UART: Main V2.0 routes the DBG-INTERCON to Teensy 0/1 = Serial1. Must be in the ini because `params_PDS.h` does not see `enum.h` |
| `PDS_MAX_UNITS=64` | `setupPDS()` alone assigns 30 units; 64 entries cost 576 bytes of RAM, without reserve `PDS.setUnit()` silently drops the unit |
| `PDS_Mode` | **D_Mode_Game** (build without debug signals, runtime-optimized) or **D_Mode_Test** (with PDS/serial output, may have delayed runtime) |

### PDS telemetry

- The PDS library (telemetry/remote control) lives in `lib/PDS` and is a copy from the `Robotic_PDS` repo; it is updated with `python tools/sync_pds.py`.
- Channel assignment: [PDS channel allocation](libs/pds.md#channel-allocation); channel plan: `lib/PDS/pds_channels.h`.
- Optional switchable fine settings (commented out in the ini): descriptor repetition, event queue, firmware version for the GUI, GUI settings, non-blocking operation (`PDS_UPDATE_BUDGET_US`, `PDS_UPDATE_PANIC_US`, RX byte budget).
- Motor feedback is considered plausible when AO2 is between 100 and 3200 mV. Outside that range, `updateMotors()` sets the measured speed to 0 rather than treating an output rail as full reverse speed in PDS and odometry; implausible AO1 readings set the current to 0. The raw voltages remain visible for diagnosis.

## `systemlib` — the main library

`systemlib` is the **only library the main program needs to include**. It creates all sensor and actuator instances, initializes them, reads them cyclically and exposes the values through `give*()`/`set*()` functions. The tactics work exclusively against this interface, not against the drivers.

The systemlib interface and further docs are available in the repo:

- lib/systemlib/systemlib.h — public `systemlib` interface
- [lib/Move/Bewegungsfunktionen.md](libs/movement-functions.md) — complete driving API of the movement library
- [lib/README](libraries.md#conventions) — conventions

### Sketch skeleton

```cpp
#include <systemlib.h>

systemlib sys;

void setup() {
    sys.initialize();
}

void loop() {
    sys.readSensors();          // sensors + controllers + motors + debug

    sys.setHeading(0.0f);       // target heading [rad]
    float u = sys.giveHeadingController();

    MotorData m = sys.giveMotorData(MotorVL_ID);
    m.Speed  = 50;              // 0..100 %
    m.Dir    = true;
    m.Enable = true;
    sys.setMotorData(m);
}
```

### `readSensors()` — flow per cycle

1. Capture cycle time (`cycleTime`, `cycleTime_us`); `guards.endCycle()` — if > `CYCLE_WARN_US` (10000 µs) the SensorGuard switches off the culprit
2. `delay(debugTimeout)` — blocking pause, **set to 0 in the init** (`setDebugTimeout(0)`); only relevant for tests
3. `Cam1.Update(BNO_OrbitDir)` / `Cam2.Update(...)` (< 1 µs) — goal bearing of the OpenMV cameras
4. `readIR()` (≈ 260 µs) — read the IR ring, rotate the ball angle into the field frame, convert the distance via LUT
5. `updateArray()` (< 1 µs), `updateLine()` (≈ 250 µs) — line ADCs → LineDetector
6. `readExpanders()` (≈ 200 µs) — switches/buttons/start/RCJ, I2C access every 50 ms
7. `datasync.update()` (2–4 µs) — **take position/heading from the ESP32**, `Motor_Speed*` = measured wheel speeds
8. `updateBallPath()` (A* path length to the ball), ball position/`hasBall`, `updateTeamBall()` (own ball, otherwise partner)
9. Battery/power values (game mode 10 Hz); in test mode additionally the PDS telemetry
10. `updateHeadingController()` → `updateMotors()` (70–160 µs) → `kickUpdate(100)` — maintains the 100 ms kicker pulse and reliably resets the output pin
11. Reset the `BNO_Calib` flag after 200 ms

All sensors and their wiring in detail: [Sensor libraries](sensors/index.md).

### Hardware switches (`SYS_EN_*` in `params.h`)

Every board/sensor can be switched off via a flag (`1` = on, default). When off, it is neither set up nor read, values stay 0. Overridable via `build_flags`, e.g. `-DSYS_EN_RADAR=0`:

| Flag | Affects | When off |
|---|---|---|
| `SYS_EN_BNO` | BNO055 | heading stays 0 |
| `SYS_EN_RADAR` | 4x XM125 | saves several seconds of startup; position only from odometry |
| `SYS_EN_LINE` | 6x line ADCs | no line detected, `giveADC()` = 0 |
| `SYS_EN_POWER` | INA219 battery/motor | voltages/currents = 0 |
| `SYS_EN_SWITCHBOARD` | SW_EXP, Button_EXP | switches/buttons/start/RCJ = false |
| `SYS_EN_MOTORS` | Motor12/34_EXP, ADC_Motor | `updateMotors()` does nothing, PWM stays 0 |

### Heading controller (ADRC/PID)

`setupHeadingController(bool useADRC = true)` selects the controller type. ADRC is used by default; `setupHeadingController(false)` still selects PID. For both types an Instant and a Slow turn profile are created and computed in parallel:

- **ADRC (default):** Instant profile with order `SECOND`, `wc = 15`, `wo = 80` (≈ 5× `wc`), `b0 = 8` and `outputRateLimit = 6`; Slow profile with `wc = 6`, `wo = 30` and `outputRateLimit = 3`.
- **PID:** Instant profile defaults to `Kp/Ki/Kd = 0.6/0/0`, Slow profile has `Kp = 0.08` and `outputRateLimit = 3`; the D term is filtered and, with `sampleHoldDerivative`, only recomputed when a new heading value arrives from the ESP. The D-term sign is configurable with `HEADING_PID_D_SIGN` (default `-1`).

`moveDir()`, both `moveToPoint()` variants and `movePath()` optionally accept `Slow = true` to use the slower turn profile; without the parameter Instant still applies. An `ArrayPoint` can also select the profile via its `Slow` field. `HEADING_SLOW_WC`, `HEADING_SLOW_WO`, `HEADING_SLOW_KP` and `HEADING_SLOW_RATE` override the Slow parameters via build flags. According to the source code, the Slow values are starting points and not yet proven on the robot.

The controller computes internally in radians; `setHeading()` therefore expects the target in radians.

### Test sketch (`src/test.cpp`)

The test sketch uses the PID heading controller (`setupHeadingController(false)`).
Its switch modes are gated by the start signal; switch 2 is the system motor
enable/kill and is not a test mode:

| Control | Function |
|---|---|
| Start | Enables the test; without it the motors remain stopped |
| SW1 | Hold heading at 0° (PID test) |
| SW2 | Motor enable; turning it off invokes the system kill in `updateMotors()` |
| SW3 | Drive straight at 40% with heading PID |
| SW4 | Drive to the field-centre target (91, 121 cm) with PID |
| SW5 | Individual motor test at 30% while a button is held |

When Start is enabled, the test selects the first active mode in this order:
SW1, SW3, SW4, then SW5. If none is active, the motors are stopped.

In the SW5 test, active-low BTN1, BTN2, BTN3 and BTN5 drive HR, HL, VL and VR,
respectively; BTN4 has no motor assigned.

The `PID_P` and `PID_D` GUI parameters default to 0.6 and 0, respectively,
the values tuned on the robot. A GUI `PID_P` value of zero is ignored (the
active `Kp` is retained) and produces a one-time warning, avoiding D-only
heading control. PDS test plots include the target/error/output, GUI and
active PID values, wheel omega, and movement progress/arrival status.

``` mermaid
--8<-- "diagrams/test-sketch-flow.mmd"
```
[:material-download: download `test-sketch-flow.mmd`](diagrams/test-sketch-flow.mmd){: download }

### Drive-direction calibration

Use SW3 (straight drive) to check the forward direction, SW5 to check which
individual wheel runs, and SW1 to check rotation. `WHEEL_SIGN_*` corrects an
individual wheel's electrical direction; `MOVE_FWD_SIGN` corrects the forward
component, and `MOVE_WHEEL_ANGLE_OFFSET` corrects a shared wheel-angle offset.
These settings are in [`params.h`](libs/parameters.md#omni-drive-direction-signs).
The following diagonal-drive observations help identify a wheel sign to try:

| Observed drive | Sign adjustment to try |
|---|---|
| Straight backwards | Set all four `WHEEL_SIGN_*` values to `-1` |
| Diagonal forward-left | Try `WHEEL_SIGN_VL` or `WHEEL_SIGN_HR` at `-1` |
| Diagonal forward-right | Try `WHEEL_SIGN_VR` or `WHEEL_SIGN_HL` at `-1` |
| Diagonal backward-left | Try `WHEEL_SIGN_VL`, `WHEEL_SIGN_HL` and `WHEEL_SIGN_HR` at `-1` |
| Diagonal backward-right | Try `WHEEL_SIGN_VL`, `WHEEL_SIGN_VR` and `WHEEL_SIGN_HL` at `-1` |

If the robot still drives at a constant diagonal angle after the wheel signs
are correct, adjust `MOVE_WHEEL_ANGLE_OFFSET` (for example, test `+45` and
`-45`). Confirm that SW1 still rotates the robot in place toward its heading
setpoint.

### Position — comes from the ESP32

The Teensy does **not** compute the position itself: after `datasync.update()`, `readSensors()` takes it from the `DataSync` — the ESP32 fuses odometry + radar there (1D Kalman per axis). Details: [ESP32 code](esp32-code.md#position-determination-systemlib-on-the-esp32) and [Sensor libraries](sensors/fusion.md).

```cpp
PositionData p = sys.givePosition();   // X, Y [cm], Certainty 0..1, AtGoal, XValid/YValid
if (p.Certainty > 0.5f) { /* position is trustworthy */ }
```

**BNO_Valid:** when the BNO bit (`SB_ESP_BNO`) is missing from the DataSync `Sensor_Mask`, the heading controller outputs 0 — the motors stay on, translation keeps running. When the BNO returns, `resetHeadingController()` resets the controller.

### Movement functions — the driving API

The movement logic lives in the `lib/Move` library (class `Move`); `systemlib` owns the instance and exposes it through wrappers. When initializing, `systemlib` connects the hardware accesses for position, heading, controller output and wheel commands via `MoveHooks`. This lets `Move` implement movements, point arrays and A* path planning without accessing sensors or motor drivers directly. Details incl. all parameters: [Bewegungsfunktionen.md](libs/movement-functions.md).

``` mermaid
--8<-- "diagrams/movement-flow.mmd"
```
[:material-download: download `movement-flow.mmd`](diagrams/movement-flow.mmd){: download }

```
movePath()              path planning: A* around ball and partner
        │  creates waypoints
        ▼
Point array             setPointArray / startArray / updateArray ...
        │  drives point by point, advances
        ▼
moveToPoint()           one target, speed pattern, arrival circle, angle
        │
        ▼
setOmniWheelDir()       direction + speed + rotation → 4 motors
```

- **`moveToPoint(X, Y, SpeedPattern, MaxSpeed, MinSpeed, Andrehwinkel, Slow = false)`** — drives to the point while turning toward the target angle. `Slow = true` uses the Slow instead of the Instant turn profile. The speed follows one of **19 speed patterns** (`SPattern_Linear`, `SPattern_Trapezoid`, `SPattern_LateBrake`, …); the arrival circle (`MOVE_ARRIVE_CM`, 4 cm) counts as arrived, below it a 3 cm hysteresis applies, the start is limited to 600 %/s. Call every cycle.
- **Point array (routes)** — list of `ArrayPoint`s (own target, own angle, own pattern, `HoldMs`, optional pass-through point `PassCm` and `Slow` for the turn profile). States: `Idle → Running → Finished` (plus `Paused`); advancing on arrival circle + angle tolerance (5°) + wait time.
- **`movePath(X, Y, Pattern, Max, Min, angle, Slow = false)`** — A* plans on a grid of **90 × 120 cells (≈ 2 cm per cell)** around ball and partner; the cell path is simplified to free straight lines, intermediate points are driven through, and only the last leg runs the pattern with arrival circle. `Slow = true` selects the Slow turn profile. A fully enclosed target is snapped to a free cell within `PF_SNAP_RADIUS` (default: 6 cells). If planning fails, it drives straight or stands — first without the ball, then without obstacles, and finally depending on `PF_FALLBACK_DIRECT`.
- **Time-slice search:** by default A* computes at most `PF_SLICE_US` (150 µs) per cycle and continues the search in subsequent cycles; an existing route keeps being driven meanwhile. Replanning on changed target/pattern/speed, obstacle movement > 8 cm (no sooner than 50 ms) or every 300 ms while driving; after a failed search only after 1,000 ms.
- `resetMoveProfile()` / `resetArray()` / `resetPathPlan()` reset the drive profile, the point array or everything — **call `resetPathPlan()` on every mode change**.
- Important: `systemlib::readSensors()` calls `updateArray()`. While the pathfinder's point array is running, it overrides every direct motor command.

## Libraries in `lib/`

An overview of all libraries in use (Teensy **and** ESP32) is available under [Libraries](libraries.md). The libraries living in `lib/`:

| Library | Purpose |
|---|---|
| `systemlib` | main library (see above) |
| `IR` | IR ball sensing (IR ring, 16 sensors, calibration with offset/gain) |
| `ADC108S102` | 8-channel ADC: `ADC_Motor` (CS 30) + `ADC_Line1…6` (CS via 74HC138 on 31/32/33) |
| `LineDetector` | line/field boundary detection |
| `INA219` | main (0x40) and motor circuit (0x41) on `Wire1`, 15 A shunt |
| `TCA9534DW` | GPIO expander: `SW_EXP`/`Button_EXP` (SwitchBoard IC1/IC2, 0x26/0x27), `Motor12_EXP`/`Motor34_EXP`/`Power_EXP` (Main IC9/IC7/IC8) |
| `Regler` | PID/ADRC heading controller (tuning guides in the repo) |
| `Cam` | camera connection |
| `PDS` | telemetry/remote control (copy from `Robotic_PDS`, sync with `tools/sync_pds.py`) |
| `ConfigMenu` | settings/config menu |
| `fancyBTN` | `BTN1…BTN5`, parameters (50, 6, 8, true) → 100 ms double click, 3 s long press, 8 ms debounce |
| `SensorGuard` | time budgets per sensor; `endCycle()` switches off the culprit on cycle overrun |
| `comProtokoll` | `DataSync` interface to the ESP32 (see [Architecture](architecture.md)) |
| `Move` | movement library for OmniDrive, drive profiles, point arrays and A* path planning |
| `pathfinding` | A* library, used by `movePath()` |
| `Utils` | helper functions |

## CI (`.gitlab-ci.yml`)

- **`build:teensy40`:** `pio run -e teensy40` on every push; the resulting `firmware.hex`/`firmware.elf` is attached as an artifact (4 weeks) — flash without a local build. The toolchain is cached under `$CI_PROJECT_DIR/.platformio` (~200 MB saved per pipeline); the build folder `.pio` is deliberately **not** cached so every pipeline builds cleanly from zero.
- **`check:cppcheck`:** `pio check --fail-on-defect high` with `allow_failure: true` — static analysis does not block until the existing findings are fixed.

## Building and flashing

```bash
pio run              # build
pio run -t upload    # flash
pio device monitor   # serial output
```

Additional custom targets for build + BT upload on Node1/Node2/both appear in the PlatformIO sidebar (via `extra_script.py`).

## Known issues

- `delay(debugTimeout)` is set to 0 in the init (`setDebugTimeout(0)`) — nothing blocks in game operation; adjustable for tests via `setDebugTimeout()`.
- IR raw-data output disabled via `#if false`; the distance conversion exists (`xAusY`/LUT), see [Sensor libraries](sensors/ir-ring.md).
- Controllers are created with `new` and never freed.
- `MotorData::Break`, `Dir_real`, `Speed_diff`, `is_running` are never evaluated; the dribbler is not driven in `updateMotors()`.
- `src/Test-Controller.cpp` does not compile in this state (calls non-existent functions).
