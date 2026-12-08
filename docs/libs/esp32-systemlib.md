# systemlib — main library (hardware abstraction)

> This page mirrors `lib/systemlib/systemlib.md` from the esp32_code repo (branch `master`).

`systemlib` is the **only library the main program has to include**. It creates
all sensor and actuator instances, initialises them, reads them cyclically and
provides the values via `give*()`/`set*()` functions. The tactics work
exclusively against this interface, not against the drivers.

Files: `systemlib.h`, `systemlib.cpp`

---

## Structure

```
Main program (src/)
        │
        ▼
   systemlib  ─────────────────────────────────────────────┐
        │                                                  │
   ┌────┴─────┬─────────┬─────────┬─────────┬─────────┐   │
   ▼          ▼         ▼         ▼         ▼         ▼   ▼
 BNO055     IR ring    SRF08     INA219   TCA9534DW  ADC108S102
                                                              │
                         PID / ADRC ◄── Heading   PDS ◄── Debug
                                        commlib ◄── Partner robot
```

Conventions from `lib/README`: `systemlib` is the main library,
parameters live in [`include/`](parameters.md), sub libraries have exactly
two files and `give`/`set` functions.

---

## Instances (global in `systemlib.cpp`)

| Instance | Type | Bus / address |
|---|---|---|
| `BNO` | [BNO055](../sensors/bno055.md) | `I2C_BNO` (`Wire`), `0x28` |
| `ir_ring` | [IR ring](../sensors/ir-ring.md) | `I2C_IR` (`Wire`), `0x0A` |
| `INA219_Main` | [INA219](../sensors/ina219.md) | `I2C_MAIN` (`Wire1`), `0x40` |
| `INA219_Motor` | INA219 | `I2C_MAIN` (`Wire1`), `0x41` |
| `SW_EXP` / `Button_EXP` | [TCA9534DW](../sensors/io-expander.md) | `I2C_SW` (`Wire`), `0x26` / `0x27` (SwitchBoard IC1 / IC2) |
| `Motor12_EXP` / `Motor34_EXP` / `Power_EXP` | TCA9534DW | `I2C_MAIN` (`Wire1`), `0x22` / `0x20` / `0x23` (Main IC9 / IC7 / IC8) |
| `ADC_Motor` | [ADC108S102](../sensors/adc.md) | `SPI`, CS 30 |
| `ADC_Line1`…`ADC_Line6` | ADC108S102 | `SPI`, CS via 74HC138 on 31/32/33, address 0…5 |
| `BTN1`…`BTN5` | [fancyBTN](../sensors/buttons.md) | – |
| `PDS` | `lib/PDS/PDS.md` | `UART_DBG` (`Serial1`) |
| `communication` | `lib/commlib/commlib.md` | – |
| `headingControllerA/P` | ADRC / PID | – |

---

## Configuration

### Hard-set in `initialize()`

| Setting | Value |
|---|---|
| `Wire` / `Wire1` clock | `400 000` Hz |
| `USBC_UART` baud rate | `115200` |
| `INA219_*.setMaxCurrentShunt(...)` | `15` A (shunt = default 0.002 Ω) |
| SRF08 `setEMAAlpha(...)` | `0.25f` (all four) |
| SRF08 `setJumpThreshold(...)` | `50` cm (all four) |
| `setDebugTimeout(...)` | `5` ms |
| `setupHeadingController(...)` | `true` → **ADRC** |
| Expander direction | `Motor12_EXP`/`Power_EXP` = output, `Motor34_EXP` = output except P6/P7, `SW_EXP`/`Button_EXP` = input |
| Enables (`Power_EXP`) | VMOT, VDRIB, light barrier, line LEDs on; Intercon-3V3 on (LOW) |
| fancyBTN parameters | `(50, 6, 8, true)` → 100 ms double click, 3 s long press, 8 ms debounce |

### Hardware on/off (`SYS_EN_*` in `params.h`)

Every board/sensor can be switched off via a flag (`1` = on, default). When
switched off it is neither set up nor read; the values stay 0. Also
overridable via `build_flags`, e.g. `-DSYS_EN_RADAR=0`.

| Flag | Affects | When off |
|---|---|---|
| `SYS_EN_BNO` | BNO055 | heading stays 0 |
| `SYS_EN_RADAR` | 4x XM125 | saves several seconds at startup; position from odometry only |
| `SYS_EN_LINE` | 6x line ADC | no line detected, `giveADC()` = 0 |
| `SYS_EN_POWER` | INA219 battery/motor | voltages/currents = 0 |
| `SYS_EN_SWITCHBOARD` | SW_EXP, Button_EXP | switches/buttons/start/RCJ = false |
| `SYS_EN_MOTORS` | Motor12/34_EXP, ADC_Motor | `updateMotors()` does nothing, PWM stays 0 |

`Power_EXP` (supply enables) is always set up.

### Heading controller

`setupHeadingController(bool useADRC)` creates one of the two controllers.
Switching happens via this single argument — the rest of the API
(`setHeading()`, `updateHeadingController()`, `giveHeadingController()`)
stays the same.

**ADRC (default, `useADRC = true`):**

| Parameter | Value | Meaning |
|---|---|---|
| `order` | `SECOND` | angle = 2nd-order plant |
| `Ts` | `0.005f` | fallback only (`TS_NOMINAL`); real `dt` is used |
| `dtMin` / `dtMax` | `1e-5f` / `0.03f` | 10 µs … 30 ms |
| `wc` | `15.0f` | controller bandwidth — how fast it aligns |
| `wo` | `80.0f` | observer bandwidth (≈ 5× `wc`) |
| `b0` | `8.0f` | plant gain, **rough estimate → adjust by testing** |
| `uMin` / `uMax` | `-1.0f` / `1.0f` | output limits |
| `angleMode` | `true` | shortest turn path, no ±π jump |
| `outputRateLimit` | `6.0f` | soft start |

**PID (`useADRC = false`):**

| Parameter | Value |
|---|---|
| `Kp` / `Ki` / `Kd` | `2.0f` / `0.5f` / `0.05f` |
| `Tf` | `0.02f` (filter D term) |
| `derivativeOnMeasurement` | `true` |
| `angleMode` | `true` |
| `uMin` / `uMax` | `-1.0f` / `1.0f` |
| `outputRateLimit` | `6.0f` |
| `dtMin` / `dtMax` | `1e-5f` / `0.03f` |

Tuning guides: `lib/Regler/PID/README.md`,
`lib/Regler/ADRC/README.md`

The controller works internally in **radians** (`DEG_TO_RAD * BNO_OrbitDir`),
so `setHeading()` also expects the setpoint in radians.

---

## Flow in the main program

```cpp
#include <systemlib.h>

systemlib sys;

void setup() {
    sys.initialize();
}

void loop() {
    sys.readSensors();          // sensors + controller + motors + debug

    sys.setHeading(0.0f);       // setpoint direction [rad]
    float u = sys.giveHeadingController();

    MotorData m = sys.giveMotorData(MotorVL_ID);
    m.Speed  = 50;              // 0..100 %
    m.Dir    = true;
    m.Enable = true;
    sys.setMotorData(m);

    sys.setDBGSys();                              // system channels
    sys.setDBGChannel(0, sys.giveCycleTime_us()); // own channels 0..20
}
```

`readSensors()` executes in this order:

1. capture cycle time (`cycleTime`, `cycleTime_us`)
2. `delay(debugTimeout)` — **blocking pause**, default 5 ms
3. `readBNO()`, `Radar.update()`, `calculatePosition()` (`readIR()`/`readUS()` are commented out)
4. `readExpanders()` (switches + buttons)
5. track battery/motor values (throttled to 10 Hz) and `PDS.update()`
   (send/receive telemetry) — **unconditionally**, see below
6. `updateHeadingController()`
7. `updateMotors()`

---

## Radar (XM125)

The radar sensors live entirely in [RadarArray](../sensors/radar.md).
`systemlib` holds exactly one object of it and calls it in two places:
`initialize()` → `Radar.begin()`, `readSensors()` → `Radar.update()`.

```cpp
uint16_t d = sys.Radar[RadarVo].Dist;   // raw value peak 0 ("counts", NOT mm)
if (sys.Radar[RadarLi].isCon) { ... }   // is the sensor responding?

sys.Radar.config.endMm = 4000;          // change tuning ...
sys.calibRadar();                       // ... and apply (blocks)
```

| Position | Index | Placement |
|---|---|---|
| `RadarVo` | 0 | front |
| `RadarLi` | 1 | left |
| `RadarHi` | 2 | back |
| `RadarRe` | 3 | right |

```cpp
struct RadarData
{
    uint16_t Dist;      // raw value of peak 0 ("counts", NOT mm — see XM125 doc)
    int32_t  Strenght;  // signal strength of peak 0
    uint8_t  Peaks;     // number of detected peaks (0 = nothing seen)
    bool     isCon;     // false when the sensor is considered dead
    uint32_t Time;      // millis() of the last accepted measurement (0 = never)
};
```

All sensors measure **simultaneously**; `Radar.update()` **never waits** for a
result — details and timing in [RadarArray](../sensors/radar.md).

---

## Position from the radar values

`calculatePosition()` runs in `readSensors()` directly after `Radar.update()`
and writes the result into `Position` — `moveToPoint()` and the PDS read it
from there.

```cpp
struct PositionData
{
    float X;          // cm, 0 = left field wall
    float Y;          // cm, 0 = wall behind the own goal
    float Certainty;  // 0 = unusable ... 1 = plausible pair, brand new
    bool  AtGoal;     // robot stands in front of a goal opening (Y axis shortened)
};

PositionData p = sys.givePosition();
if (p.Certainty > 0.5f) { /* position is reliable */ }
```

Per axis, two **opposing** sensors work together — X from
`RadarLi`/`RadarRe`, Y from `RadarHi`/`RadarVo`. Both measure the same
distance, so it must hold: *path to one surface + path to the other surface =
distance in between* (`span`, see [Goals](#goals) — without a goal this is the
full field size). The pair is checked against it:

1. **Single check** — the sensor must respond (`isCon`), have a peak
   (`Peaks > 0`) and deliver a distance that fits into the field at all.
2. **Blind zone** — if a sensor measures more than `span - POS_BLIND_CM`,
   the robot stands close to the opposite wall. The sensor there is closer
   than the radar blind zone (`RADAR_START_MM` = 20 cm) and cannot see the
   wall at all — its value is discarded. If **both** report that far, they
   contradict each other and both are discarded.
3. **Pair check** — if the sum matches the distance, it is averaged. If not,
   the error direction identifies the culprit: sum too **small** → one sensor
   saw an obstacle in front of the wall (opponent, ball); the **longer** path
   wins. Sum too **large** → one sensor missed the wall (multipath echo); the
   **shorter** path wins.

If nothing usable remains, the last position is kept and `Certainty` becomes
`0`.

### Goals

The field is `POS_FIELD_X_CM` × `POS_FIELD_Y_CM` (182 × 243 cm, wall to wall).
But at **both** ends there is a goal `POS_GOAL_DEPTH_CM` deep in the middle of
the wall. When the robot stands in front of it, the front or back sensor sees
the **goal's back wall instead of the field wall** — the Y axis is shortened
by the goal depth there, at both ends together by `2 × POS_GOAL_DEPTH_CM`:

```
y = 243  ┌───────┬───────────┬───────┐
         │       │  goal 10  │       │   in front of the goal: span = 243 - 2*10 = 223
y = 233  │       └───────────┘       │   otherwise:       span = 243
         │        ← 60 cm →          │
         │                           │
y =  10  │       ┌───────────┐       │
         │       │  goal 10  │       │
y =   0  └───────┴───────────┴───────┘
```

Whether the sensor sees a goal or a wall is decided solely by **X** — that is
why `calculatePosition()` computes the X axis first (the side walls run
through; nothing to correct there) and derives the goal offset for Y from it.

The goal edge is not a sharp step for the radar: the beam is wider than a
point. Within the band `POS_GOAL_EDGE_CM` (± 12 cm) around the edge, both
cases are therefore blended linearly — the error stays below **half** the goal
depth (max. 5 cm instead of 10 cm) — and the Y axis' `Certainty` drops to
`POS_PLAUS_GOAL_EDGE` (0.5), because what the sensor saw is not certain.
`PositionData.AtGoal` indicates whether the correction applies.

> If your goal is a **niche in the wall** (field longer there instead of
> shorter), simply set `POS_GOAL_DEPTH_CM` negative — the maths works the
> same. `POS_GOAL_DEPTH_CM = 0` switches the goal correction off entirely.

### Certainty

`Certainty = plausibility × age factor`; for the position as a whole the
**worse** of the two axes — an axis nobody knows about also makes the other
one worthless as a position.

| Plausibility | Case |
|---|---|
| `POS_PLAUS_PAIR` (1.00) | the pair's sum matches the distance exactly; falling linearly to `POS_PLAUS_SINGLE` up to a deviation of `POS_PAIR_TOL_CM` |
| `POS_PLAUS_SINGLE` (0.60) | only one sensor usable — no cross-check possible |
| `POS_PLAUS_CONFLICT` (0.30) | the pair contradicts itself, one value was guessed |
| `0` | no usable value |

The Y axis is additionally weighted with `POS_PLAUS_GOAL_EDGE` (0.50) while
the robot stands on the goal edge (see [Goals](#goals)).

The age factor comes from `Radar.giveAge(pos)` (timestamp `RadarData.Time`)
and falls linearly from `1` at 0 ms to `0` at `POS_AGE_MAX_MS` (1000 ms). For
a pair, the **older** of the two values counts. A sensor that has never
measured reports an age of `millis()` and hence `Certainty` `0`.

All knobs live in `params.h` under *position from radar values*, *field
geometry* and *goals*. `POS_RADAR_OFFSET_CM` sits there too: the distance from
the robot's centre to the sensor face, added to every measurement because the
coordinates count from the centre. **Not yet measured (0.0)** — as long as it
is `0`, the position is shifted towards the wall by exactly that amount.

> The computation assumes the robot is aligned with the field
> (heading controller); otherwise no sensor looks perpendicularly at its wall.

---

## MotorData

```cpp
struct MotorData
{
    uint8_t  ID;          // MotorVL_ID … MotorDR_ID

    float    Speed;       // setpoint speed 0..100 (%) — multiplied by 2.55 → PWM
    bool     Dir;         // direction
    bool     Enable;      // enable
    bool     Break;       // brake (not yet evaluated)

    uint16_t Current;     // measured current (ADC)
    float    Speed_real;  // measured speed (ADC)
    bool     Dir_real;    // (not yet filled)
    float    Speed_diff;  // (not yet filled)
    bool     is_running;  // (not yet filled)
};
```

Flow: fetch with `giveMotorData(ID)` → change fields → write back with
`setMotorData(...)`. `setMotorData()` calls `updateMotors()` directly. An
unknown ID returns a record with `ID = 100`.

`updateMotors()` writes the PWMs (four wheels + dribbler) directly on the
Teensy and the ESCON control lines collectively via `Motor12_EXP` (IC9) and
`Motor34_EXP` (IC7): `Enable` → enable (ESCON DI2), `Dir` → direction (DI3,
`true` = LOW), `Break` → stop (DI4, HIGH = stop; the dribbler has no stop
line). Afterwards it reads speed and current of the four drive motors from
`ADC_Motor`. Which wheel hangs on which ESCON module is stated in
[`enum.h`](parameters.md).

---

## API overview

### System

| Function | Description |
|---|---|
| `void initialize()` | buses, sensors, expanders, controller — once in `setup()` |
| `void readSensors()` | cyclically in `loop()`, see flow above |
| `uint16_t giveCycleTime()` / `giveCycleTime_us()` | cycle time in ms / µs |

### Sensor values

| Function | Returns |
|---|---|
| `giveOrbitDir()` | orientation relative to the calibrated zero direction, ±180° |
| `Radar[RadarVo/Li/Hi/Re]` | `RadarData` of the radar sensor (direct access, also `giveRadar(pos)`) |
| `giveRadarCon(pos)` | is the radar sensor responding? |
| `giveRadarAge(pos)` | age of the radar value in ms |
| `givePosition()` | last computed `PositionData` (X/Y in cm + certainty) |
| `givePositionCertainty()` | only the certainty, 0 … 1 |
| `giveBallAngle()` / `giveBallDistance()` | ball in the robot's coordinate system |
| `giveRawBallAngle()` / `giveRawBallDistance()` | ball raw from the IR ring |
| `giveRawSensorData(...)` / `giveTSSPData(...)` | raw data of the IR ring — **currently disabled**, see `#if false` in `readIR()` |
| `giveUS_vo/re/hi/li()` | ultrasonic [cm] — **currently not updated** (`readUS()` commented out) |
| `giveMainVoltage()` / `giveMainCurrent()` | main circuit (V / mA) |
| `giveMotorVoltage()` / `giveMotorCurrent()` | motor circuit; current averaged over 6 values |
| `giveButtonStates(uint8_t (&)[5])` | status codes of the five buttons |
| `giveOtherRobotData()` | data of the partner robot (commlib, still TODO) |

### Calibration

| Function | Description |
|---|---|
| `void calibBNO()` | take the current direction as the zero direction |
| `void calibRadar()` | write `Radar.config` into all radar sensors and recalibrate — **blocks** ~1 s per sensor |
| `void calibIR()` | track min/max per IR sensor and write offset/gain into the ring — call cyclically during the calibration drive |
| `void writeIRCalibration(uint8_t nr, int16_t offset, int16_t gain)` | single sensor |
| `void writeIRCalibration(const int16_t (&offsets)[16], const uint16_t (&gains)[16])` | all 16 sensors |

### Control

| Function | Description |
|---|---|
| `void setupHeadingController(bool useADRC = false)` | create/switch the controller |
| `void setHeading(float Heading)` | setpoint direction **in radians** |
| `void updateHeadingController()` | called by `readSensors()` |
| `PositionData calculatePosition()` | field position + certainty from the radar values, called by `readSensors()` |
| `float giveHeadingController()` | control output −1…+1 |

### Debug (PDS)

| Function | Description |
|---|---|
| `void setupPDS()` | *private*, from `initialize()`. Binds the system values to the **fixed** channels 0–25 and sets the firmware version. |
| `void setDebugTimeout(uint16_t ms)` | length of the `delay()` in `readSensors()` |

`setupPDS()` uses `PDS.bind()`, i.e. it only stores pointers — the library
then fetches the values itself at 100 Hz. Nothing to do in the sketch; custom
values are added with `PDS.plot()` / `PDS.track()` and automatically get
channels from 32 (`PDS_AUTO_CHANNEL_BASE`).

Two things are intentional and should stay that way:

* **`PDS.update()` runs in every cycle**, not only when `PDS.linkOk()`.
  Only `update()` evaluates the RX line. If the call were gated on `linkOk()`,
  the link would stay dead forever after the first dropout. `update()` never
  blocks — the library has a time budget per call for this.
* **Battery and motor values are throttled to 10 Hz.** The INA219s hang on
  I2C; four queries at 100 Hz would noticeably lengthen the cycle time, and a
  battery voltage does not change faster anyway.

Channel assignment: `docs/PDS_Belegung.md`
Library integration: `lib/PDS/PDS.md`

### Communication

| Function | Description |
|---|---|
| `void communicationSend()` | send the current buffer |
| `void communicationSend(float x, float y, float ballAngle, float ballDistance, float goalAngle, float goalDistance)` | set and send |

---

## Known issues

- `readSensors()` contains a `delay(debugTimeout)` (default 5 ms). This
  hard-limits the cycle time to ≥ 5 ms and blocks everything else.
- `readUS()` is commented out in `readSensors()` → all `giveUS_*()` return
  `0`.
- The IR raw data (`read_raw_values`, `read_tssp`) is disabled via `#if false`;
  `giveRawSensorData()`/`giveTSSPData()` therefore only return zeros.
  `calibIR()` reads them separately on its own.
- `IR_Distance = IR_rawDistance` — the conversion is still missing
  ("maths needs to go here").
- The controllers are created with `new` and never freed; repeated
  `setupHeadingController()` calls leak memory.
- `giveMotorCurrent()` returns an `int` average as a `float` — the decimal
  places of the 6 measurements are lost.
- `MotorData::Break`, `Dir_real`, `Speed_diff` and `is_running` are declared
  but never written or evaluated anywhere.
- `updateMotors()` uses `Port_List` partially uninitialised if not all eight
  indices are filled.
- The dribbler (`MotorDR_D`) is not driven in `updateMotors()`.
- `src/Test-Controller.cpp` calls `sys.resetHeadingController()` and
  `MotorVR_D`/`MoHR`/`MoVL`/`MoVR` — these do not exist in `systemlib`.
  The file does not compile in this state.
