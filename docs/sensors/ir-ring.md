# IR ring

The IR ring is the robot's central sensor: it detects the ball and provides **direction and distance** — the basis for ball tracking, `hasBall` and the ball position in the field coordinate system.

- **Board:** Teensy 4.0 · **Bus:** `Wire1` (TNS bus, 1 MHz) · **Address:** 0x0A
- **Driver:** `lib/IR/ir_ring.h` in the [teensy_code repo](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/IR/ir_ring.h)

## Use in the main program

- **Call:** `readIR()` in every cycle of the Teensy main loop — guarded by `gIR` (budget 2500 µs, ≈ 260 µs measured), so not throttled, but switchable off.
- **Tactics:** `IR_Angle`, `IR_Distance` and `giveHasBall()` are the basis of ball tracking and orbit; from them `systemlib` builds the `Ball_Position` in the field frame.
- **Interaction:** the ball angle is rotated into the field frame with `BNO_OrbitDir` (heading from the ESP32, see [BNO055](bno055.md)).

## Hardware

The ring is an in-house development (external repo `libraries/teensy-40/ir-ring`, author Rafael Günther) and carries:

- **16 IR receivers** all around — the firmware derives ball angle and ball strength from them
- **8 TSSP receivers** — readable separately via `read_tssp`
- Hardware versions `v1_0` / `v1_1` (queryable in the driver)
- A readable **firmware version**

## Wiring: `bus-interface`

The driver wraps the bus access via `bus-interface/i2c_interface.h`:

```cpp
I2C_bus i2cIR(I2C_IR);
Device_handle ir_ring_handle = { i2cIR, I2C_target{IR_ADDRESS} };
```

`systemlib` creates the `ir_ring` object from this and reads it in `readIR()` — guarded by `gIR` (SensorGuard, budget `SG_BUDGET_IR_US` = 2500 µs). Measured, the read takes **≈ 260 µs per cycle**.

## Reading: `read_ball()` in a single transaction

The central read function is `read_ball(angle, distance)`: **one single I2C block transfer** fetching registers 0x11–0x14 in one transaction. Angle and distance therefore always belong to one common measurement instant — no splitting across two accesses that could drift apart.

### Raw data → field values

!!! warning "Raw-data path disabled"
    The direct raw-data output path is disabled in the code via `#if false`; it is still read (for angle, distance and `hasBall`).

If `IR_rawDistance > IR_BALL_SEEN_RAW` (25), the ball is seen:

- `IR_Angle = AMap(IR_rawAngle + BNO_OrbitDir)` — the ball angle is rotated into the **field coordinate system** using the BNO heading
- `IR_Distance = xAusY(IR_rawDistance − 25)` — conversion of the raw value into millimetres, see below

The ball position in the field frame results from the robot's own position + ball angle/distance (`PDS_BALL_ANGLE_SIGN = 1.0`, `PDS_BALL_DIST_TO_CM = 0.1`, distance in mm):

```cpp
Ball_Position.X = Position.X − IR_Distance·0.1·sin(IR_Angle);
Ball_Position.Y = Position.Y + IR_Distance·0.1·cos(IR_Angle);
```

## Distance conversion: `xAusY` / lookup table

The raw value of the IR ring is **not a distance**. The conversion is based on a measured curve

```
yVonX(x) = 467.19·exp(−0.0136558·x) + 833.60·exp(−0.00260057·x)
```

and its numerical inverse `xAusY(y)`:

| Range | Approach |
|---|---|
| `y > 53` | Search in `ballLut[1302]` — built once by `buildBallLut()` via bisection (~1300 halvings) |
| `1 < y ≤ 53` | closed-form solution `logf(164.14 / y) · 943.4` |
| otherwise | 0 |

## `giveHasBall()`

Three conditions must hold at the same time:

1. `IR_rawDistance > 25` — ball within view at all
2. `|AMap(IR_rawAngle)| < HAS_BALL_ANGLE` (10°) — ball in front
3. `IR_Distance < IR_DISTANCE_SCHWELLE` (100 mm) — ball close enough

## Driver API (excerpt)

| Function | Purpose |
|---|---|
| `read_ball(angle, distance)` | Block transfer registers 0x11–0x14 (angle + distance) |
| `read_tssp` | Read the 8 TSSP receivers |
| `write/read/save/load/reset_calibration` | Per-sensor calibration (offset/gain) |
| `ball_visibility_threshold` | Configure visibility threshold |
| `sensor_power_supply` | Control supply of IR-A / IR-B / TSSP |
| `read_user_input` | User input of the module |
| Firmware version | readable |

!!! note "Calibration"
    The ring supports per-sensor offset/gain, including save/load in the module's non-volatile memory. After hardware changes or ageing, a recalibration is worthwhile.
