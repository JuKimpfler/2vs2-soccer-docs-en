# LineDetector

The LineDetector converts the 48 raw voltages of the line sensors into a robust signal: **angle to the line, penetration depth, whether a line is currently visible**. It is the basis of the line guards in the tactics ("drive away from the line").

- **Board:** Teensy 4.0 (but **hardware-independent** and testable on a PC: `tools/line_test`)
- **Driver:** `lib/LineDetector/LineDetector.h` in the [teensy_code repo](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/LineDetector/LineDetector.h), documentation in the repo as `LineDetector.md`
- **Sensors:** 6× ADC108S102 on the 74HC138 decoder (see [ADC108S102](adc.md)) → 48 values

## Use in the main program

- **Call:** `updateLine()` every cycle (guard `gLine`, budget 2500 µs, ≈ 250 µs measured): reads the 6 line ADCs, fills `line_array[48]` and calls `lineDet.update(line_array, nowUs)`.
- **Tactics:** `giveLineAngle()`/`giveLineDepth()`/`giveLinePresent()` feed the line guards ("drive away from the line"); `line_bool_array` and `LineSensorSchwelle[48]` flow into the world model.
- **Start-up behaviour:** until `giveLineCalibrated()` reports `true`, the output is not yet trustworthy — in the init phase (300 ms + 20 samples) the detector learns the floor.

## Core idea: dynamic thresholds

Instead of fixed thresholds, the detector measures the **floor**: at startup it assumes no line is present. From that it learns the floor level and noise per sensor — and derives the thresholds from it. This makes it robust against changing surfaces and ageing.

## Calibration and thresholds

| Parameter | Value | Meaning |
|---|---|---|
| `LINE_INIT_MS` | 300 ms | Init phase **plus** at least 20 samples to learn floor/noise |
| `LINE_MIN_CONTRAST_MV` | 200 mV | Minimum contrast (lower bound) |
| `LINE_NOISE_K` | 6 | Minimum contrast = 6 × measured noise |
| `FRAC_ON` / `FRAC_OFF` | 0.55 / 0.40 | Hysteresis (on/off) |
| Debounce | 2/2 cycles | Debouncing per sensor |

Only once `giveLineCalibrated()` reports `true` are the values trustworthy.

## Surface adaptation, peak, special cases

- **Floor adaptation:** rising slowly (`TAU_UP` = 2.0 s), falling quickly (`TAU_DOWN` = 0.2 s), suspicious values after `SUSPECT` = 8 s
- **Peak memory:** attack 0.02 s, decay 60 s — a briefly seen peak remains an upper bound for a long time
- **STUCK detection:** a single sensor active for 3 s without neighbours → floor is re-learned
- **MASS change:** ≥ `LINE_MASS_COUNT` = 36 of 48 sensors "active" → surface change (e.g. driving over the field edge)

## Geometry and output

- `FRONT_CHORD` = 0.855; the front indented sensors **46, 47, 0, 1, 2** only report from depth ≈ 0.07
- `LINE_ANGLE_TO_LINE` = 1 — the angle points **towards the line**, so the escape direction is **+180°**

Result structure:

```
LineResult { angle, depth, present, count }
```

- `angle`: ±180°, 0 = front, clockwise
- `depth`: 0 = touch, 0.5 = sensor centre on the line, 1 = beyond the opposite edge
- `present`: line currently seen · `count`: number of active sensors

## Integration in `systemlib`

```cpp
int  line_array[48];        // voltages of the 48 sensors (mV)
bool line_bool_array[48];   // debounced on/off values
LineDetector lineDet;
```

The Teensy reads the six line ADCs (burst, see [ADC108S102](adc.md)) and stores the 48 values in `line_array`. `updateLine()` (SensorGuard budget 2500 µs, ≈ 250 µs measured) calls `lineDet.update(line_array, nowUs)`; **without new ADC data no line is reported**.

`line_bool_array` (debounced) and `LineSensorSchwelle[48]` serve as reference values for the world model of the tactics.

## API for the tactics

| Function | Meaning |
|---|---|
| `giveLineAngle()` | angle to the line (±180°) |
| `giveLineDepth()` | depth 0…1 |
| `giveLinePresent()` | line currently seen |
| `giveLineCalibrated()` | initial calibration finished |
| `resetLineCalibration(keepPeak = true)` | re-learn the floor (e.g. after a surface change) |

API of the detector itself (for tests/extensions): `reset(keepPeak)`, `setGeometry(...)`, `update(v[48], nowUs)`, `result()`, `calibrated()`, `active(i)`, `floorMv(i)`, `peakMv()`, `posX/posY(i)`.
