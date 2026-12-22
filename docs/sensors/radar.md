# Radar (XM125)

Four Acconeer XM125 ultrasonic radar modules measure the **distance to the four boards** — front, right, back, left. From them the ESP32 computes the position on the field (see [Position fusion](fusion.md)). The ESP32 is the master of four sensors on its own I2C bus `Wire`.

- Board: ESP32-S3 · Bus: I2C `Wire` · four `XM125Distance` instances inside the `RadarArray`
- Drivers: lib/RadarArray and lib/XM125 in the esp32_code repo

## Use in the main program

- **Call:** the radar data is pulled in `readSensors()` (one guard per sensor, budget 3000 µs) — `update()` itself is never called.
- **Fusion:** `DistRaw` of the four sensors is the measurement input of `calculatePosition()` (see [position fusion](fusion.md)).
- **Tactics:** `Dist` provides the board distances (goal correction `goalOffset`, `AtGoal`); the finished position goes to the Teensy via the `DataSync`.

## Addresses and mapping

The mapping lives in `RadarPos` from `enum.h` — **not** in ascending address order:

| Position | Enum value | I2C address |
|---|---|---|
| front (`RadarVo`) | 0 | 0x55 |
| right (`RadarRe`) | 1 | 0x57 |
| back (`RadarHi`) | 2 | 0x52 |
| left (`RadarLi`) | 3 | 0x54 |

Access in code: `Radar[RadarVo].Dist` etc.

## Life cycle: `begin`, `update`, `calib`

| Step | Behaviour |
|---|---|
| `begin()` | **Blocks about 2 s per sensor** — configuration + start of the measurement sequence on the chip. Therefore deliberately only called at boot. |
| `calib()` | **Blocks about 1 s per sensor** — preparation of the measurement chain. Only in the calibration sketch. |
| `update()` | Is **never** called. All four sensors measure **simultaneously** and deliver values continuously; `update()` would be the synchronous path that the design deliberately avoids. |

The decoupling runs through the XM125 driver below: each I2C transaction is only a small step, distributed across the cycles.

## Data model: `RadarData`

| Field | Meaning |
|---|---|
| `Dist` | **alpha-beta filtered** distance in counts — the number used by tactics/fusion |
| `DistRaw` | **unfiltered** distance — the fusion uses it for the 1D Kalman model (see [Position fusion](fusion.md)) |
| `Strenght` | signal strength of the peak |
| `Peaks` | number of found peaks (`RADAR_PEAKS_TO_FETCH` = 1) |
| `isCon` | sensor reachable |
| `Time` | timestamp of the last measurement |

## Failure protection

- One **own guard per sensor** (`SB_ESP_RADAR0`…`SB_ESP_RADAR3`, budget 3000 µs each) — a hung sensor does not take down the other three.
- `RADAR_MAX_CONSEC_FAILURES` = **5** failed attempts in a row → the sensor is marked dead (`markDead`).
- After `RADAR_REINIT_INTERVAL_MS` = **500 ms** a dead sensor is polled again — the SensorGuard (see [SensorGuard](sensorguard.md)) doubles that interval up to 30 s.
- When a sensor is marked dead, its published measurements are cleared to zero so stale values are not mistaken for live data.

At startup, `RadarArray::begin()` waits up to **1.5 s once** for all four sensor addresses, rather than waiting separately for each missing sensor. Before a blocking setup or retry, it pings the address and skips the setup if the sensor does not respond. An idle hook services the SerialSync link to the Teensy during necessary waits.

## API overview (`RadarArray`)

| Function | Purpose |
|---|---|
| `giveCon(i)` | sensor `i` reachable |
| `giveAge(i)` | age of the last measurement |
| `giveCount(i)` | counter of received measurements |
| `giveSensor(i)` | pointer to the sensor's `RadarData` |

---

## XM125 driver (`lib/XM125`)

The actual driver `XM125Distance` is a **3-command machine** on the Acconeer register level:

1. `startMeasurement` — **1 write**, starts the distance measurement (command 2 `MEASURE_DISTANCE` from register 0x0100).
2. `isMeasuring` — **max. 1 read**, asks the chip whether it is done.
3. `getLastResult` — reads the result from the cache (registers 0x0010/0x0011, peak info 0x001B).

### State machine

`IDLE` → `RUNNING` → `SETTLING` → `READY` / `FAILED`. Two wait times structure the settle phases:

| Constant | Value |
|---|---|
| `XM125D_BUSY_SETTLE_US` | 2000 |
| `XM125D_PEAK_SETTLE_US` | 5000 |

The chip configuration lives in registers 0x0040–0x004C; a maximum of **10 peaks** can be fetched, configured via `setMaxPeaksToFetch` (on the robot: 1, `RADAR_PEAKS_TO_FETCH`).

### Register overview

| Register | Meaning |
|---|---|
| 0x0010 / 0x0011 | measurement result (distance, status) |
| 0x001B | peak information |
| 0x0040–0x004C | measurement configuration |
| 0x0100+ | commands: 1 = `APPLY_CONFIG_AND_CALIBRATE`, 2 = `MEASURE_DISTANCE` |

!!! danger "Counts, not millimetres"
    The **peak distance from the register is a byte value (0–255 counts), NOT millimetres**. The conversion factor is not documented in the datasheet — the unit must be determined by a **calibration measurement** at a known distance. `getPeakDistanceReg()` returns the 32-bit value untruncated (see `XM125_WallCalibration.cpp`).

### Calibration tools

| Sketch | Purpose |
|---|---|
| `XM125_WallCalibration` | measure the distance to a wall at a known distance, determine counts→mm |
| `XM125_Calib_Sensitivity` / `_Alignment` / `_Module` / `_Crosstalk` | adjust individual configuration values of the modules |
| `hardCalibration()` | blocking 1–3 s, stores the reference in the chip — setup only |

### Current tuning parameters

| Parameter | Value | Meaning |
|---|---|---|
| `START` | 150 mm | start of the measurement window |
| `END` | 2700 mm | end of the measurement window |
| `SIGNAL_QUALITY` | 30000 | Acconeer quality measure |
| `THRESHOLD_SENSITIVITY` | 0 | peak sensitivity |
| `MEASURE_TIMEOUT` | 3000 ms | abort after |
| Profile | 5 | Acconeer measurement profile |

## Pitfalls

- **`Dist` is filtered, `DistRaw` is not.** The fusion works with `DistRaw` (alpha-beta plus Kalman would filter twice); the tactics read `Dist`.
- **Counts instead of mm** — see the danger box above; without a calibration measurement all distance values are relative.
- **`begin()` blocks ~8 s** for all four sensors — never call it during operation.

## Further reading

- From the four distances to a position: [Position fusion](fusion.md)
- Sensor shutdown mechanics: [SensorGuard](sensorguard.md)
