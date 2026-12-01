# ESP32 sensors

The sensors on the **ESP32-S3** and how `systemlib` reads them. Bus/address overview: [Sensor overview](index.md). What happens with the values: [Position fusion](fusion.md).

## BNO055 (`lib/BNO055` on the ESP32)
### Hardware and mode

- Instance `BNO055 BNO(BNO_ADDRESS = 0x28, &I2C_BNO = Wire)`, bus at 1 MHz (`I2C_BUS_HZ`)
- `DEFAULT_OPR_MODE = OPR_MODE_IMU` — deliberately **not** NDOF: the ESP32 computes the position itself, the BNO provides heading (sensor fusion algorithm 5)
- Calibration data: `EEPROM_BNO_CALIB` (22 bytes, only with `#ifdef CALIBRATION_ENABLED`)
- API: `init/reset`, `calibStatus`, `systemStatus` (`e_bnoSysStatus`), quaternions (`quaData*`), `acc/mag/gyr*`, `eulHeading/Roll/Pitch`

### Reading: `readBNO()`

- Guarded by `gBNO`; once the guard has switched it off, the sensor is left alone (`_bnoReady = false`)
- The BNO055 may become ready later than the ESP32: every **500 ms** it is probed (chip ID via `REG_CHIP_ID`), and on answer `BNO.init()` runs (~50 ms)
- The internal fusion runs at 100 Hz — reading more often returns the same value and blocks the bus (clock stretching). Therefore it is read **at most every `BNO_MIN_PERIOD_US` = 5000 µs**: `BNO_eulerZ = BNO.eulHeading()`
- `BNO_OrbitDir = AMap(BNO_eulerZ − BNO_calibration)`; `calibBNO()` sets the calibration to the current heading — triggered when the Teensy sets the `BNO_Calib` flag in the `DataSync` (reset after 200 ms)


## RadarArray + XM125 (`lib/RadarArray`, `lib/XM125` on the ESP32)
### Four sensors, one measurement round

| Index | Position | Address |
|---|---|---|
| `RadarVo` = 0 | front | 0x55 |
| `RadarRe` = 1 | right | 0x54 |
| `RadarHi` = 2 | back | 0x53 |
| `RadarLi` = 3 | left | 0x52 |

- `Radar.begin()` blocks at startup (up to ~2 s per sensor), `Radar.calib()` ~1 s per sensor — `Radar.update()` **never blocks**
- All sensors measure **simultaneously**; the measurement time is paid once, not per sensor
- Data record: `RadarData { Dist, DistRaw, Strenght, Peaks, isCon, Time }` — `Dist` is the **alpha-beta-filtered value in counts**, `DistRaw` the unfiltered one (for the fusion), `Strenght` the signal quality of the peak, `Time` the timestamp (age/certainty decay)
- One SensorGuard per sensor (`SB_ESP_RADAR0…3`); after `RADAR_MAX_CONSEC_FAILURES` = 5 failed attempts the sensor is marked dead, restart throttled to every `RADAR_REINIT_INTERVAL_MS` = 500 ms
- API: `giveCon/giveAge/giveCount/giveSensor`, index operator `Radar[RadarVo].Dist`

### XM125 driver: non-blocking 3-command machine

`XM125Distance.h` drives each sensor with three calls:

1. `startMeasurement()` — 1 write
2. `isMeasuring()` — advances the state machine (IDLE/RUNNING/SETTLING/READY/FAILED), max. 1 read
3. `getLastResult()` — returns the cached result

Important constants: `XM125D_BUSY_SETTLE_US` 2000, `XM125D_PEAK_SETTLE_US` 5000, max. 10 peaks (`setMaxPeaksToFetch`, systemlib: `RADAR_PEAKS_TO_FETCH = 1`), registers 0x0010 (result) / 0x0011 (peak distance) / 0x001B (strength), config 0x0040–0x004C, commands from 0x0100 (1 = `APPLY_CONFIG_AND_CALIBRATE`, 2 = `MEASURE_DISTANCE`).

!!! danger "Counts, not millimetres"
    The custom XM125 firmware encodes the peak distance in **1 byte "counts" (0–255)**, **not** in mm — a reliable conversion factor is not known, a calibration measurement is required. `getPeakDistanceReg()` returns the untruncated 32-bit word (that is what `XM125_WallCalibration.cpp` is for).

- `hardCalibration()` (blocking, ~1–3 s: restart + config + calibration)
- Calibration sketches in the repo: `XM125_Calib_Sensitivity`, `XM125_Calib_Alignment`, `XM125_Calib_Module`, `XM125_Calib_Crosstalk`, `XM125_WallCalibration`

### Tuning (params.h, esp32_code)

`START` 150 mm, `END` 2700 mm, `SIGNAL_QUALITY` 30000, `THRESHOLD_SENSITIVITY` 0, `MEASURE_TIMEOUT` 3000 ms, profile 5, `RADAR_PEAKS_TO_FETCH` 1.


