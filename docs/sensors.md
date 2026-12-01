# Sensor libraries and how they are wired up

This chapter goes through the sensor libraries one by one: **which hardware is attached, on which bus, with which pins/addresses, how `systemlib` initializes and cyclically reads it**, and which API the tactics use. The basis is exclusively the code at `HEAD` of [teensy_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code) and [esp32_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code) (`lib/include/enum.h`, `lib/include/params.h` and the individual `lib/<Name>/` folders).

## Buses and pins at a glance (Teensy 4.0)

Pins and bus assignment come from `lib/include/enum.h` resp. `lib/include/params.h` in the teensy_code repo.

### I2C

| Bus | Pins | Clock | Attached |
|---|---|---|---|
| `Wire` ("ESP bus") | Teensy 18/19 (jumpers JP1/JP2) | – | **I2C-INTERCON**: the ESP32 sits here as master and reads its own sensor bus |
| `Wire1` ("TNS bus") | SCL 16 / SDA 17 | `Wire1.setClock(1000000)` = **1 MHz** | IR ring (`I2C_IR`), SwitchBoard (`I2C_SW`), main expanders + INA219 (`I2C_MAIN`) |

### SPI

| Signal | Pin |
|---|---|
| MOSI / MISO / SCK | 11 / 12 / 13 |
| `SPI_TNS_CS` (bottom) | 10 |
| `ADC108S102_Motor_CS` (motor ADC IC10) | 30 |
| 74HC138 decoder `SPI2_DEC_A/B/C` | 31 / 32 / 33 |

Decoder addresses 0–5 select the line ADCs 1–6, address 6 the flow mouse, address 7 no device.

### PWM and special pins

| Pin | Function |
|---|---|
| 2 | `MotorDR` (dribbler) |
| 3 / 4 / 5 / 6 | `MotorVR` / `MotorHR` / `MotorHL` / `MotorVL` (PWM) |
| 9 | `KICKER_PORT` |
| 21 | `ROBO_ID` |
| 22 | `RGB` |
| 23 | `LIGHT_BARRIER` (`LDR_IN`) |

### UARTs

| Serial | Pins | Purpose |
|---|---|---|
| `Serial` | USB | monitor |
| `Serial1` (`UART_DBG`) | 0/1 | debug interconnect |
| `Serial2` (`UART_CAM1`) | 7/8 | camera 1 (OpenMV) |
| `Serial3` (`UART_DIO`) | 14/15 | DIO board |
| `Serial6` (`UART_SUBCPU`) | 24/25 | sub CPU |
| `Serial7` (`UART_CAM2`) | 28/29 | camera 2 (OpenMV) |

## Buses and addresses (ESP32-S3)

- `Wire` (`I2C_BNO`, at `I2C_BUS_HZ 1000000` = 1 MHz — the BNO055 datasheet actually recommends 400 kHz, see `Zykluszeit_Analyse.md` in the repo): **BNO055** (0x28) and the four **XM125** radar sensors (0x52–0x55)
- The **SwitchBoard** (0x26/0x27) hangs on the same bus as radar and BNO — the ESP32 *can* read it (`readSwitchboard()`), but it is disabled by default (see [Switches and buttons](#switches-buttons-startrcj-switchboard-fancybtn))
- Serial `DataSync` link to the Teensy (see [Architecture](architecture.md))

### All I2C addresses

| Device | Address | Bus | Board |
|---|---|---|---|
| IR ring | 0x0A | Wire1 | Teensy |
| INA219 battery ("Main") | 0x40, shunt 25 A / 5 mΩ | Wire1 | Teensy |
| INA219 motor (VMOT) | 0x41, shunt 20 A / 5 mΩ | Wire1 | Teensy |
| INA219 dribbler | 0x45 (**not read yet**) | Wire1 | Teensy |
| TCA9534 "Motor12_EXP" (IC9) | 0x22 | Wire1 | Teensy |
| TCA9534 "Motor34_EXP" (IC7) | 0x20 | Wire1 | Teensy |
| TCA9534 "Power_EXP" (IC8) | 0x23 | Wire1 | Teensy |
| TCA9534 SwitchBoard IC1 (switches) | 0x26 | Wire1 | Teensy |
| TCA9534 SwitchBoard IC2 (buttons) | 0x27 | Wire1 | Teensy |
| BNO055 | 0x28 | Wire | ESP32 |
| XM125 front (`RadarVo`) | 0x55 | Wire | ESP32 |
| XM125 right (`RadarRe`) | 0x54 | Wire | ESP32 |
| XM125 back (`RadarHi`) | 0x53 | Wire | ESP32 |
| XM125 left (`RadarLi`) | 0x52 | Wire | ESP32 |

## IR ring (`lib/IR/ir_ring.h`)

### Hardware and bus

The IR ring is an in-house development (external repo `libraries/teensy-40/ir-ring`, author Rafael Günther) and hangs on the TNS bus (`Wire1`, 1 MHz), address 0x0A. It carries **16 IR receivers plus 8 TSSP receivers**, exists in hardware versions `v1_0`/`v1_1`, and its firmware version is readable.

The wiring goes through `bus-interface/i2c_interface.h`:

```cpp
I2C_bus i2cIR(I2C_IR);
Device_handle ir_ring_handle = { i2cIR, I2C_target{IR_ADDRESS} };
```

### Wiring in `systemlib`

`systemlib` creates an `ir_ring` object and reads it in `readIR()` — guarded by `gIR` (SensorGuard budget `SG_BUDGET_IR_US` = 2500 µs). The central read is `read_ball(angle, distance)`: **a single I2C block transfer** fetching registers 0x11–0x14 in one transaction (angle and distance therefore always belong together).

### Raw data → field values

!!! warning "Raw-data path disabled"
    The direct raw-data output path is disabled in the code via `#if false`; the sensor is still read (for angle, distance and `hasBall`).

- If `IR_rawDistance > IR_BALL_SEEN_RAW` (25), the ball is visible:
  - `IR_Angle = AMap(IR_rawAngle + BNO_OrbitDir)` — the ball angle is rotated with the BNO heading into the **field coordinate system**
  - `IR_Distance = xAusY(IR_rawDistance − 25)` — see below
- Ball position in the field frame (`PDS_BALL_ANGLE_SIGN = 1.0`, `PDS_BALL_DIST_TO_CM = 0.1`, distance in mm):

```cpp
Ball_Position.X = Position.X − IR_Distance·0.1·sin(IR_Angle);
Ball_Position.Y = Position.Y + IR_Distance·0.1·cos(IR_Angle);
```

### Distance conversion: `xAusY` / lookup table

The raw IR-ring value is not a distance. The conversion is based on a measured curve

```
yVonX(x) = 467.19·exp(−0.0136558·x) + 833.60·exp(−0.00260057·x)
```

and its numeric inversion `xAusY(y)`:

- `y > 53` → search in `ballLut[1302]` (built once by `buildBallLut()` via bisection, ~1300 halvings)
- `1 < y ≤ 53` → closed-form solution `logf(164.14 / y) · 943.4`
- otherwise → 0

**`giveHasBall()`** combines three conditions: `IR_rawDistance > 25` **and** `|AMap(IR_rawAngle)| < HAS_BALL_ANGLE` (10°) **and** `IR_Distance < IR_DISTANCE_SCHWELLE` (100 mm).

### Driver API (excerpt)

- `read_ball(angle, distance)` — block transfer, see above
- `read_tssp` — reading the 8 TSSP receivers
- Per-sensor calibration: offset/gain write/read/save/load/reset (`write/read/save/load/reset_calibration`)
- `ball_visibility_threshold`, `sensor_power_supply` (IR-A/IR-B/TSSP), `read_user_input`, firmware version

## ADC108S102 (`lib/ADC108S102`) — SPI ADC

### Hardware and wiring

The ADC108S102 is an 8-channel SPI ADC. The Teensy code offers two constructors:

- **simple:** a single CS pin — this is how the motor ADC IC10 is attached on pin 30
- **with decoder:** 3 decoder pins + port — this is how the **6 line ADCs** hang on the 74HC138 (decoder addresses 0–5)

### Pipelining — `readBurst()`

The ADC is **pipelined**: the result of frame *k* belongs to the channel commanded in frame *k−1* (`comandlist` 2048…16384). `readBurst()` therefore reads channels 0–7 in a fixed order and stores the voltages as `raw_mV[k]` (0–3300 mV). Individual reads in channel order only match the assignment "by accident" — the code comment in `updateMotors()` warns about this explicitly.

- `SYS_LINE_ADC_BURST = 1` (default): line ADCs are read in burst mode
- `SYS_MOTOR_ADC_INORDER = 0` (default): the motor ADC uses individual reads; switching it to burst **only after verification** (CheckSystems, step 12 = `'m'`)

### Motor ADC (IC10): channels and scaling

Channels 0–7 measure current (`*_CUR`) and speed (`*_RPM`) at the four Maxon ESCON controllers, two channels per wheel (AO1/AO2; AO1 = current, AO2 = speed — to be verified with CheckSystems `'m'`):

| Channel | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|---|
| Meaning | VR_CUR | VR_RPM | HR_CUR | HR_RPM | HL_CUR | HL_RPM | VL_CUR | VL_RPM |

`scaleMotorRpm()`/`scaleMotorCur()` (static) convert mV into speed resp. current. **Wiring:** MO1 = VR, MO2 = HR, MO3 = HL, MO4 = VL (confirmed 30.10.26).

In `updateMotors()` the values land in `MoData*.Speed_real` and `MoData*.Current` — **these are the measured wheel speeds**, which the Teensy sends via `DataSync` (`Motor_SpeedVL/VR/HL/HR`) to the ESP32, where they feed the position fusion (see below).

## LineDetector (`lib/LineDetector`)

### Idea

`LineDetector.h` is **hardware-independent** (testable on the PC: `tools/line_test`, docs in the repo as `LineDetector.md`) and processes **48 sensor values**. Instead of fixed thresholds it works with **dynamic thresholds**: at startup it assumes there is no line — the floor is measured.

- **Start calibration:** `LINE_INIT_MS` = 300 ms **and** at least 20 samples to learn floor level and noise per sensor
- **Minimum contrast:** `max(LINE_MIN_CONTRAST_MV = 200 mV, LINE_NOISE_K = 6 × measured noise)`
- **Hysteresis:** `FRAC_ON = 0.55` / `FRAC_OFF = 0.40`, debounce 2/2 cycles
- **Floor adaptation:** raising slowly (`TAU_UP = 2.0 s`), lowering quickly (`TAU_DOWN = 0.2 s`), suspicious values after `SUSPECT = 8 s`
- **Peak memory:** attack 0.02 s, decay 60 s — a briefly seen peak stays as an upper bound for a long time
- **STUCK detection:** 3 s of a single active sensor without neighbours → floor is re-learned
- **MASS change:** ≥ `LINE_MASS_COUNT` = 36 of 48 sensors "active" → floor surface changed

### Geometry and output

- `FRONT_CHORD = 0.855`; the recessed front sensors 46, 47, 0, 1, 2 only report from depth ≈ 0.07
- `LINE_ANGLE_TO_LINE = 1` — the angle points **towards the line**, the escape direction is +180°
- Result: `LineResult { angle (±180°, 0 = front, clockwise), depth (0 = touch, 0.5 = middle, 1 = past the opposite edge), present, count }`

### Wiring in `systemlib`

```cpp
int  line_array[48];        // voltages of the 48 sensors (mV)
bool line_bool_array[48];   // debounced on/off values
LineDetector lineDet;
```

The Teensy reads the six line ADCs (burst, see ADC108S102) and stores the 48 values in `line_array`. `updateLine()` (SensorGuard budget 2500 µs) calls `lineDet.update(line_array, nowUs)`; **without new ADC data no line is reported**. The tactics-facing API:

| Function | Meaning |
|---|---|
| `giveLineAngle()` | angle to the line (±180°) |
| `giveLineDepth()` | depth 0…1 |
| `giveLinePresent()` | line currently seen |
| `giveLineCalibrated()` | start calibration finished |
| `resetLineCalibration(keepPeak = true)` | re-learn the floor (e.g. after a surface change) |

`line_bool_array` (debounced) and `LineSensorSchwelle[48]` serve as reference values for the tactics' world model.

## TCA9534DW (`lib/TCA9534DW`) — I/O expanders

### Driver and instances

The driver is deliberately minimal: `TCA9534DW(TwoWire*, address)` with `setup(...)` (direction per pin), `write`/`writePin`, `read`/`readPin`, `getPinState`. `systemlib.cpp` has **five instances**:

| Instance | IC | Address | Used for |
|---|---|---|---|
| `Motor12_EXP` | IC9 | 0x22 | bits 0–7: ESCON lines VR/HR/DR (see `updateMotors()`) |
| `Motor34_EXP` | IC7 | 0x20 | bits 8–15: ESCON HL/VL, plus `MAIN_SWITCH1` (bit 14) and `MAIN_BUTTON1` (bit 15) |
| `Power_EXP` | IC8 | 0x23 | supply enables |
| `SW_EXP` | IC1 (SwitchBoard) | 0x26 | switches + start + RCJ |
| `Button_EXP` | IC2 (SwitchBoard) | 0x27 | buttons + RCJ out |

### Init order: output BEFORE direction

!!! danger "Important"
    After power-up the output register reads 0xFF. **`write(0x00)` first, then `setup(false)`** — otherwise a `setup()` would first pull all ESCON enables HIGH and the motor controllers would be enabled.

```cpp
Motor12_EXP.write(0x00);   Motor12_EXP.setup(false);
Motor34_EXP.write(0x00);   Motor34_EXP.setup(false,false,false,false,false,false,true,true);
                           // P6/P7 = MAIN_SWITCH1 / MAIN_BUTTON1 (inputs)
Power_EXP.write(POWER_EXP_RUN);  Power_EXP.setup(false);
```

Then the supply enables as individual functions:

| Function | Bit (IC8) | Polarity |
|---|---|---|
| `enableVMOT()` | `VMOT_EN` (1) | active high |
| `enableVDRIB()` | `VDRIB_EN` (0) | active high |
| `enableLINE()` | `LINE_EN` (3) | active high |
| `enableLIGHTBARRIER()` | `LIGHT_BARRIER_EN` (2) | **active low** |
| `enableI2C()` | `I2C_INTERCON_3V3_EN` (5) | **active low** |

`POWER_EXP_RUN = (1<<VDRIB_EN) | (1<<VMOT_EN) | (1<<LIGHT_BARRIER_EN) | (1<<LINE_EN)` — the start configuration of the power expander.

## Switches, buttons, start/RCJ (SwitchBoard + fancyBTN)

### Pin assignment

Two TCA9534 (pure inputs, power-up default) sit on the SwitchBoard:

| IC1 = `SW_EXP` (0x26) | | IC2 = `Button_EXP` (0x27) | |
|---|---|---|---|
| P0…P4 | SW5…SW1 (`swPin(4…0)` → `SWI[0…4]`) | P0…P4 | BTN1…BTN5 (`btnPin(0…4)`, one `fancyBTN` each) |
| P5 | **Start** (`startSwitch = !swPin(5)` — active low) | P5 | **RCJ** (`RCJ = btnPin(5)`) |
| P6 | RCJ disable (`RCJ_Disable = swPin(6)`) | P6 | RCJ-Out2 |
| P7 | RCJ present (`RCJ_present = swPin(7)`) | P7 | PX2_DIO |

Additionally on the main board: `MAIN_SWITCH1` (bit 14) and `MAIN_BUTTON1` (bit 15) on IC7.

### Reading: `readExpanders()`

- The I2C reads are throttled to **`EXP_READ_PERIOD_MS` = 50 ms** (switches/buttons only change by human hand); the raw bytes are cached (`swByte`, `btnByte`).
- The block is guarded by `gExp` (SensorGuard, budget 2500 µs); if it may not run, the last bytes stay.
- **`fancyBTN.update(...)` runs every cycle**, in contrast — otherwise e.g. `fancy_CLICKED` would stay valid for 50 ms and be misinterpreted as a new click in many loop iterations.
- `swValid` indicates whether the switch data is trustworthy (with `SYS_SWITCHBOARD_ON_ESP` additionally: `datasync.isConnected()`).

### fancyBTN: debouncing and clicks

`lib/fancyBTN/fancyBTN.h` is a tiny button parser: `update(bool pressed)` per cycle, `getStatusCode()` returns the state. The instantiation in `systemlib.cpp` derives the thresholds from the 50 ms read period:

| Parameter | Value in code | Meaning |
|---|---|---|
| `sensitivity` | `BTN_DOUBLE_WINDOW_MS / 2` = 200 | unit 2 ms → double-click window `BTN_DOUBLE_WINDOW_MS` = 400 ms |
| `longPressTime` | `BTN_LONG_PRESS_MS / 500` = 2 | unit 0.5 s → long press `BTN_LONG_PRESS_MS` = 1000 ms |
| `debounceTime` | `BTN_DEBOUNCE_MS` = 40 | debounce, just below one read period (50 ms) |

Status codes (`fancyBTNStatusCode`): 0 `NOT_PRESSED`, 1 `NEW_PRESSED`, 2 `PRESSED`, 3 `NEW_RELEASED`, 4 `fancy_CLICKED`, 5 `fancy_DOUBLE_CLICK`, 6 `fancy_LONG_PRESS`. The values of all five buttons are in `fancyBTNstates[5]`.

### Start logic: `giveStart()`

```
RCJ_present  →  start = RCJ && !RCJ_Disable     (RCJ jury start, can be disabled)
otherwise   →  start = startSwitch              (physical switch, active low)
```

### Kill switch and failsafe

- `updateMotors()` reads the kill switch from the `readExpanders()` cache (`giveExpander(0, 3)`) — no extra I2C access in the motor cycle.
- `SW_FAILSAFE_KILL = 1`: as long as `swValid == false` (ESP link gone or SwitchBoard unreadable), **all motors are stopped** (`Enable = false`, `Break = true`). This is the protection independent of the SensorGuard.

### On the ESP32 (optional)

`readSwitchboard()` can read the two expanders on the ESP bus (`SW_READ_PERIOD_MS` throttle, `gSW` guard, failure counter up to `SW_FAIL_LIMIT`) and packs the result into one `DataSync` field:

```
SW_Bits = swByte | (btnByte << 8) | (valid << 16)
```

The Teensy unpacks exactly these bytes when `SYS_SWITCHBOARD_ON_ESP = 1`. **However, the default is `SYS_EN_SWITCHBOARD = 0` on the ESP32** and `SYS_SWITCHBOARD_ON_ESP = 0` on the Teensy — by default the SwitchBoard is read directly by the Teensy.

## INA219 (`lib/INA219`) — current/voltage

- Library by Rob Tillaart (v0.3.1), `begin(Wire1)` on the TNS bus
- **Main 0x40:** battery, `setMaxCurrentShunt(25, 0.005)` (25 A, 5 mΩ)
- **Motor 0x41:** VMOT, `setMaxCurrentShunt(20, 0.005)`
- **Dribbler 0x45:** present, but not read yet
- `giveMotorCurrent()` smooths over **6 measurements** (`INA_filter[6]`); also `giveMainVoltage()/giveMainCurrent()/giveMotorVoltage()`
- `Energy` accumulates consumption in Wh, resettable via `Energy_reset`
- Guard `gIna`, budget 4000 µs; the values are throttled to 10 Hz in test mode (`timer.power`), in the game the battery value runs at 10 Hz

## SRF08 (`lib/SRF08`) — ultrasonic (currently disabled)

The driver is mature, but **`readUS()` is commented out in `systemlib` — all `giveUS_*()` return 0**:

- **Non-blocking state machine** (`UNINITIALIZED`/`IDLE`/`RANGING` + `elapsedMillis`): trigger a measurement, collect the result later — no waiting in the cycle
- **Filter pipeline:** range validation (3–600 cm) → jump guard (40 cm) → median (window 5) → EMA (α = 0.30)
- `SRF08_ADDR` macro: printed 0xE0 (8-bit) → 0x70 (7-bit)
- Range presets 1M…6M (registers 24…139, 43 mm·reg + 43 mm), gain presets 0…31, `BUSY = 0xFF`
- `changeI2CAddress()` only when **exactly one** sensor is on the bus

## Cam (`lib/Cam`) — OpenMV cameras

- Two instances: **Cam1** on `UART_CAM1` (Serial2, Teensy 7/8), **Cam2** on `UART_CAM2` (Serial7, Teensy 28/29); `init(HardwareSerial&, 115200)`
- Reads lines from the OpenMV (buffer `LINE_BUF` = 96 characters)
- Provides the **goal bearing in the field coordinate system** (±180°): `angle_field = cam + imu` resp. `imu − cam` depending on `setSign()`; the `systemlib` init has `Cam1.setSign(false); Cam2.setSign(false)`
- `Update(headingDeg)` is called in `readSensors()` with the BNO heading (`Cam1.Update(BNO_OrbitDir)`, < 1 µs)
- API: `give_Angle()` (field angle), `give_Angle_Cam()` (camera angle), `give_BlobH()`, `isValid(maxAgeMs = 200)`; in the tactics as `giveCam1Angle()/giveCam2Angle()`

## PMW3389 (`lib/PMW3389`) — optical flow mouse (not wired)

- Driver (Sunjun Kim, LGPL) for the optical flow mouse over SPI with CS; `PMW3389(spi, csPin)`, `begin()`, `setCPI()` (default 800)
- `readBurst()` (motion burst register 0x50) returns `PMW3389_DATA { isMotion, isOnSurface, dx, dy, SQUAL, rawDataSum, max/minRawData, shutter }` — `dx/dy` in counts (CPI · count = inch)
- **Note:** the library is in the repo and according to the `enum.h` comment the mouse hangs on decoder address 6 — **but `systemlib.h` does not include it**. It is currently not integrated into the sensor wiring.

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

## Where the sensor data ends up: position fusion on the ESP32

The position is fused on the ESP32 from **odometry + radar** and reported to the Teensy via `DataSync`. Flow in `readSensors()`:

1. `datasync.update()` → own position/heading/Sensor_Mask; on the `BNO_Calib` flag `calibBNO()`
2. `readBNO()` → `readSwitchboard()` → `Radar.update()`
3. `Motor_SpeedVL/VR/HL/HR` from the DataSync are the **measured wheel speeds** (`Speed_real`) from the Teensy → `calculateFieldVelocityFromMotorRpm()` → field velocity
4. `calculatePosition(millis(), vx_field, vy_field, use_radar = true, use_odometry = true)`

`calculatePosition()` runs a **1D Kalman filter per axis**: odometry **leads** (prediction `x += v·dt`), the radar **corrects**. Key points:

- **Process noise** `Q = FUS_Q_BASE + (FUS_Q_SPEED·speed)² + (FUS_Q_ROT·omega)²` — during fast movements/turns the filter trusts the odometry less
- **Radar as measurement:** `R = (FUS_SIGMA_RADAR_CM / certainty)² · tiltFactor` (tilt up to `FUS_MAX_TILT_DEG` = 25° blurs the measurement by up to factor 2.7); the radar pair check (`radarAxisMeasurements`, sum must match the field span, blind zone at the wall, goal correction) yields 0–2 measurements per axis
- **Gate:** deviations beyond `FUS_GATE_SIGMA` = 3σ are ignored (outliers/multipath); stably deviating values beyond `FUS_REACQ_MS` = 300 ms (obstacle-like 1500 ms) reset the position (`FUS_REACQ_TOL_CM` = 4)
- **Latency compensation:** ring buffer `FUS_HIST_N` = 128 of filter states; radar corrections are applied `FUS_RADAR_LATENCY_MS` = 30 ms back into the history; motor lag `FUS_MOTOR_LAG_MS` = 20 ms plus measurement age
- **Dead time:** `motorSampleUs` is **never set on the ESP** — dead-time compensation is deliberately inactive in the code (code comment)
- **Validity:** σ ≤ `FUS_VALID_SIGMA` (5) → axis valid; σ > `FUS_LOST_SIGMA` (40) → `Position = −1` (lost); `Certainty = 1/(1 + 0.3·max(σx, σy))`
- Otherwise: `ODO_SCALE_X/Y` 0.860, jump limit `MAX_JUMP_CM` 20 (certainty × 0.2), start position 90/120 cm, `Sensor_Mask` additionally gets the BNO bit when the BNO is not ready

## SensorGuard budgets

See [Architecture](architecture.md#sensorguard-time-budgets-instead-of-blockades) for the mechanism. Budgets per sensor (µs):

| Board | Sensor | Budget | Guard |
|---|---|---|---|
| Teensy | IR ring | 2500 | `gIR` → `SB_T_IR` |
| Teensy | lines | 2500 | `gLine` → `SB_T_LINE` |
| Teensy | expanders | 2500 | `gExp` → `SB_T_EXP` |
| Teensy | INA219 | 4000 | `gIna` → `SB_T_INA` |
| ESP32 | radar (per sensor) | 3000 | `SB_ESP_RADAR0…3` |
| ESP32 | BNO055 | 3000 | `gBNO` → `SB_ESP_BNO` |
| ESP32 | SwitchBoard | 3000 | `gSW` → `SB_ESP_SWITCH` |
| ESP32 | ESP-NOW link | 4000 | `gLink` → `SB_ESP_LINK` |

3 consecutive overruns → only the culprit is switched off; restart after `SG_RETRY_MS` = 2000 ms, doubling up to `SG_RETRY_MAX_MS` = 30000 ms. In the game, re-probing switched-off sensors can be locked out (`setSensorProbes(false)` resp. `setProbesAllowed(false)`). The masks end up in `sensorMask` (PDS channel 27) and `sensorMaskEsp` (channel 28, from the DataSync).
