# Libraries

Both firmware repos are PlatformIO projects: everything under `lib/` is built automatically, the sketches in `src/` stay small and only call the libraries. This page gives an overview of **all libraries in use** — how they interact is described under [Architecture](architecture.md), details of the sensing under [Sensors](sensors/index.md).

## Teensy (`teensy_code/lib/`)

### Sensing and hardware drivers

| Library | Purpose | Details |
|---|---|---|
| `systemlib` | main library: initialization of all buses/sensors, `readSensors()` cycle, hardware switches (`SYS_EN_*`), heading computation | [Teensy Code](teensy-code.md) |
| `IR` | IR ball sensing: IR ring (16 sensors), calibration with offset/gain, LUT conversion | [IR ring](sensors/ir-ring.md) |
| `ADC108S102` | 8-channel SPI ADC: `ADC_Motor` (CS 30) + `ADC_Line1…6` (CS via 74HC138 on 31/32/33), pipelining | [ADC108S102](sensors/adc.md) |
| `LineDetector` | line/field-boundary detection: adaptive thresholds, escape direction, STUCK detection | [LineDetector](sensors/line-detector.md) |
| `INA219` | current/voltage: battery (0x40), motor (0x41), dribbler (0x45) on `Wire1` | [INA219](sensors/ina219.md) |
| `TCA9534DW` | GPIO expander: motor enable/dir, power rails, SwitchBoard IC1/IC2 (0x26/0x27) | [I/O expander](sensors/io-expander.md) |
| `Cam` | camera connection (OpenMV over UART): goal bearing in field coordinates | [Cameras](sensors/cam.md) |

### Movement and control

| Library | Purpose | Details |
|---|---|---|
| `Move` | OmniDrive movement: `setOmniWheelDir()`, `moveToPoint()` with 19 speed patterns, point arrays | [Movement functions](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/Move/Bewegungsfunktionen.md) |
| `pathfinding` | A* path planning on a 90 × 120 cell grid, used by `movePath()` | [Teensy Code](teensy-code.md) |
| `Regler` | heading controller: PID and ADRC, tuning guides included | [Regler](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/tree/master/lib/Regler) |

### Communication and infrastructure

| Library | Purpose | Details |
|---|---|---|
| `comProtokoll` | `DataSync` interface to the ESP32 | [Architecture](architecture.md) |
| `PDS` | telemetry/remote control (copy from `Robotic_PDS`, sync with `tools/sync_pds.py`) | [PDS](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/PDS/PDS.md) |
| `SensorGuard` | time budgets per sensor; `endCycle()` switches off the culprit on cycle overrun | [SensorGuard](sensors/sensorguard.md) |
| `Utils` | helper functions | [Utils](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/Utils/Utils.md) |

### Operation

| Library | Purpose | Details |
|---|---|---|
| `ConfigMenu` | settings/config menu on the OLED | [ConfigMenu](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/ConfigMenu/ConfigMenu.md) |
| `fancyBTN` | buttons `BTN1…BTN5`: double click (100 ms), long press (3 s), 8 ms debounce | [Switches & buttons](sensors/buttons.md) |
| `include` | central parameters (`params.h`, `enum.h`) | [Parameters](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/include/params.h) |

### External dependencies (`platformio.ini` → `lib_deps`)

- `adafruit/Adafruit SSD1306@^2.5.9` and `adafruit/Adafruit GFX Library@^1.11.9` — OLED display (config menu/PDS). All other drivers live as libraries in the repo.

## ESP32 (`esp32_code/lib/`)

| Library | Purpose | Details |
|---|---|---|
| `systemlib` | main library: initializes all sensors, computes the position fusion (`calculatePosition()`) | [ESP32 Code](esp32-code.md) |
| `BNO055` | IMU (heading), IMU mode, orbit direction | [BNO055](sensors/bno055.md) |
| `XM125` | driver for the Acconeer XM125 radar sensor | [Radar](sensors/radar.md) |
| `RadarArray` | 4× XM125, wait-free cyclic measurement (register machine) | [Radar](sensors/radar.md) |
| `esp_link` | ESP-NOW bridge to the partner robot | [ESP32 Code](esp32-code.md) |
| `comProtokoll` | `DataSync` interface to the Teensy | [Architecture](architecture.md) |
| `SensorGuard` | time budgets per sensor; switches off offenders (e.g. ESP-NOW) | [SensorGuard](sensors/sensorguard.md) |
| `AmazingMusic` | sound output (buzzer) | — |
| `Utils` | helper functions | [Utils](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code/-/blob/master/lib/Utils/Utils.md) |
| `include` | central parameters (`params.h`, `enum.h`) | [include](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code/-/blob/master/lib/include/include.md) |

### External dependencies (`platformio.ini` → `lib_deps`)

- `pfeerick/elapsedMillis@^1.0.6` — everything else (radar, IMU, buses) lives as a library in the repo.

## Present in both repos

`comProtokoll`, `SensorGuard` and `Utils` exist with identical purpose in both firmware repos: `comProtokoll` carries the `DataSync` structure between Teensy and ESP32, `SensorGuard` monitors the cycle times on both boards, `Utils` bundles helper functions. When changing them, always maintain both copies.
