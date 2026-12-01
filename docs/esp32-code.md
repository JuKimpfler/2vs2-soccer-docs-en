# ESP32 Code

Repo: [koalas/2vs2_soccer/esp32_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code) (GitLab, branch `master`)

PlatformIO project for the **Seeed XIAO ESP32-S3**. The ESP32 receives the navigation data from the Teensy and plans tactics and paths on top of it.

## Repository layout

```
src/Main.cpp             current program
lib/                     libraries (built automatically)
test/                    tests
platformio.ini           PlatformIO configuration
```

## Program

`src/Main.cpp` is the entry point.

!!! note "To be expanded"
    Document the main file, FreeRTOS tasks and core assignment (planned: core 0 = SPI reception + safety, core 1 = pathfinding/tactics — see [Sensor Fusion](sensorfusion.md)).

## Libraries (`lib/`)

| Library | Purpose |
|---|---|
| `BNO055` | IMU (orientation/rotation) |
| `RadarArray` | control of the 4 XM125 radar sensors |
| `XM125` | driver for the Acconeer XM125 radar sensor |
| `esp_link` | SPI link to the Teensy (`NavPack` reception) |
| `AmazingMusic` | sound output |
| `SensorGuard` | sensor plausibility / protection |
| `Utils` | general helpers |
| `comProtokoll` | communication protocol |
| `systemlib` | low-level system functions |

## Build and flash

```bash
pio run              # build
pio run -t upload    # flash
pio device monitor   # serial output
```

!!! note "To be expanded"
    Add emergency-stop logic, WiFi/flash tooling (`NetworkFlasher`) and CI.
