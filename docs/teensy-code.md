# Teensy Code

Repo: [koalas/2vs2_soccer/teensy_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code) (GitLab, branch `master`)

PlatformIO project for the **Teensy 4.0**. The Teensy is the sensing and control heart of the robot.

## Repository layout

```
src/                    current program (tactics)
lib/                    libraries (built automatically)
test/                   tests
docs/                   docs files inside the repo
pcbs/                   references to the PCBs
tools/                  helper scripts
platformio.ini          PlatformIO configuration
```

## Current program

`src/claudeTactic_Standard_NoDribbler.cpp` — standard tactics without dribbler.

!!! note "To be expanded"
    To follow: program structure, control loop, startup behavior (ConfigMenu), debug output.

## Libraries (`lib/`)

| Library | Purpose |
|---|---|
| `ADC108S102` | 8-channel ADC (among others the IR ring) |
| `Cam` | camera connection over UART |
| `ConfigMenu` | settings/config menu on the robot |
| `INA219` | voltage/current measurement |
| `IR` | IR ball sensing |
| `LineDetector` | line/field boundary detection |
| `PDS` | distance sensing (PDS) |
| `PMW3389` | optical flow mouse (odometry) |
| `Regler` | motor control / drive regulation |
| `SRF08` | ultrasonic distance sensor |
| `SensorGuard` | sensor plausibility / protection |
| `TCA9534DW` | GPIO expander |
| `Utils` | general helpers |
| `comProtokoll` | communication protocol (incl. link to the ESP32) |
| `fancyBTN` | button handling |
| `pathfinding` | pathfinding library (see [Pathfinding](pathfinding.md)) |
| `systemlib` | low-level system functions |

## Build and flash

```bash
pio run              # build
pio run -t upload    # flash
pio device monitor   # serial output
```

!!! note "To be expanded"
    Add pin assignments, CI pipeline (`.gitlab-ci.yml`) and debug procedures.
