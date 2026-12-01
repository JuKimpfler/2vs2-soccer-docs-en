# ESP32 Code

Repo: [koalas/2vs2_soccer/esp32_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code) (branch `master`)

PlatformIO project for the **Seeed XIAO ESP32-S3** (an `esp32c3` environment also exists, the default is the S3).

## Repository layout

```
src/Main.cpp             current program (single sketch)
lib/                     libraries (built automatically)
test/                    tests
platformio.ini           PlatformIO configuration
```

## PlatformIO configuration (`platformio.ini`)

- Environments: `seeed_xiao_esp32s3` (default) and `seeed_xiao_esp32c3`, Arduino framework
- Only external dependency: `pfeerick/elapsedMillis@^1.0.6`
- `monitor_dtr = 0`, `monitor_rts = 0` (XIAO serial)

## Main program: `src/Main.cpp`

The ESP32 is the robot's **sensor unit** and the **radio link** to the partner robot.

### `setup()`

1. `sys.initialize()` — buses, sensors, expanders (systemlib)
2. `sys.guards.add(gLink, SB_ESP_LINK)` — put the ESP-NOW update under the SensorGuard time-budget monitoring
3. `esplink.begin()` — start the ESP-NOW bridge
4. Buzzer on pin 2 (output), switch on pin 3 (input); a short buzz signals "initialization done"

### `loop()`

```cpp
sys.readSensors();                       // read sensors, compute position

// 1. Put own data onto the radio link:
//    position from the ESP (radar), the rest from the Teensy (via DataSync)
esplink.x  = ds.PositionX;   // own field position (radar+BNO, computed on the ESP)
esplink.y  = ds.PositionY;
esplink.Ball_x = ds.BallPositionX;       // ball position from the Teensy (IR ring)
esplink.hasBall = ds.hasBall;
esplink.Strategie = ds.Strategie;
esplink.Battery = ds.BatteryVoltage;
esplink.BallPath = ds.BallPath;          // A* path length to the ball (Teensy)

// 2. Only service ESP-NOW when the SensorGuard allows it
if (gLink.allow()) {
    gLink.begin();
    esplink.update();                    // hello/data cadence, process reception
    gLink.end();
} else if (esplink.Connected) {
    esplink.reset();                     // discard the connection
}

// 3. Partner data back into the DataSync -> Teensy
ds.espCon = esplink.Connected;
ds.PositionX2 = esplink.x2;              // position of the partner robot
ds.BallPositionX2 = esplink.Ball_x2;     // ball according to the partner robot
ds.hasBall2 = esplink.hasBall2;
// ...

// 4. Measure cycle time: min/avg/max over 1 s -> DataSync
//    (the Teensy prints these values over PDS)
sys.guards.endCycle((uint32_t)cycle);    // time budget control
```

## Position calculation (systemlib on the ESP32)

The field position is computed **on the ESP32** and reported to the Teensy via `DataSync`:

- Sensors: **4x XM125 radar** (`RadarArray`, positions front/left/rear/right) and **BNO055** (heading)
- `calculatePosition()` works per axis with the **pair of opposing sensors**: both measure the same field span, so their sum must add up
  - Individually: the sensor must answer, have a peak, and deliver a value that fits into the field
  - **Blind zone** near a wall: values above `span − POS_BLIND_CM` are discarded (the radar can no longer see the wall from there)
  - **Pair check:** sum too small → one sensor saw an obstacle, the **longer** distance wins; sum too large → a wall was missed (multipath echo), the **shorter** distance wins
- **Goal correction:** when the robot stands in front of a goal, the sensor sees the goal's back wall instead of the field wall; within the ±12 cm band of the goal edge the two cases are blended, `AtGoal` indicates the correction
- **Certainty** = plausibility × age factor (falls linearly to 0 after 1000 ms); values: 1.00 pair matches / 0.60 only one sensor / 0.30 contradiction / 0 unusable

All parameters and details: [lib/systemlib/systemlib.md](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code/-/blob/master/lib/systemlib/systemlib.md) in the esp32_code repo (sections *Position aus den Radarwerten*, *Tore*, *Certainty*, German).

## ESP-NOW bridge (`esp_link`)

Details and packet format: see [Architecture](architecture.md#esp32-esp32-esp_link-esp-now). In brief:

- `begin()` starts the bridge, `update()` periodically searches for the partner (`MSG_HELLO` broadcast every 200 ms) and, while connected, sends an `MSG_DATA` packet every 10 ms
- After 1000 ms without reception the connection is considered lost; `Connected` shows the status
- `DEVICE_NAME` (`"ESP2"`) must be adjusted per board, `LINK_CHANNEL` must be identical on both boards
- Both ESPs must be flashed with the same packet version — packets with wrong lengths are discarded

## Libraries (`lib/`)

| Library | Purpose |
|---|---|
| `systemlib` | main library: initializes all sensors, computes the position ([systemlib.md in the repo](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code/-/blob/master/lib/systemlib/systemlib.md)) |
| `BNO055` | IMU (heading) |
| `RadarArray` | 4x XM125 radar, non-blocking cyclic measurement |
| `XM125` | driver for the Acconeer XM125 radar sensor |
| `esp_link` | ESP-NOW bridge to the partner robot |
| `comProtokoll` | `DataSync` interface to the Teensy (see [Architecture](architecture.md)) |
| `SensorGuard` | time budgets per sensor; switches overruns (e.g. ESP-NOW) off |
| `AmazingMusic` | sound output |
| `Utils` | helpers |
| `include` | central parameters |

## Build and flash

```bash
pio run -e seeed_xiao_esp32s3              # build
pio run -e seeed_xiao_esp32s3 -t upload    # flash
pio device monitor                         # serial output
```

CI runs as a GitLab pipeline (`.gitlab-ci.yml`).
