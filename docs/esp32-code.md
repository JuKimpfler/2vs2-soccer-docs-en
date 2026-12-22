# ESP32 Code

Repo: koalas/2vs2_soccer/esp32_code (branch `master`)

PlatformIO project for the **Seeed XIAO ESP32-S3** (an `esp32c3` environment also exists, default is the S3).

## Repository layout

```
src/Main.cpp             current program (single sketch)
lib/                     libraries (built automatically)
test/                    tests
platformio.ini           PlatformIO configuration
.gitlab-ci.yml           CI: firmware build + cppcheck
```

## PlatformIO configuration (`platformio.ini`)

- Environments: `seeed_xiao_esp32s3` (default) and `seeed_xiao_esp32c3`, Arduino framework
- Only external dependency: `pfeerick/elapsedMillis@^1.0.6` — everything else (radar, IMU, buses) is a library inside the repo
- `monitor_dtr = 0`, `monitor_rts = 0` (XIAO serial)
- The shared I²C bus for the BNO055, radar and SwitchBoard runs at 400 kHz (`I2C_BUS_HZ`).

## Main program: `src/Main.cpp` (87 lines)

The ESP32 is the **sensor unit** of the robot and the **radio link** to the partner robot. The sketch is deliberately small — the work sits in `systemlib` (radar, BNO, position) and `esp_link`.

Global instances (from the code):

```cpp
systemlib sys;
esp_link esplink;
elapsedMicros cycle_tim;
SensorGuard gLink("ESP-NOW", SG_BUDGET_LINK_US, 3, SG_RETRY_MS, SG_RETRY_MAX_MS);
```

### `setup()`

1. `sys.initialize()` — buses, sensors, expanders (systemlib)
2. `sys.guards.add(gLink, SB_ESP_LINK)` — put the ESP-NOW update under the time-budget supervision of the SensorGuard
3. `esplink.begin()` — start the ESP-NOW bridge
4. `pinMode(2, OUTPUT)` (buzzer), `pinMode(3, INPUT)` (switch)
5. Short buzzer beep: 100 ms HIGH — "initialization done"

### `loop()` — cycle by cycle

```cpp
sys.readSensors();                       // read sensors, compute position

// 1. Put own data onto the radio link:
//    position from the ESP (radar), the rest from the Teensy (via DataSync)
esplink.x  = ds.PositionX;   // own field position (radar+BNO, computed in the ESP)
esplink.y  = ds.PositionY;
esplink.Ball_x = ds.BallPositionX;       // ball position from the Teensy (IR ring)
esplink.hasBall = ds.hasBall;
esplink.Strategie = ds.Strategie;
esplink.Battery = ds.BatteryVoltage;
esplink.BallPath = ds.BallPath;          // A* path length to the ball (Teensy)

// 2. Serve ESP-NOW only when the SensorGuard allows it
if (gLink.allow()) {
    gLink.begin();
    esplink.update();                    // hello/data rate, process reception
    gLink.end();
} else if (esplink.Connected) {
    esplink.reset();                     // drop the link
}

// 3. Partner data back into the DataSync -> Teensy
ds.espCon          = esplink.Connected;
ds.PositionX2      = esplink.x2;
ds.PositionY2      = esplink.y2;
ds.BallPositionX2  = esplink.Ball_x2;
ds.BallPositionY2  = esplink.Ball_y2;
ds.hasBall2        = esplink.hasBall2;
ds.Strategie2      = esplink.Strategie2;
ds.BatteryVoltage2 = esplink.Battery2;
ds.BallPath2       = esplink.BallPath2;

// 4. Cycle time: elapsedMicros cycle_tim -> Cycle_time -> DataSync
//    min/avg/max over a 1 s window -> Cycle_min/avg/max -> DataSync
//    (the Teensy outputs the values via PDS)
sys.guards.endCycle((uint32_t)cycle);    // if cycle > CYCLE_WARN_US:
                                         // switch the culprit off among the sensors
```

Interesting aspects of this structure:

- **The ESP32 relays the team data.** Its ball knowledge comes from the Teensy (`ds.BallPositionX`), and it sends it together with its own position to the partner. Conversely, the partner data lands back in the `DataSync`, from which the Teensy reads it — the ESP32 is a router between the serial and the radio link.
- **ESP-NOW is optional.** When the SensorGuard switches `gLink` off (budget exceeded), an existing connection is discarded immediately instead of running on with stale data.
- **Cycle times travel along:** the 1 s statistics (min/avg/max) are passed to the Teensy and made visible via PDS.

## RadarArray — the wait-free measurement

`lib/RadarArray/RadarArray.md` in the repo describes the 4 XM125 sensors; the library solves the central problem: one XM125 needs several ms per measurement — queried serially that would blow up the cycle.

- **Non-blocking:** each radar measurement runs over several cyclic steps (trigger → check for result → read out), distributed across many loop cycles. Only ~1 ms of work falls into each cycle, no waiting pauses.
- **Startup and recovery:** at boot, the array waits up to 1.5 s once for all four sensor addresses. Before a blocking setup or retry, it pings the address so a missing sensor does not stall the loop. An idle hook continues servicing the Teensy link during necessary waits.
- **Diagnostics:** USB/serial output is disabled in the game firmware because the XIAO ESP32-S3 otherwise waits for a serial monitor to be opened. Radar and link status are sent to the Teensy and shown in the PDS diagnostic box.
- **Data record:** `RadarData { Dist, DistRaw, Strenght, Peaks, isCon, Time }` —
  - `Dist` is the **alpha-beta-filtered value in counts**, `DistRaw` the unfiltered one (for the position fusion); counts, not directly mm
  - `Strenght` = signal quality of the peak,
  - `Peaks` = number of reflections found,
  - `isCon` = connection to the sensor is up,
  - `Time` = timestamp of the measurement (basis for the age/certainty decay).
- **Sensor order:** `RadarVo = 0` (0x55), `RadarRe = 1` (0x57), `RadarHi = 2` (0x52), `RadarLi = 3` (0x54) — front/right/back/left. Their distance, signal-strength, peak-count and connection-status values are sent to the Teensy over SerialSync (IDs 34–49).
- A detailed sub-chapter on the XM125 driver and the radar wiring: [Sensor libraries](sensors/radar.md).

## Position determination (systemlib on the ESP32)

The field position is **fused on the ESP32 from odometry + radar** and reported to the Teensy via `DataSync`:

- **Odometry:** the ESP32 reads the **measured** wheel speeds (`Motor_SpeedVL/VR/HL/HR` = `Speed_real` from the Teensy) and converts them with `calculateFieldVelocityFromMotorRpm()` into a field velocity (wheel matrix, rotation with heading midpoint, `ODO_SCALE_X/Y` 0.860)
- **Radar:** 4x XM125 (`RadarArray`, front/right/back/left) and the **BNO055** (heading)
- `calculatePosition()` runs a **1D Kalman filter per axis**: odometry leads (prediction `x += v·dt`), the radar corrects (`R = (FUS_SIGMA_RADAR_CM / certainty)² · tiltFactor`)
- **The radar pair check** yields 0–2 measurements per axis for the filter: both opposing sensors measure the same field span, their sum must match
  - Individually: the sensor must answer, have a peak, the value must fit the field
  - **Blind zone** near the wall: values above `span − POS_BLIND_CM` are dropped (the radar can no longer see the wall there)
  - **Pair check:** sum too small → a sensor saw an obstacle, the **longer** path wins; sum too large → wall missed (multipath echo), the **shorter** one wins
- **Goal correction:** standing in front of a goal, the sensor sees the goal's back wall instead of the field wall; the correction is folded into the `goalOffset` of the Y measurements, `AtGoal` flags it
- **Output filtering:** deviations beyond `FUS_GATE_SIGMA` = 3σ are ignored (gate); stably deviating values beyond 300/1500 ms reset the position (reacquisition); radar corrections are applied `FUS_RADAR_LATENCY_MS` = 30 ms back into the filter history
- **Validity:** σ ≤ `FUS_VALID_SIGMA` (5) → axis valid; σ > `FUS_LOST_SIGMA` (40) → `Position = −1` (lost); `Certainty = 1/(1 + 0.3·max(σx, σy))`

All parameters (`FUS_*` in `params.h`) and filter details: [Sensor libraries](sensors/fusion.md).

All parameters and details: [lib/systemlib/systemlib.md](libs/esp32-systemlib.md) in the esp32_code repo (sections *Position aus den Radarwerten*, *Tore*, *Certainty*, German).

## SwitchBoard, buzzer, switch

- `SW_Bits` in the `DataSync` **can** be filled on the ESP32: `readSwitchboard()` reads the SwitchBoard expanders (IC1/IC2, addresses 0x26/0x27, throttle `SW_READ_PERIOD_MS`, guard `gSW`, failure counter up to `SW_FAIL_LIMIT`) and packs the bytes as `swByte | btnByte<<8 | valid<<16`. **However, this is disabled by default** (`SYS_EN_SWITCHBOARD = 0` on the ESP, `SYS_SWITCHBOARD_ON_ESP = 0` on the Teensy) — by default the Teensy reads the SwitchBoard itself over `Wire1`. Details: [Sensor libraries](sensors/buttons.md).
- **Buzzer (pin 2):** beep after successful initialization; more tones are possible via `AmazingMusic`.
- **Switch (pin 3):** direct input on the XIAO.

## SensorGuard on the ESP32

- `gLink` (budget `SG_BUDGET_LINK_US`, 3 attempts, retry `SG_RETRY_MS` → `SG_RETRY_MAX_MS`) guards the ESP-NOW update — the most expensive operation in the cycle (WiFi).
- `allow()` decides before every `esplink.update()` whether the sensor may run this cycle; `endCycle()` evaluates and switches off the culprit when `CYCLE_WARN_US` is exceeded.
- Switched-off sensors are listed in `Sensor_Mask`, which goes to the Teensy in the `DataSync`.

## ESP-NOW bridge (`esp_link`)

Details and packet format: see [Architecture](architecture.md#esp32-esp32-esp_link-esp-now). In short:

- `begin()` starts the bridge, `update()` periodically searches for the partner (`MSG_HELLO` broadcast every 200 ms) and, while connected, sends an `MSG_DATA` packet every 10 ms
- After 1000 ms without reception the link counts as disconnected; `Connected` shows the status
- `DEVICE_NAME` (`"ESP2"`) must be adapted per board, `LINK_CHANNEL` must be the same on both boards
- Both ESPs must be flashed with the same packet version — packets with the wrong length are discarded
- Status LED: `LINK_LED_PIN` 21 (XIAO user LED, active low), 250 ms blink interval when disconnected

## Libraries (`lib/`)

| Library | Purpose |
|---|---|
| `systemlib` | main library: initializes all sensors, computes the position ([systemlib.md in the repo](libs/esp32-systemlib.md), German) |
| `BNO055` | IMU (heading) |
| `RadarArray` | 4x XM125 radar, wait-free cyclic measurement (see above) |
| `XM125` | driver for the Acconeer XM125 radar sensor |
| `esp_link` | ESP-NOW bridge to the partner robot |
| `comProtokoll` | `DataSync` interface to the Teensy (see [Architecture](architecture.md)) |
| `SensorGuard` | time budgets per sensor; switches off offenders (e.g. ESP-NOW) |
| `AmazingMusic` | sound output |
| `Utils` | helper functions |
| `include` | central parameters |

## CI (`.gitlab-ci.yml`)

- Builds **both** environments (`seeed_xiao_esp32s3` and `seeed_xiao_esp32c3`) on every push
- Artifacts `firmware.bin`/`firmware.elf` for 2 weeks
- `cppcheck` with `allow_failure: true` — static analysis does not block
- Pipeline rules: only for merge requests and the default branch

## Building and flashing

```bash
pio run -e seeed_xiao_esp32s3              # build
pio run -e seeed_xiao_esp32s3 -t upload    # flash
pio device monitor                         # serial output
```
