# Switches & buttons

All control elements of the robot: five switches, the start switch, five buttons and the RCJ jury start interface. They hang on two TCA9534 expanders on the SwitchBoard and are evaluated by `systemlib`.

- **Board:** Teensy 4.0 · **Bus:** `Wire1` · **Driver:** `lib/fancyBTN/fancyBTN.h` (+ TCA9534DW, see [I/O expander](io-expander.md))
- **Relevant code:** `readExpanders()`, `giveStart()`, `updateMotors()` in `lib/systemlib/systemlib.cpp`

## Use in the main program

- **Call:** `readExpanders()` every 50 ms (guard `gExp`); `fancyBTN.update()` on the other hand **every cycle**.
- **Tactics/start:** `giveStart()` decides between RCJ jury and the physical start switch; the `fancyBTNstates[5]` are available for menus/debug.
- **Safety:** the kill switch is read in `updateMotors()` from the cache; with `swValid == false` `SW_FAILSAFE_KILL` stops all motors.

## Pin assignment

Two TCA9534 sit on the SwitchBoard (pure inputs, power-up default):

| IC1 = `SW_EXP` (0x26) | | IC2 = `Button_EXP` (0x27) | |
|---|---|---|---|
| P0…P4 | SW5…SW1 (`swPin(4…0)` → `SWI[0…4]`) | P0…P4 | BTN1…BTN5 (`btnPin(0…4)`, one `fancyBTN` each) |
| P5 | **Start** (`startSwitch = !swPin(5)` — active low) | P5 | **RCJ** (`RCJ = btnPin(5)`) |
| P6 | RCJ disable (`RCJ_Disable = swPin(6)`) | P6 | RCJ out2 |
| P7 | RCJ detected (`RCJ_present = swPin(7)`) | P7 | PX2_DIO |

Additionally on the main board: `MAIN_SWITCH1` (bit 14) and `MAIN_BUTTON1` (bit 15) on IC7.

## Reading: `readExpanders()`

- The I2C reads are throttled to **`EXP_READ_PERIOD_MS` = 50 ms** (switches/buttons only change by human hands); the raw tables stay in the cache (`swByte`, `btnByte`).
- The block is guarded by `gExp` (SensorGuard, budget 2500 µs); if it may not read, the last bytes remain.
- **`fancyBTN.update(...)` however runs in every cycle** — otherwise e.g. `fancy_CLICKED` would persist for 50 ms and be misinterpreted as a new click in many loop passes.
- `swValid` indicates whether the switch data is trustworthy (with `SYS_SWITCHBOARD_ON_ESP` additionally: `datasync.isConnected()`).

## fancyBTN: debouncing and click detection

`lib/fancyBTN/fancyBTN.h` is a tiny button parser: `update(bool pressed)` per cycle, `getStatusCode()` returns the state. The instantiation in `systemlib.cpp` derives the thresholds from the 50 ms read period:

| Parameter | Value in code | Meaning |
|---|---|---|
| `sensitivity` | `BTN_DOUBLE_WINDOW_MS / 2` = 200 | unit 2 ms → double-click window `BTN_DOUBLE_WINDOW_MS` = 400 ms |
| `longPressTime` | `BTN_LONG_PRESS_MS / 500` = 2 | unit 0.5 s → long press `BTN_LONG_PRESS_MS` = 1000 ms |
| `debounceTime` | `BTN_DEBOUNCE_MS` = 40 | debounce, just under one read period (50 ms) |

Status codes (`fancyBTNStatusCode`):

| Code | Name | Meaning |
|---|---|---|
| 0 | `NOT_PRESSED` | button released |
| 1 | `NEW_PRESSED` | just pressed |
| 2 | `PRESSED` | held |
| 3 | `NEW_RELEASED` | just released |
| 4 | `fancy_CLICKED` | click |
| 5 | `fancy_DOUBLE_CLICK` | double click (within 400 ms) |
| 6 | `fancy_LONG_PRESS` | held ≥ 1000 ms |

The values of all five buttons are in `fancyBTNstates[5]`.

## Start logic: `giveStart()`

```
RCJ_present  →  Start = RCJ && !RCJ_Disable     (RCJ jury start, switchable off)
otherwise    →  Start = startSwitch              (physical switch, active low)
```

If the RCJ plug is detected (`RCJ_present`), only the jury counts: the start comes via `RCJ` (IC2, P5) and can be blanked out via the RCJ-disable switch (IC1, P6). Without an RCJ plug, the physical start switch applies.

## Kill switch and failsafe

- `updateMotors()` reads the kill switch from the `readExpanders()` cache (`giveExpander(0, 3)`) — no extra I2C access in the motor cycle.
- `SW_FAILSAFE_KILL = 1`: as long as `swValid == false` (ESP link gone or SwitchBoard unreadable), **all motors are stopped** (`Enable = false`, `Break = true`). This is the independent protection next to the SensorGuard.

## On the ESP32 (optional)

`readSwitchboard()` can read the two expanders on the ESP bus (`SW_READ_PERIOD_MS` throttle, `gSW` guard, failure counter up to `SW_FAIL_LIMIT`) and packs the result into a `DataSync` field:

```
SW_Bits = swByte | (btnByte << 8) | (valid << 16)
```

The Teensy unpacks exactly these bytes when `SYS_SWITCHBOARD_ON_ESP = 1`. **However, the default is `SYS_EN_SWITCHBOARD = 0` on the ESP32** and `SYS_SWITCHBOARD_ON_ESP = 0` on the Teensy — the SwitchBoard is therefore read directly by the Teensy by default.
