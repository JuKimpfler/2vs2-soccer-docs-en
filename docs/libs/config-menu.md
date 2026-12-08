# ConfigMenu

> This page mirrors `lib/ConfigMenu/ConfigMenu.md` from the teensy_code repo (branch `master`).

Config system for the robot: cycle through values (speed, dribbler on/off, …) with one button and adjust them. The display runs on the OLED (ELEGOO 0.96", SSD1306, 128x64, I2C address 0x3C) and in parallel on the WS2812B chain (4 LEDs on the main board + 8 on the IR ring).

## Usage

```cpp
#include <Adafruit_NeoPixel.h>
#include <ConfigMenu.h>

Adafruit_NeoPixel pixels(4 + 8, 22, NEO_GRB + NEO_KHZ800);
ConfigMenu config(pixels);               // OLED on Wire1 (SDA 17, SCL 16), address 0x3C
// ConfigMenu config(pixels, Wire, 0x3D); // different bus / address

void setup()
{
  sys.initialize();   // first, so PDS and Wire1 are running
  config.begin(8);    // NeoPixel brightness 8, configs pushed into telemetry via PDS.track()
}

void loop()
{
  // ...
  if (!inGame)
    config.handleButton(buttons[2]);  // fancyBTN status code from BTN3
  config.showLeds(!inGame);           // in a match: LEDs off AND display powered down

  sys.enableVDRIB(config.dribbler());
  int16_t v = config.speed();
}
```

## OLED wiring

| Display pin | Teensy 4.0 (Wire1, default) |
|---|---|
| VCC | 3.3 V or 5 V |
| GND | GND |
| SCL | 16 (SCL1) |
| SDA | 17 (SDA1) |

The bus runs at 1 MHz (like the system peripherals); the library uses the same clock for display transfers so the other I2C devices are not slowed down. A different bus/address is chosen via the constructor.

## Controls

| Button event | Effect |
|---|---|
| Click | next config |
| Long press (≥ 2 s, on release) | value + |
| Double click | value − |

The value stops at `min`/`max`.

## Display (OLED, 128x64)

```
┌─────────────────────────────┐
│ CONFIG                  1/2  │   header inverted, selection n/m
│ > Speed                60    │   one line per config, '>' = selected
│   Dribbler             ON    │   (selected line inverted), value on the right
│─────────────────────────────│
│ [██████████░░░░░░░░░░░░░░░░]  │   bar of the selected value
│ 10                       100 │   scale min/max
└─────────────────────────────┘
```

For on/off configs the bar is full (on) or empty (off); the scale is omitted. If there are more configs than fit into 64 px of height, the line height is narrowed and the detail line (bar) is dropped.

The display is on outside a match and powered down during one (`showLeds(false)`) — burn-in protection. Redraws happen only on change (full frame ≈ 12 ms at 1 MHz).

### NeoPixel (parallel)

| LEDs | Meaning |
|---|---|
| Main LED17–19 (stacked) | value as a bar in the config colour |
| Main LED20 | colour code of the value: red (min) → yellow → green (max) |
| IR ring rear (LED11–13) | which config, in the config colour |
| IR ring rest (LED14, 15, 8, 9, 10) | value as a bar in the config colour |

For on/off configs the bar LEDs glow green (on) or red (off); LED20 then shows the config colour. Depending on the value, the last LED of a bar is only partially lit.

The LED indices live in `namespace cfgled` in `ConfigMenu.h`.

## Adding a new config

1. In `ConfigMenu.h` add an entry to `enum ConfigId` before `CFG_COUNT`.
2. In `ConfigMenu.cpp` add a line to `DEFAULTS[]` at the same position: name, start value, min, max, step, colour, on/off.
3. Read with `config.get(CFG_…)`, optionally add a getter such as `speed()`.

Display (OLED line, LEDs) and controls adapt automatically; with more than ~4 configs the bar line moves away.

## API

| Function | |
|---|---|
| `begin(brightness)` | start NeoPixel + OLED, create PDS channel `CfgIndex` plus one per config |
| `handleButton(state)` | evaluate the fancyBTN status code |
| `showLeds(on)` | refresh the display, `on = false` → LEDs off, OLED down |
| `next()` / `change(dir)` | switch config / change value by `dir * step` |
| `get(id)` / `set(id, value)` | read / write a value (clamped to min/max) |
| `item(id)`, `selected()` | whole entry / selected config |
| `speed()`, `dribbler()` | shortcuts for the existing configs |

Values are not persisted; after a restart they are back to the start values.
