# I/O expander (TCA9534DW)

The TCA9534DW is an 8-bit I/O expander over I2C. The Teensy board carries **five of them** on the TNS bus (`Wire1`): two for the motor ESCON lines, one for supply enables and two on the SwitchBoard for switches/buttons.

- **Board:** Teensy 4.0 · **Bus:** `Wire1` · **Driver:** `lib/TCA9534DW/TCA9534DW.h` in the [teensy_code repo](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/TCA9534DW/TCA9534DW.h)

## Use in the main program

- **Writing (every cycle):** `updateMotors()` renews the ESCON lines of the four motors (`Motor12_EXP.write(out & 0xFF)`, `Motor34_EXP.write(out >> 8)`).
- **Reading (50 ms):** `readExpanders()` reads the SwitchBoard + `MAIN_SWITCH1`/`MAIN_BUTTON1` throttled; the kill switch comes from this cache (`giveExpander(0, 3)`).
- **Once (init):** `Power_EXP` is configured only at start (`POWER_EXP_RUN` + `enableVMOT()`/`enableVDRIB()`/`disableLIGHTBARRIER()`/`enableLINE()`/`enableI2C()`).

## Driver API

The driver is deliberately minimal:

| Function | Purpose |
|---|---|
| `TCA9534DW(TwoWire*, address)` | constructor (bus + address) |
| `setup(...)` | direction per pin (input/output, also all 8 pins at once) |
| `write(byte)` / `writePin(pin, value)` | write outputs |
| `read()` / `readPin(pin)` | read inputs |
| `getPinState(pin)` | last written/read state |

## The five instances

| Instance | IC | Address | Assignment |
|---|---|---|---|
| `Motor12_EXP` | IC9 | 0x22 | bits 0–7: ESCON lines VR/HR/DR (see `updateMotors()`) |
| `Motor34_EXP` | IC7 | 0x20 | bits 8–15: ESCON HL/VL, plus `MAIN_SWITCH1` (bit 14) and `MAIN_BUTTON1` (bit 15) |
| `Power_EXP` | IC8 | 0x23 | supply enables (see below) |
| `SW_EXP` | IC1 (SwitchBoard) | 0x26 | switches + start + RCJ (see [Switches & buttons](buttons.md)) |
| `Button_EXP` | IC2 (SwitchBoard) | 0x27 | buttons + RCJ out |

## Init order: output BEFORE direction

!!! danger "Critical — otherwise the ESCON controllers start"
    After power-up the output register reads `0xFF`. **First `write(0x00)`, then `setup(false)`** — otherwise a `setup()` would first pull all ESCON enables HIGH and the motor controllers would be released immediately.

```cpp
Motor12_EXP.write(0x00);   Motor12_EXP.setup(false);
Motor34_EXP.write(0x00);   Motor34_EXP.setup(false,false,false,false,false,false,true,true);
                           // P6/P7 = MAIN_SWITCH1 / MAIN_BUTTON1 (inputs)
Power_EXP.write(POWER_EXP_RUN);  Power_EXP.setup(false);
```

`enum.h` assigns the motor bits as follows: `MotorVR` EN/DIR/STOP = 0/1/2, `MotorHR` = 3/4/5, `MotorDR` EN/DIR = 6/7, `MotorHL` = 8/9/10, `MotorVL` = 11/12/13; `MAIN_SWITCH1` = 14, `MAIN_BUTTON1` = 15. `updateMotors()` rewrites the motor expanders **every cycle** (`Motor12_EXP.write(out & 0xFF)`, `Motor34_EXP.write(out >> 8)`) — bits 0–7 → IC9, bits 8–15 → IC7.

## Power expander (IC8) — supply enables

| Function | Bit (IC8) | Polarity |
|---|---|---|
| `enableVMOT()` | `VMOT_EN` (1) | active high |
| `enableVDRIB()` | `VDRIB_EN` (0) | active high |
| `enableLINE()` | `LINE_EN` (3) | active high |
| `enableLIGHTBARRIER()` | `LIGHT_BARRIER_EN` (2) | **active low** |
| `enableI2C()` | `I2C_INTERCON_3V3_EN` (5) | **active low** |

`POWER_EXP_RUN = (1<<VDRIB_EN) | (1<<VMOT_EN) | (1<<LIGHT_BARRIER_EN) | (1<<LINE_EN)` — the start configuration of the power expander. After `setup(false)` the `systemlib` init calls `enableVMOT()`, `enableVDRIB()`, `disableLIGHTBARRIER()`, `enableLINE()` and `enableI2C()`.

## Read throttling

The SwitchBoard expanders (IC1/IC2) are only read every `EXP_READ_PERIOD_MS` = 50 ms (see [Switches & buttons](buttons.md)); the motor expanders are written every cycle as described.
