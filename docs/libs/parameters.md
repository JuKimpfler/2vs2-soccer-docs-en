# include — central project configuration

> This page mirrors `lib/include/include.md` from the esp32_code repo (branch `master`); the parameter files of the Teensy side live under `teensy_code/lib/include/`.

Not a library in the strict sense, but the **central configuration point** of
the project. Both headers are pure definitions and are included by practically
every other library.

Files: `enum.h` (pin assignment), `params.h` (bus/protocol parameters)

> **Changes here affect the whole project.** Pins, addresses and packet sizes
> are defined in exactly one place — libraries must not keep their own copies.

---

## `enum.h` — pin assignment and hardware IDs

State of the boards in `pcbs/` (Main V2.0, Bottom, DasSwitchBoard V2.0). The
reference for this is the hardware map in
`src/CheckSystems.cpp`.

### Interfaces

| Define | Value | Meaning |
|---|---|---|
| `USBC_UART` | `Serial` | USB serial for console output |
| `UART_DBG` | `Serial1` | DBG-INTERCON (Teensy 0/1) → debugger board, `lib/PDS/PDS.md`. Also set in the `build_flags` because `PDS.cpp` does not include this file |
| `UART_CAM1` / `UART_CAM2` | `Serial2` / `Serial7` | cameras CAM1 (Teensy 7/8) / CAM2 (28/29) |
| `UART_DIO` | `Serial3` | UART/DIO connector J6 (Teensy 14/15) |
| `UART_SUBCPU` | `Serial6` | ESP32-C3 SubCPU (Teensy 24/25) |
| `LED_LENGTH` | `19` | number of LEDs on the RGB output |

### Motor IDs

| Define | Value | Motor |
|---|---|---|
| `MotorVL_ID` | 0 | front left |
| `MotorHL_ID` | 1 | back left |
| `MotorVR_ID` | 2 | front right |
| `MotorHR_ID` | 3 | back right |
| `MotorDR_ID` | 4 | dribbler |

### Wheel → ESCON module

The main board has four ESCON modules MO1…MO4 (sheet 6/7) and a fifth one for
the dribbler (sheet 13). The current wheel assignment in `enum.h` is:

| Wheel | Module | PWM (AI1+) | Enable / direction / stop | ADC speed / current |
|---|---|---|---|---|
| VL | MO1 | 3 | bit 0 / 1 / 2 | IN1 / IN0 |
| HL | MO2 | 4 | bit 3 / 4 / 5 | IN3 / IN2 |
| VR | MO3 | 5 | bit 8 / 9 / 10 | IN5 / IN4 |
| HR | MO4 | 6 | bit 11 / 12 / 13 | IN7 / IN6 |
| DR | Dribbler | 2 | bit 6 / 7 / – | Teensy 27 / 26 (`MotorDR_AO1/AO2`) |

If the mapping is wrong, swap all lines of a wheel together in `enum.h` —
PWM, expander bits and ADC channels always belong to one module.

Constants per wheel: `MotorXX_PWM`, `MotorXX_EN`, `MotorXX_DIR`,
`MotorXX_STOP`, `MotorXX_RPM`, `MotorXX_CUR`.

**ESCON control lines** (bit numbers 0…15 across two
[TCA9534DW](../sensors/io-expander.md)): bits 0…7 = IC9 (`0x22`) P0…P7,
bits 8…15 = IC7 (`0x20`) P0…P7. Three lines per module in a row:

| Offset | Line | ESCON input | Function |
|---|---|---|---|
| +0 | `MOx_DO1` | DI2 | enable, HIGH = enabled |
| +1 | `MOx_DIO3` | DI3 | direction |
| +2 | `MOx_DIO4` | DI4 | stop, HIGH = stop (assumed) |

IC7 P6/P7 (`MAIN_SWITCH1` = 14, `MAIN_BUTTON1` = 15) are inputs.

**Motor ADC** IC10 ([ADC108S102](../sensors/adc.md), CS 30):
IN0…IN7 = MO1_AO1, MO1_AO2, MO2_AO1, … MO4_AO2. What AO1/AO2 output is set by
the ESCON configuration; assumed, as on the old board, is AO2 = speed,
AO1 = current. Verify with `CheckSystems`, step 12 (`m`).

### Enables on IC8 (`0x23`), bit numbers

| Constant | Bit | Meaning |
|---|---|---|
| `VDRIB_EN` | 0 | dribbler voltage (additionally switch SW19) |
| `VMOT_EN` | 1 | motor voltage (additionally switch SW3) |
| `LIGHT_BARRIER_EN` | 2 | LED of the light barrier |
| `LINE_EN` | 3 | line LEDs of the bottom board |
| `UART_DIO1` | 4 | DIO to the UART/DIO connector |
| `I2C_INTERCON_3V3_EN` | 5 | 3V3 on the I2C-INTERCON, **LOW = on** |

`systemlib::initialize()` sets bits 0…3 and leaves 4/5 LOW.

### Other pins

| Constant | Pin | Meaning |
|---|---|---|
| `KICKER_PORT` | 9 | kick, pulse duration limited to 150 ms in hardware |
| `ROBO_ID` | 21 | robot identification (robot 1 / 2) |
| `RGB_DATA_3V3` | 22 | WS2812B data line |
| `LIGHT_BARRIER` | 23 | light barrier (LDR), analog |
| `MotorDR_DO1` | 20 | feedback from the dribbler ESCON |

The start switch is no longer a Teensy pin but SwitchBoard IC1 P5
(`giveExpStartSwitch()`).

**SPI** (`SPI`): `SPI_MOSI` / `SPI_MISO` / `SPI_SCK` = 11 / 12 / 13,
`ADC108S102_Motor_CS` = 30, `SPI_TNS_CS` = 10 (CS of the SPI-INTERCON, unused
by the bottom board). The six line ADCs are selected via the bottom board's
74HC138: `SPI2_DEC_A` / `_B` / `_C` = 31 / 32 / 33, address 0…5 = line ADC
1…6, 6 = mouse sensor, 7 = none.

**I²C:** `I2C_TNS_SCL` / `_SDA` = 16 / 17 (`Wire1`), `I2C_ESP_SDA` / `_SCL` =
18 / 19 (`Wire`, via the jumpers JP1/JP2).

**UARTs:**

| Constant | Pin | Usage |
|---|---|---|
| `DBG_RX` / `DBG_TX` | 0 / 1 | DBG-INTERCON (`UART_DBG`) |
| `UART1_TNS_RX` / `_TX` | 7 / 8 | CAM1 (`UART_CAM1`) |
| `UART_DIO_TX` / `_RX` | 14 / 15 | UART/DIO connector (`UART_DIO`) |
| `SUBCPU_TX` / `_RX` | 24 / 25 | ESP32-C3 SubCPU (`UART_SUBCPU`) |
| `UART2_TNS_RX` / `_TX` | 28 / 29 | CAM2 (`UART_CAM2`) |

---

## `params.h` — buses, addresses, protocol parameters

### I²C assignment

```cpp
#define I2C_BNO   Wire
#define I2C_IR    Wire
#define I2C_SW    Wire
#define I2C_US    Wire
#define I2C_RADAR Wire
#define I2C_MAIN  Wire1
```

`Wire` is the "ESP" bus (Teensy 18/19): BNO055 and everything on the
I2C-INTERCON (IR ring, SwitchBoard, radar). `Wire1` is the "TNS" bus (16/17)
with the port expanders and the main board's INA219s (`I2C_MAIN`).

A device can be moved to the other bus by changing the alias here (e.g.
`#define I2C_SW Wire1` if the SwitchBoard sits on the intercon of the TNS bus).

| Define | Value | Meaning |
|---|---|---|
| `I2C_BUS_HZ` | `400000` | shared ESP I²C bus clock for the BNO055, XM125 and SwitchBoard |
| `BNO_ADDRESS` | `0x28` | [BNO055](../sensors/bno055.md) |
| `IR_ADDRESS` | `0x0A` | [IR ring](../sensors/ir-ring.md) |
| `INA_MAIN_ADDRESS` / `INA_MOTOR_ADDRESS` / `INA_DRIB_ADDRESS` | `0x40` / `0x41` / `0x45` | [INA219](../sensors/ina219.md) battery / VMOT / VDrib |
| `EXP_MO34_ADDRESS` | `0x20` | IC7: MO3, MO4, SWITCH1/BUTTON1 |
| `EXP_MO12_ADDRESS` | `0x22` | IC9: MO1, MO2, dribbler |
| `EXP_POWER_ADDRESS` | `0x23` | IC8: enables |
| `SW_SWITCH_ADDRESS` / `SW_BUTTON_ADDRESS` | `0x26` / `0x27` | SwitchBoard IC1 / IC2, settable via jumper |

### Radar (XM125)

| Constant | Value | Meaning |
|---|---|---|
| `RADAR_NUM_SENSORS` | `4` | number of [XM125](../sensors/radar.md) modules |
| `RADAR_SENSOR_ADDRS` | `0x55`, `0x57`, `0x52`, `0x54` | I²C addresses in front, right, back, left order |
| `RADAR_WAKE_PIN` / `RADAR_INT_PIN` | `-1` | `WAKE_UP`/`MCU_INT` deliberately not wired |

**Tuned to a straight wooden wall up to 2.5 m** — these four values are the
result of calibration and the only place to readjust:

| Constant | Value | Meaning |
|---|---|---|
| `RADAR_START_MM` | `200` | lower range limit; closer is the robot itself |
| `RADAR_END_MM` | `2700` | upper range limit, 200 mm reserve above the 2500 mm target |
| `RADAR_SIGNAL_QUALITY` | `25000` | 25.0 instead of the default 15.0 — more SNR for the weak wood reflection |
| `RADAR_THRESHOLD_SENSITIVITY` | `750` | 0.75 instead of the default 0.50 — CFAR lets weak wall peaks through |
| `RADAR_MEASURE_TIMEOUT_MS` | `3000` | PROFILE5 + high signal quality takes longer than the 1000 ms default; goes into the library via `setMeasureTimeout()` |
| `RADAR_PEAKS_TO_FETCH` | `1` | how many peaks per measurement are actually fetched from the sensor. Each peak costs two register reads; only peak 0 is evaluated |
| `RADAR_REINIT_INTERVAL_MS` | `500` | minimum distance between two restart attempts for a dead sensor — reinitialisation blocks up to ~2 s |

All sensors measure **simultaneously**; there is no group size any more.
`systemlib::readRadar()` kicks off a round on all sensors and never waits for
a result, see `lib/XM125/doc/02-Distance-Detector.md`.

Used in `systemlib::setupRadarSens()`. Background and measurement method:
`lib/XM125/doc/04-Konfiguration.md`,
verification with `lib/XM125/examples/XM125_Calib_Sensitivity.cpp`
(`RADAR_SIGNAL_QUALITY`, `RADAR_THRESHOLD_SENSITIVITY`) and
`lib/XM125/examples/XM125_Calib_Crosstalk.cpp`
(do the simultaneously measuring sensors interfere with each other?);
overview of all calibration scripts in
`lib/XM125/doc/07-Kalibrierung.md`.

### Omni-drive direction signs

The movement and heading-controller signs in `lib/include/params.h` adjust
the wheel mix in `lib/Move/Move.cpp` and the PID D term without editing the
movement or controller code:

| Define | Purpose |
|---|---|
| `MOVE_FWD_SIGN` | Forward-component sign in `setOmniWheelDir()` (default `1`); set to `-1` if a forward command drives backwards. The legacy `MOVE_VY_SIGN` build flag is still accepted as an alias. |
| `MOVE_OMEGA_SIGN` | Rotation-component sign in `setOmniWheelDir()` and `setOmniWheelVek()` (default `1`); change it if heading feedback rotates away from its setpoint |
| `WHEEL_SIGN_VL`, `WHEEL_SIGN_VR`, `WHEEL_SIGN_HL`, `WHEEL_SIGN_HR` | Per-wheel direction correction; set an affected wheel to `-1` if it runs electrically in the wrong direction |
| `MOVE_WHEEL_ANGLE_OFFSET` | Shared offset added to the four wheel angles; use it to correct a persistent diagonal drift after the wheel signs are checked |
| `HEADING_PID_D_SIGN` | PID derivative-term sign (default `-1`), measured on the robot so increasing `Kd` damps rather than amplifies the turn |

The driving direction is 0° toward +Y and increases counter-clockwise. These
signs are hardware-orientation adjustments; verify any change on the robot.
The test sketch and its direction-calibration procedure are described in
[Teensy Code](../teensy-code.md#test-sketch-srctestcpp).

### Debug UART

| Constant | Value | Meaning |
|---|---|---|
| `UART_DBG` | `Serial3` | default in `params_PDS.h`; the project sets the Main V2.0 DBG-INTERCON via `-DUART_DBG=Serial1` |
| `UART_DBG_BAUD` | `1 000 000` | 1 Mbps |

### Parameter downlink (GUI → Teensy)

**Slow channel**, ~2 Hz:

| Constant | Value |
|---|---|
| `PARAM_SLOW_MAGIC` | `0xCAFEFEED` |
| `PARAM_SLOW_FLOAT_COUNT` | `50` |
| `PARAM_SLOW_BOOL_COUNT` | `50` |
| `PARAM_SLOW_PACKET_BYTES` | `258` |
| `PARAM_SLOW_TIMEOUT_MS` | `1000` |

**Fast channel**, ~100 Hz (e.g. joystick):

| Constant | Value |
|---|---|
| `PARAM_FAST_MAGIC` | `0xFA57DA7A` |
| `PARAM_FAST_FLOAT_COUNT` | `5` |
| `PARAM_FAST_PACKET_BYTES` | `28` |
| `PARAM_FAST_TIMEOUT_MS` | `150` |

`PARAM_HEADER_BYTES` = `8` (magic 4 bytes + sequence number 4 bytes), the same
for both packet types.

**Timeouts:** slow equals 2 missed cycles. Fast is deliberately more generous
than 2 cycles (150 ms instead of 20 ms), because at 100 Hz over WLAN it would
otherwise trigger constantly — **readjust at the field if needed**.

Details of the protocol: `lib/PDS/README.md`

---

## `platformio.ini` — build flags

In addition to these headers, build flags are set in the project root:

| Flag | Value | Meaning |
|---|---|---|
| `-DUSB_SERIAL` | – | USB as serial interface |
| `-O2` | – | optimisation level |
| `-DACTIVE_CHANNELS` | `200` | number of active debug channels |
| `-DUART_DBG` | `Serial1` | debug UART for PDS (DBG-INTERCON, Teensy 0/1) |

`monitor_speed = 115200`, `upload_protocol = teensy-cli`,
board `teensy40`.
