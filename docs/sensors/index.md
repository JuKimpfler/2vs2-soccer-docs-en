# Sensor libraries and how they are wired up

This chapter goes through the sensor libraries one by one: **which hardware is attached, on which bus, with which pins/addresses, how `systemlib` initializes and cyclically reads it**, and which API the tactics use. The basis is exclusively the code at `HEAD` of [teensy_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code) and [esp32_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code) (`lib/include/enum.h`, `lib/include/params.h` and the individual `lib/<Name>/` folders).

<div class="grid cards" markdown>

-   :material-chip:{ .lg .middle } **[Teensy sensors](teensy.md)**

    ---

    IR ring, ADC + LineDetector, I/O expanders, buttons/start/RCJ, INA219, SRF08, cameras, flow mouse

-   :material-radar:{ .lg .middle } **[ESP32 sensors](esp32.md)**

    ---

    BNO055 (IMU/heading) and 4x XM125 radar with the wait-free `RadarArray`

-   :material-target:{ .lg .middle } **[Position fusion](fusion.md)**

    ---

    1D Kalman per axis: odometry leads, radar corrects

</div>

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
- The **SwitchBoard** (0x26/0x27) hangs on the same bus as radar and BNO — the ESP32 *can* read it (`readSwitchboard()`), but it is disabled by default (see [Switches and buttons](teensy.md#switches-buttons-startrcj-switchboard-fancybtn))
- Serial `DataSync` link to the Teensy (see [Architecture](../architecture.md))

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


## SensorGuard budgets
See [Architecture](../architecture.md#sensorguard-time-budgets-instead-of-blockades) for the mechanism. Budgets per sensor (µs):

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

