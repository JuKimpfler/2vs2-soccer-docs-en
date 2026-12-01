# Sensors — overview

Each sensor has its own page: hardware, bus/pins, how `systemlib` initialises and reads it cyclically, its API and the pitfalls. The basis is exclusively the code at `HEAD` of [teensy_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code) and [esp32_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code).

<div class="grid cards" markdown>

-   :material-soccer:{ .lg .middle } **[IR ring](ir-ring.md)**

    ---

    16 IR receivers + 8 TSSP: ball angle and distance, LUT conversion, `giveHasBall`

-   :material-chip:{ .lg .middle } **[ADC108S102](adc.md)**

    ---

    7 SPI ADCs: 6 line ADCs + motor ADC (currents/speeds), pipelining

-   :material-radar:{ .lg .middle } **[LineDetector](line-detector.md)**

    ---

    48 line sensors: adaptive thresholds, escape direction, STUCK detection

-   :material-memory:{ .lg .middle } **[I/O expander (TCA9534)](io-expander.md)**

    ---

    5 instances: motor enable/dir, power rails, SwitchBoard switches

-   :material-toggle-switch:{ .lg .middle } **[Switches & buttons](buttons.md)**

    ---

    SwitchBoard IC1/IC2, fancyBTN (double click/long press), start/RCJ, kill

-   :material-battery:{ .lg .middle } **[INA219](ina219.md)**

    ---

    Battery and motor current/voltage; energy in Wh

-   :material-sonar:{ .lg .middle } **[SRF08](srf08.md)**

    ---

    Ultrasonic, non-blocking + median/EMA filter (currently disabled)

-   :material-camera:{ .lg .middle } **[Cameras (OpenMV)](cam.md)**

    ---

    Cam1/Cam2 over UART: goal bearing in field coordinates

-   :material-mouse:{ .lg .middle } **[PMW3389 flow mouse](pmw3389.md)**

    ---

    SPI mouse on 74HC138 decoder port 6 (not included in systemlib)

-   :material-compass:{ .lg .middle } **[BNO055](bno055.md)**

    ---

    IMU/heading on the ESP32, IMU mode, orbit direction

-   :material-radar:{ .lg .middle } **[Radar (XM125)](radar.md)**

    ---

    4× board distance, RadarArray, XM125 register machine, counts≠mm

-   :material-target:{ .lg .middle } **[Position fusion](fusion.md)**

    ---

    1D Kalman per axis: odometry leads, radar corrects

-   :material-shield-check:{ .lg .middle } **[SensorGuard](sensorguard.md)**

    ---

    Time budgets, shutdown after 3 failed cycles, retry with backoff

</div>

## Buses and pins at a glance (Teensy 4.0)

Pins and bus mapping come from `lib/include/enum.h` resp. `lib/include/params.h` in the teensy_code repo.

### I2C

| Bus | Pins | Clock | Attached |
|---|---|---|---|
| `Wire` ("ESP bus") | Teensy 18/19 (jumper JP1/JP2) | – | **I2C-INTERCON**: the ESP32 sits here as master and reads its own sensor bus |
| `Wire1` ("TNS bus") | SCL 16 / SDA 17 | `Wire1.setClock(1000000)` = **1 MHz** | IR ring (`I2C_IR`), SwitchBoard (`I2C_SW`), main expander + INA219 (`I2C_MAIN`) |

### SPI

| Signal | Pin |
|---|---|
| MOSI / MISO / SCK | 11 / 12 / 13 |
| `SPI_TNS_CS` (bottom) | 10 |
| `ADC108S102_Motor_CS` (motor ADC IC10) | 30 |
| 74HC138 decoder `SPI2_DEC_A/B/C` | 31 / 32 / 33 |

Decoder addresses 0–5 enable line ADCs 1–6, address 6 the flow mouse, address 7 selects nothing.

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
| `Serial1` (`UART_DBG`) | 0/1 | debug INTERCON |
| `Serial2` (`UART_CAM1`) | 7/8 | camera 1 (OpenMV) |
| `Serial3` (`UART_DIO`) | 14/15 | DIO board |
| `Serial6` (`UART_SUBCPU`) | 24/25 | sub-CPU |
| `Serial7` (`UART_CAM2`) | 28/29 | camera 2 (OpenMV) |

## Buses and addresses (ESP32-S3)

- `Wire` (`I2C_BNO`, with `I2C_BUS_HZ 1000000` = 1 MHz — the BNO055 datasheet actually recommends 400 kHz, see `Zykluszeit_Analyse.md` in the repo): **BNO055** (0x28) and the four **XM125** radar sensors (0x52–0x55)
- The **SwitchBoard** (0x26/0x27) hangs on the same bus as radar and BNO — the ESP32 *can* read it (`readSwitchboard()`), but has it disabled by default (see [Switches & buttons](buttons.md))
- Serial `DataSync` link to the Teensy (see [Architecture](../architecture.md))

### All I2C addresses

| Device | Address | Bus | Board |
|---|---|---|---|
| IR ring | 0x0A | Wire1 | Teensy |
| INA219 battery ("main") | 0x40, shunt 25 A / 5 mΩ | Wire1 | Teensy |
| INA219 motor (VMOT) | 0x41, shunt 20 A / 5 mΩ | Wire1 | Teensy |
| INA219 dribbler | 0x45 (**not yet read**) | Wire1 | Teensy |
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
