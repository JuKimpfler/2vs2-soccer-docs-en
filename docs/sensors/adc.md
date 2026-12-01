# ADC108S102

The ADC108S102 is an **8-channel SPI ADC** (10 bit, 0–3300 mV). The Teensy board carries **seven instances**: six line ADCs behind the 74HC138 decoder and one motor ADC (IC10) directly on its CS pin.

- **Board:** Teensy 4.0 · **Bus:** SPI (MOSI 11 / MISO 12 / SCK 13)
- **Driver:** `lib/ADC108S102/ADC108S102.h` in the [teensy_code repo](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/ADC108S102/ADC108S102.h)

## Use in the main program

- **Motor ADC (IC10):** read in `updateMotors()` **every cycle**; `scaleMotorRpm()`/`scaleMotorCur()` fill `MoData*.Speed_real` and `MoData*.Current` — the **measured** wheel values.
- **Line ADCs:** read in `updateLine()` in burst mode (`SYS_LINE_ADC_BURST = 1`) and fill `line_array[48]` for the [LineDetector](line-detector.md).
- **Forwarding:** `Motor_SpeedVL/VR/HL/HR` go to the ESP32 via the `DataSync` and are the odometry input of the [position fusion](fusion.md); the currents serve motor monitoring.

## Two wiring variants (constructors)

| Variant | Parameters | Usage |
|---|---|---|
| **simple** | a single CS pin | motor ADC IC10 on pin 30 (`ADC108S102_Motor_CS`) |
| **with decoder** | 3 decoder pins + port | 6 line ADCs on the **74HC138** (decoder pins 31/32/33) |

Decoder addresses 0–5 enable line ADCs 1–6, address 6 the flow mouse (PMW3389, see [PMW3389](pmw3389.md)), address 7 selects nothing.

## Pipelining — the main pitfall

!!! danger "Result frame ≠ command frame"
    The ADC is **pipelined**: the result of frame *k* belongs to the channel commanded in frame *k−1* (`comandlist` 2048…16384). A single access "read channel 3" therefore does not directly return channel 3.

`readBurst()` solves this cleanly: it reads channels 0–7 in **fixed order** (8 frames) and stores the voltages as `raw_mV[k]` (0–3300 mV). Single accesses in channel order only match the mapping "by luck" — the code comment in `updateMotors()` warns explicitly about this.

| Build flag | Default | Meaning |
|---|---|---|
| `SYS_LINE_ADC_BURST` | 1 | Line ADCs are read in burst mode |
| `SYS_MOTOR_ADC_INORDER` | 0 | Motor ADC uses single accesses; switching to burst **only after verification** (CheckSystems, stage 12 = `'m'`) |

## Motor ADC (IC10): channels and scaling

Channels 0–7 measure current (`*_CUR`) and speed (`*_RPM`) at the four Maxon ESCON controllers, two channels per wheel (AO1/AO2; AO1 = current, AO2 = speed — to be verified with CheckSystems `'m'`):

| Channel | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|---|
| Meaning | VR_CUR | VR_RPM | HR_CUR | HR_RPM | HL_CUR | HL_RPM | VL_CUR | VL_RPM |

- `scaleMotorRpm()` / `scaleMotorCur()` (static) convert mV into speed and current
- **Wiring:** MO1 = VR, MO2 = HR, MO3 = HL, MO4 = VL (confirmed 30.10.26)

In `updateMotors()` the values land in `MoData*.Speed_real` and `MoData*.Current` — these are the **measured** wheel speeds that the Teensy sends to the ESP32 via the `DataSync` (`Motor_SpeedVL/VR/HL/HR`), where they feed the [position fusion](fusion.md). In addition, `updateMotors()` records a timestamp (`motorSampleUs = micros()`) intended for the latency compensation of the fusion.

## API (excerpt)

| Function | Purpose |
|---|---|
| `read(channel, …)` | Single access to one channel |
| `readBurst(adc[8])` | all 8 channels in fixed order (pipelining-correct) |
| `scaleMotorRpm(mV)` / `scaleMotorCur(mV)` | static conversion mV → speed/current |
