# Architecture

## Basic principle

The robot uses a **two-stage computer architecture**:

```
                 Sensors                      SPI (8 MHz, handshake)
   Radar (4x) ──┐
   IR ring ─────┤  Teensy 4.0  ═════════════▶  ESP32-S3 (dual core)
   Camera ──────┘  sensor fusion                pathfinding & tactics
   (UART)          EKF @ 100 Hz                 FreeRTOS tasks
                   │
                   └── motor controller, drives
```

- The **Teensy 4.0** runs a fixed 100 Hz loop and turns all raw sensor data into a smoothed position (x, y, θ) and velocity.
- The **ESP32-S3** receives this `NavPack` over SPI and computes pathfinding and tactics on top — time-critical reception and planning are split across the two cores.

## Data exchange Teensy ↔ ESP32

- The Teensy is the **SPI master**, the ESP32-S3 is the slave.
- The transfer payload is a fixed, packed C++ struct `NavPack` containing `msg_id`, system phase, position, velocity, the global coordinates of up to 3 moving objects, and a CRC16 check.
- A GPIO handshake (`TEENSY_READY` / `ESP_ACK`) makes sure the Teensy never sends blindly; a full handshake takes about 60 µs.
- Details: [Sensor Fusion & Navigation](sensorfusion.md).

## Sensor overview

| Sensor | Interface | Library |
|---|---|---|
| 4x radar (XM125) | I2C | `RadarArray` / `XM125` |
| IR ring (ball direction) | ADC | `IR` / `ADC108S102` |
| Line detection | ADC | `LineDetector` |
| Ultrasonic | I2C | `SRF08` |
| Optical flow mouse | SPI | `PMW3389` |
| IMU | I2C | `BNO055` (ESP32) |
| Camera | UART (DMA) | `Cam` |
| Voltage/current | I2C | `INA219` |
| GPIO expander | I2C | `TCA9534DW` |

## Data flow during a game

1. The Teensy collects raw sensor data (camera via UART DMA, radar cyclically via I2C).
2. The EKF smooths the position in a 10 ms loop; camera measurements are back-dated through the latency buffer.
3. Objects blocking the radar view are turned into global coordinates and packed into the `NavPack`.
4. The ESP32 updates its digital map (2.5 × 2 m) with this data and replans the path.
5. Drive commands go out via `comProtokoll` to the drives.

!!! warning "Open items"
    - Add a block diagram with pin assignments (source: PCB repos `Drachen-2vs2-Lightweight`).
    - Document the full Teensy program (currently a single tactics program in `src/`).
