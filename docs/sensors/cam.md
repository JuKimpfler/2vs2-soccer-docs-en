# Cameras (OpenMV)

Two OpenMV cameras provide the **goal bearing** (angle to the goal in the field coordinate system). This allows the tactics to align towards the goal even when the position (radar/fusion) is currently unreliable.

- **Board:** Teensy 4.0 · **Bus:** 2× UART · **Driver:** `lib/Cam/Cam.h` in the [teensy_code repo](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/Cam/Cam.h)

## Use in the main program

- **Call:** in `readSensors()` each cycle runs `Cam1.Update(BNO_OrbitDir)` / `Cam2.Update(...)` — measured < 1 µs.
- **Tactics:** `giveCam1Angle()`/`giveCam2Angle()` deliver the goal bearing in the field frame; the tactics aligns to the goal with it when the position is unreliable.
- **Heading source:** `BNO_OrbitDir` comes from the ESP32 (see [BNO055](bno055.md)) — camera and heading are merged here.

## The two instances

| Instance | UART | Pins | Baud |
|---|---|---|---|
| `Cam1` | `UART_CAM1` = Serial2 | 7/8 | 115200 |
| `Cam2` | `UART_CAM2` = Serial7 | 28/29 | 115200 |

Init: `init(HardwareSerial&, 115200)`. The driver reads lines from the OpenMV into a buffer (`LINE_BUF` = 96 characters) and parses angle + blob size.

## Camera angle → field angle

The camera measures the goal angle **relative to the robot**. Using the IMU heading, the driver converts it into an angle **in the field coordinate system** (±180°):

```
angle_field = cam + imu    or    imu − cam   (depending on setSign())
```

The `systemlib` init contains `Cam1.setSign(false); Cam2.setSign(false)` — the sign convention must match the installed camera direction.

## Cyclic reading

In `readSensors()` the cycle calls `Cam1.Update(BNO_OrbitDir)` / `Cam2.Update(...)` — measured **< 1 µs**, i.e. unnoticeable. The driver keeps the last valid angle including a timestamp.

## API

| Function | Meaning |
|---|---|
| `give_Angle()` | goal bearing in the **field coordinate system** (±180°) |
| `give_Angle_Cam()` | raw camera angle (relative to the robot) |
| `give_BlobH()` | blob size (target size of the detection) |
| `isValid(maxAgeMs = 200)` | is the last value younger than 200 ms? |

Wrapped for the tactics as `giveCam1Angle()` / `giveCam2Angle()`.
