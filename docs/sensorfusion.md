# Sensor Fusion & Navigation

Source: planning repo [koalas/2vs2_soccer/lwl-2v2](https://git.markdorf-robotics.de/koalas/2vs2_soccer/lwl-2v2) ("Allgemein")

Goal: localize the robot at up to **2 m/s** inside a **2.5 × 2 m** field to within **3–4 cm** — while up to 3 moving objects (ball, opponents) disturb the sensors.

The system works in two phases: a **particle filter** globally finds the position at startup, then an **Extended Kalman Filter (EKF)** takes over for smooth tracking.

## Phase 1: Startup & global localization (particle filter)

- At power-up the Teensy spreads N = 500–1000 particles $p_i = [x, y, \theta]$ uniformly through the space (θ is known from the sensor).
- **Prediction:** each particle gets slight artificial noise when the robot moves, to widen the search space.
- **Camera update:** for each particle the expected angle to the landmarks is computed; the closer it is to the measured angle (±10°), the higher the weight (Gaussian bell).
- **Radar update:** each particle simulates the 4 radar beams against the known walls. False measurements caused by moving objects are averaged out statistically across the particle mass.
- **Resampling:** low-weight particles die off; successful ones are duplicated.

### Switching logic to phase 2

The Teensy monitors the variance $\sigma^2_x, \sigma^2_y$ of the particle cloud. Once it stays **below 0.02 for 5 consecutive cycles (50 ms)** (cloud radius ≈ 2 cm), the position is considered found:

1. Compute the mean $[\bar{x}, \bar{y}, \bar{\theta}]$ of the cloud
2. Initialize the EKF state/covariance matrices with it
3. Permanently disable the particle filter

## Phase 2: Tracking with the EKF (100 Hz)

Fixed 10 ms cadence (IntervalTimer interrupt), compute time < 0.2 ms.

### 1. Sensor data injection (asynchronous)

- **Camera** (UART, ~70 FPS): reception via background DMA, every packet gets a precise hardware timestamp (`micros()`).
- **Radar** (I2C, 50–100 Hz): the 4 sensors are triggered cyclically over the fast I2C bus.

### 2. EKF prediction

Constant-acceleration model (inertia), e.g.:

$$x_k = x_{k-1} + v_{x,k-1} \cdot \Delta t + \tfrac{1}{2} a_{x,k-1} \cdot \Delta t^2$$

with $\Delta t = 0.01$ s. The covariance P grows — uncertainty rises without measurements.

### 3. Radar gating (dynamic object filtering)

Before the radar update, the Teensy filters out the 3 moving objects:

1. From the prediction, compute the expected wall distance $d_{wall}$ for each radar beam
2. Compute $\Delta d = |d_{meas} - d_{wall}|$
3. Decision:
   - $\Delta d \le 5$ cm → the beam hit the wall, release the measurement for the EKF update
   - $\Delta d > 5$ cm → a moving object blocks the beam; lock the measurement out of the ego-localization, compute the object's global coordinates $(Obj_x, Obj_y)$ and provide them to the ESP32

### 4. EKF update & camera latency compensation

Camera image processing takes 14–25 ms — at 2 m/s an error of up to 5 cm:

- **Latency buffer:** the EKF states of the last 10 cycles (100 ms) are kept in a ring buffer in RAM.
- **Time travel:** when a camera value arrives, the update is applied retrospectively to the matching old state. The high measurement noise ($R_{cam} = 10.0$) strongly damps the inaccurate ±10° angle.
- The following cycles are then quickly re-integrated with the stored radar data (< 0.1 ms) up to the present.
- **Innovation gating:** physically impossible jumps (e.g. reflections) are rejected via the Mahalanobis distance; the system then keeps running on the motion model alone.

**Result:** a smooth, jump-free trajectory — the motors never stutter, and a brief camera outage is bridged with radar + the inertial model.

## Phase 3: SPI data transfer (Teensy → ESP32-S3)

The position packet is transferred every 10 ms with a hardware handshake. Teensy = master, ESP32 = slave.

### Data protocol

```cpp
struct __attribute__((packed)) NavPack {
    uint32_t msg_id;        // running ID (packet loss detection)
    uint8_t system_phase;   // 1 = particle filter (searching), 2 = EKF (stable)
    float robot_x;          // filtered X position (m)
    float robot_y;          // filtered Y position (m)
    float robot_theta;      // absolute Z angle (rad)
    float speed_x;          // velocity X (m/s)
    float speed_y;          // velocity Y (m/s)
    // global coordinates of the moving objects (0.0 = not detected)
    float obj1_x, obj1_y;
    float obj2_x, obj2_y;
    float obj3_x, obj3_y;
    uint16_t checksum;      // CRC16
};
```

### Handshake (approx. 60 µs)

1. Teensy sets `PIN_TEENSY_READY = HIGH`
2. The ESP32 detects this via a GPIO interrupt, prepares its SPI buffer and answers with `PIN_ESP_ACK = HIGH`
3. The Teensy clocks the `NavPack` over the lines at 8 MHz SPI
4. Both pins return to LOW

## Phase 4: ESP32-S3 — multithreading & pathfinding

Split across the two FreeRTOS cores:

```
┌──────────────────────────────────────────────┐
│   CORE 0: communication & safety task        │
│  • SPI handshake in the hardware interrupt   │
│  • Read NavPack, verify checksum             │
│  • Crash protection: object < 10 cm → stop   │
│  • Write valid data into a mutex-protected   │
│    buffer                                    │
└──────────────────────┬───────────────────────┘
                       │ Mutex
┌──────────────────────▼───────────────────────┐
│   CORE 1: dynamic pathfinding task           │
│  • Lock mutex < 1 µs, copy the data          │
│  • Update digital map (2.5 × 2 m) including  │
│    the 3 moving objects                      │
│  • Compute the optimal path                  │
│  • Generate drive commands for the motors    │
└──────────────────────────────────────────────┘
```

## Why this is robust

1. **Determinism:** in phase 2 the fusion loop uses only ~2 % of the Teensy's compute.
2. **Control smoothness:** EKF + high camera measurement noise + innovation gating produce a smooth, differentiable position.
3. **Resilience:** if a camera fails or is blocked, the system navigates for several seconds on radar + inertial model alone without losing accuracy.
