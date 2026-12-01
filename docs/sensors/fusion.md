# Position fusion on the ESP32

The Teensy only knows **where it wants to go** (tactics) — where it stands on the field is computed by the **ESP32**: from the four XM125 radar distances and the wheel odometry, combined in a **1D Kalman filter per axis**. The result (X/Y in cm) goes back to the Teensy via the `DataSync`.

- Location in code: `systemlib.cpp` on the ESP32 (`calculatePosition`), parameters `FUS_*` in `params.h`
- Sources: [lib/XM125](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code/-/tree/HEAD/lib/XM125) / [lib/RadarArray](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code/-/tree/HEAD/lib/RadarArray), motor currents from the Teensy via the `DataSync`

## Flow in `readSensors()`

```
datasync.update()            evaluate the DataSync packet from the Teensy (incl. BNO_Calib flag)
   ↓
readBNO()                    read heading → BNO_OrbitDir (see BNO055)
   ↓
readSwitchboard()            (default off, SYS_EN_SWITCHBOARD = 0)
   ↓
Radar.update()/RadarData     distances of the 4 XM125
   ↓
Motor_Speed*                 Speed_real — MEASURED via ADC (not a setpoint!)
   ↓
calculateFieldVelocityFromMotorRpm()
   wheel matrix + heading midpoint → vx, vy
   ODO_SCALE_X / ODO_SCALE_Y = 0.860 (scaling to the measured track)
   ↓
calculatePosition(millis(), vx, vy, use_radar=true, use_odometry=true)
```

Important: `Motor_Speed*` is a **measurement** (ADC, `motorSampleUs` is set by the Teensy in `updateMotors`), not a setpoint — otherwise a non-turning wheel would let the position drift.

## 1D Kalman per axis

X and Y are filtered **independently** — there is no 2D covariance matrix. Per axis: odometry **leads** (prediction), radar **corrects** (update).

### Process noise Q

```
Q = FUS_Q_BASE + (FUS_Q_SPEED · |v|)² + (FUS_Q_ROT · |omega|)²
```

A fast or rotating robot loses trust in the prediction faster → the radar gets more weight.

### Measurement noise R

```
R = (FUS_SIGMA_RADAR_CM / certainty)² · tiltFactor
```

- `certainty` = 1 / (1 + 0.3 · max(σx, σy)) — the more uncertain the position, the less the radar counts.
- **Tilt factor:** if the robot stands at an angle to the axis (worst case `FUS_MAX_TILT_DEG` = 25°), the radar of that axis is weighted up to **×2.7** blurrier.

### Measurements: `radarAxisMeasurements`

0–2 radar measurements per axis:

- **Pair check:** two sensors of the same axis (Vo+Hi resp. Re+Li) must add up to the field width/length, otherwise one measurement is discarded.
- **Blind zone:** sensors within `POS_BLIND_CM` of the board deliver nothing.
- **Goal correction:** if a radar measures the goal (instead of the board), it is corrected by `goalOffset`; `AtGoal` is set when the offset is > 0.5 cm.

### Innovation gate and re-acquisition

- **Gate:** measurements deviating more than `FUS_GATE_SIGMA` = **3σ** from the prediction are discarded.
- **Loss/re-acquisition:** after 300 ms without radar (obstacle mode 1500 ms) the filter searches again; the tolerance is `FUS_REACQ_TOL_CM` = 4 cm. A jump of more than `MAX_JUMP_CM` = **20 cm** is damped with certainty × 0.2.

### Latency and history

- Position history: `FUS_HIST_N` = **128** entries.
- **Radar latency:** `FUS_RADAR_LATENCY_MS` = 30 ms — the measurement is back-dated over `histShift` to the time of the signal.
- **Motor latency:** `FUS_MOTOR_LAG_MS` = 20 ms + measurement age. Note: `motorSampleUs` is **not set on the ESP** (only on the Teensy in `updateMotors`) — the latency compensation of the odometry is therefore currently **inactive**. This is a documented state, not a bug in the filter.
- **Deadband:** `FUS_V_DEADBAND` = 2 — below 2 cm/s the odometry is treated as 0.

## Validity and start values

| Constant | Value | Meaning |
|---|---|---|
| `FUS_VALID_SIGMA` | 5 | position valid when σ < 5 cm |
| `FUS_LOST_SIGMA` | 40 | position invalid (`= −1`) when σ > 40 cm |
| Start position | 90 / 120 | X/Y in cm at calibration start |
| `certainty` | 1/(1+0.3·σmax) | weighting of the radar update |

Additionally: when the BNO is implausible, the **BNO bit** is set in the sensor mask and the position is continued "blind" (odometry only).

## Tuning aids

- `latEstX` / `latEstY`: EMA (α = 0.05, only at v > 30) as an estimator of the system latency — pure diagnostics, maintained at the end of `calculatePosition`.
- All parameters are named `FUS_*` and are bundled in `params.h` of the esp32_code repo.

## Further reading

- Where the radar distances come from: [Radar (XM125)](radar.md)
- Where the heading comes from: [BNO055](bno055.md)
- How the position reaches the Teensy: [Architecture](../architecture.md) and [ESP32 code](../esp32-code.md)
