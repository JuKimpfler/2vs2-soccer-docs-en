# Teensy Tactics in Detail

This chapter describes the actual game program of the Teensy: `src/claudeTactic_Standard_NoDribbler.cpp` (875 lines). It builds directly on the [Teensy Code](teensy-code.md) chapter and explains how the systemlib building blocks (sensors, movement API, heading controller) are assembled into a soccer behavior.

---

## 1. File structure

The file is organized into clearly separated sections:

| Section | Content |
|---|---|
| Header comment | RCJ rules that shape the code (field size, out rules, kick strength) |
| `namespace cfg` | All tunable parameters in one place |
| Helper functions | Angle normalization, clamping |
| `struct World` | Everything the robot knows about the world |
| `worldUpdate()` | Updates the world from sensor data |
| Kicker / dribbler | Ball handling |
| Drive layer | Soft guard, path driving |
| Line guard | Hard field boundary via 48 sensors |
| Ball approach | approach, orbit |
| `attack()` | Goal shot logic |
| `search()` | Ball loss behavior |
| `setup()` / `loop()` | State machine |

---

## 2. Rule set in the header

The file header records the game rules that are directly implemented:

- **Field:** 182 × 243 cm, field line 12 cm from the wall.
- **Out of bounds:** touching the wall or being fully inside the penalty area → 1 minute off the field.
- **Goal:** 60 cm wide.
- **Capture zone:** max. 1.5 cm ball distance while holding.
- **Backspin** is allowed.
- **Kick strength check** (Appendix A): `KICK_PULSE_MS` must be set and verifiable.

These rules flow into the `cfg` parameters: the field rectangle into `clampToSafe()`, the goal into `attack()`, the capture zone into the orbit parameters.

---

## 3. The `cfg` namespace

All tuning values live in `namespace cfg` — before a game exactly this list is walked through (checklist in the header):

| Parameter | Meaning | Default |
|---|---|---|
| `IR_ANGLE_SIGN` | Rotation direction of the IR ring (±1) | −1 |
| `IR_DIST_TO_CM` | Conversion IR raw distance → cm | 0.1 (mm→cm) |
| `LINE_SENSOR_SIGN` | Rotation direction of the 48 line sensors | −1 (clockwise) |
| `LINE_SENSOR_OFFSET_DEG` | Angle offset of the sensor ring | 0 |
| `HAS_BALL_DIST_CM` / `HAS_BALL_ANGLE_DEG` | Threshold "ball held" | 5 cm / ±40° |
| `KICK_PULSE_MS` | Kick pulse length (rule check!) | 30 |
| `DRIBBLER_SPEED` | Dribbler speed | 0 (no dribbler) |
| `TACTIC_DEBUG` | Debug output over serial | 0 |

Further down, each behavior stage defines its own constants directly above the function that uses them (e.g. `ORBIT_RADIUS`, `PATH_BALL_ENTER_CM`, `APPROACH_MAX_DEG`). This keeps dependencies local.

---

## 4. The world model: `struct World`

```cpp
struct World {
  float px, py;          // position on the field (cm)
  bool  posOk;           // position plausible?
  float heading;         // heading from ESP32 (BNO055), degrees
  bool  ballSeen, ballKnown;
  float ballRel;         // ball angle relative to the robot
  float ballField;       // ball angle on the field
  float ballDist;        // ball distance (cm)
  uint32_t ballSeenMs;   // last ball contact
  float bx, by;          // ball position on the field (smoothed)
  bool  hasBall;         // debounced
  ...
};
```

Key points of `worldUpdate()`:

- **dt clamp:** the time step is clamped to 0.0002–0.05 s, so delays (e.g. the `delay(5)` in `readSensors()`) do not shift the behavior.
- **Ball visibility via raw distance:** the ball is only "seen" when the **unprocessed** IR distance is below `IR_RAW_MIN` (25). A stale/noisy value does not count as seen.
- **Ball on the field:** from own position, heading and relative angle, `bx/by` is computed and clamped to the field (−2 cm margin).
- **Smoothing:** `bx/by` runs through a low-pass with τ = 0.05 s. This damps IR ring jitter without adding latency to tracking.
- **hasBall debounce:** holding is accepted after 30 ms and released again only after 150 ms of loss (hysteresis; optional via light barrier `USE_LIGHT_BARRIER`).

---

## 5. Kicker and dribbler

### Kicker

```cpp
void kick()          // pulse KICK_PULSE_MS via digitalWrite KICKER_PORT
void kickerUpdate()  // runs in EVERY loop cycle
```

- The kicker is a pulsed output pin: `kick()` sets the signal for `KICK_PULSE_MS` (30 ms), afterwards `kickerUpdate()` reliably resets it — **even if the ball left earlier**. This "stop in every cycle" logic is the safety mechanism that prevents a permanent signal on the kicker.
- After a shot a cooldown of 1200 ms applies, during which no second shot happens.

### Dribbler

`setDribbler()` writes the speed via `MotorDR_ID`. In this variant `TACTIC_USE_DRIBBLER = 0` (hence the file name "NoDribbler"); it can be enabled via `cfg.DRIBBLER_SPEED`.

---

## 6. Soft field boundary (position based)

This layer prevents going out of bounds **before** the robot touches the line — it uses the position computed by the ESP32.

### 6.1 Boundaries

- `X_MIN/X_MAX/Y_MIN/Y_MAX` = field line + 10 cm safety margin.
- Penalty area keep-out: `PEN_KEEPOUT = 12` cm in front of the own penalty area; entering the opponent penalty area is completely forbidden (`PEN_ENTER_OPP_CM = 0`).

### 6.2 `guardAxis`

For one axis with distance `d` to the limit:

- `d ≤ 0` (already beyond): active push-back with `GUARD_PUSH_MIN..MAX` (10–45 % speed).
- otherwise: extra speed against the boundary, limited to `d × GUARD_KV` (= 4). The closer, the harder the guard brakes.

### 6.3 `fieldGuard` and `nearestLine`

`fieldGuard()` applies `guardAxis` to vx and vy and adds the penalty-area keep-out logic. `nearestLine()` computes distance **and inward direction** of the nearest field line (including penalty lines) — this vector serves as a cross-check for the hard line guard.

---

## 7. Hard field boundary (line sensors)

`lineGuardUpdate()` is the second line of defense: if the robot touches the line anyway (wrong position, slipping, pushed), it reacts within one cycle — the position computation is too slow for that.

### 7.1 Algorithm

1. **48 sensors** on a 7.5° grid from `sys.line_bool_array`. Sensor `i` sits at `i × 7.5° + LINE_SENSOR_OFFSET_DEG`, sign `LINE_SENSOR_SIGN = −1`.
2. **Stuck detection:** a sensor that reports white permanently for more than 3000 ms is ignored (defective/dirty sensor).
3. **Vector sum:** all `n ≥ LINE_MIN_SENSORS` (1) white sensors are summed as unit vectors. The sum is unambiguous when its magnitude > 0.2 × n.
4. **120° locking (`lineToDir`):** the critical case is "robot stands on the line, sensors see it on both sides":
   - if the new direction differs by **≤ 120°** → it is a *different* line → the escape angle is softly interpolated (0.2 × difference).
   - if it differs by **> 120°** → it is the *same* line from the other side → keep the old angle (otherwise the robot would oscillate over the line).
5. **Active window:** after the last white, the guard stays active for `LINE_CLEAR_MS` (180 ms) — even when the sensors already lost the white.
6. **Exception:** `atOppPenaltyLine()` allows the robot to stand near the opponent penalty line (an escape reflex there would be counterproductive).
7. **Position cross-check:** `lineGuardDrive()` compares the escape angle with `nearestLine()`. If the measured line is closer than 25 cm and contradicts the escape angle by more than 90°, the robot drives **inward** instead of along the sensor escape angle (the sensor was wrong).
8. The escape runs as `drive(escape, 50, no guard)` — **without** fieldGuard, so the guard cannot block itself.

---

## 8. Drive layer

### 8.1 Path mode vs. direct drive — critical note

```cpp
void leavePathMode() {  // MUST be called before any direct drive
  sys.resetPathPlan();
}
```

`readSensors()` internally calls `updateArray()`. While a path is planned, `updateArray()` writes motor commands every cycle — direct `setOmniWheelDir` calls would be overwritten immediately. Hence the convention in the code: **before any direct drive, call `leavePathMode()` first**.

### 8.2 Direct drive: `drive(dirDeg, speed, guard)`

- Remembers `lastDriveDir`, optionally applies `fieldGuard` and calls `sys.setOmniWheelDir(dir, v, headingController × 100)`. The heading controller (ADRC or PID, see [Teensy Code](teensy-code.md)) holds the facing direction while the robot drives.

### 8.3 Path driving: `pathTo(x, y, avoidBall)`

1. **Clamp:** the target is first pulled into the allowed area with `clampToSafe`.
2. **"Passing" mode:** if the ball is in the way (enter < `PATH_BALL_ENTER_CM` = 32 cm, leave > 40 cm), it does not replan but drives **around the ball**: avoidance angle `asin`-based with clearance `ROBOT_R + 9` cm, +10° safety margin.
3. **Target hysteresis:** arrived at `PATH_TARGET_HYST_CM` = 6, held 250 ms — prevents jitter at the target point.
4. **3-stage speed:** > 60 cm (+6 hysteresis) → FAST 70; otherwise MID 50; < 25 cm (−4) → SLOW 35. The hystereses prevent constant switching.
5. **Obstacles:** `sys.setPathObstacles(...)` with the ball (or −1 = none) — the rest runs through `moveToPointAvoid` with SPattern_Constant (see [Bewegungsfunktionen.md](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/systemlib/Bewegungsfunktionen.md), German).

### 8.4 `aimHeading` rate limit

The target heading (e.g. when aiming for a shot) is rate-limited onto `aimHeading` — the robot does not snap around but swings controlled. `stopDrive()` / `haltAll()` end the drive.

---

## 9. Ball approach

### 9.1 Approach angle: `chooseApproachHeading(pref)`

The base direction `pref` (mostly toward field center/goal) is varied in ±15° steps up to `APPROACH_MAX_DEG` (45° without dribbler). The first angle is chosen for which the robot is still `inSafeZone` at two checkpoints behind the ball — at `CAPTURE_DIST_CM` (11.6 cm) and `STAGE_DIST_CM` (22 cm). This prevents the robot from driving itself into the wall or the keep-out zone while approaching.

### 9.2 Getting the ball: `goForBall`

- **ballNear hysteresis:** near from 38 cm, far again only at 50 cm.
- **Far + position ok:** `pathTo()` to a point **behind** the ball (`STAGE_DIST_CM` away, ball marked as obstacle).
- **Near → orbit control:**

```text
e      = ballField − theta            // angle error
side   = locked once |e| ≥ 120° (toward field center)
radial = (ORBIT_RADIUS 24 − d) × 4,   clamp ±50
offset = min(|e| × ORBIT_GAIN 2.5, 90 + radial)
dir    = ballField + side × offset
```

  The robot spirals around the ball onto the point behind it. The side locking at |e| ≥ 120° prevents the orbit direction from flipping at the boundary.
- **Speed:** in the capture cone (±`CAPTURE_CONE` = 25°) → `SPEED_CAPTURE` 40; otherwise 45 near / 60 further away.

---

## 10. Attacking: `attack()`

- **Without position** (posOk = false): blindly drive straight along the last ball angle, shoot after `BLIND_KICK_MS` (600 ms). Better one attempt than freezing.
- **With position:** aim and shoot.
  - `shotOnGoal(halfWidth)` checks whether the shot along the heading hits the goal: `xHit` is computed, needs certainty ≥ 0.3 and `dirY(heading)` (toward the opponent half).
  - `aimHeading` is limited to ±`AIM_MAX_DEG` (40°); `BALL_KEEP_GAIN` (1.2) corrects sideways onto the ball.
  - **Shot condition:** aligned (±`KICK_HEADING_TOL_DEG` = 8°) **and** distance to goal < `KICK_RANGE_CM` (110) — or held > `ATTACK_TIMEOUT_MS` (3000 ms) and `shotOnGoal(+25)` (emergency shot, so the robot does not "hold" forever).

---

## 11. Ball search: `search()`

- With position: `pathTo(HOME_X = GOAL_X, HOME_Y = 90)` — back to the home position in front of the own goal, where the IR field works best.
- Without position: stop (driving around blindly makes it worse).

---

## 12. The state machine in `loop()`

```text
1. STOP    – !giveStart: everything off
2. LINE    – lineGuardUpdate(): line touched → escape drive (highest priority
             after start, because out-of-bounds is the most expensive offense)
3. TOR     – hasBall → attack()
4. BALL    – ballKnown → goForBall (preferred direction goal ±35°)
5. SEARCH  – otherwise search()
```

Each stage decides itself whether it is responsible; the first "responsible" stage drives. This ordering makes the behavior deterministic: safety (line) beats ball possession, ball possession beats ball chasing, otherwise search.

---

## 13. Debug output

With `cfg.TACTIC_DEBUG = 1` the program prints position, ball values, state and guard status over the debug serial (also to PDS, channels from 140). This is the standard way to trace behavior questions on the field (see the PDS section in the [Teensy Code](teensy-code.md) chapter).

---

## 14. Related systemlib resources

- Movement API and A*: [Bewegungsfunktionen.md](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/systemlib/Bewegungsfunktionen.md) (German)
- Systemlib interface and implementation: [systemlib.h](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/systemlib/systemlib.h) and [systemlib.cpp](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/systemlib/systemlib.cpp)
