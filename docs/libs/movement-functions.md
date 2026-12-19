# Movement functions (`Move`)

> This page mirrors `lib/Move/Bewegungsfunktionen.md` from the teensy_code repo (branch `master`).

Documentation of all functions with which the robot drives to points, along
routes and around obstacles. All functions are part of the `Move` class
(lib/Move) and are called **cyclically** (every program pass).

**Contents**

1. [Overview](#1-overview)
2. [Coordinates, units, prerequisites](#2-coordinates-units-prerequisites)
3. [Basic functions (existing)](#3-basic-functions-existing)
4. [`moveToPoint` with speed pattern](#4-movetopoint-with-speed-pattern)
5. [Speed patterns](#5-speed-patterns)
6. [Point array (routes)](#6-point-array-routes)
7. [Path planning (`movePath`)](#7-path-planning-movepath)
8. [Parameters in `params.h`](#8-parameters-in-paramsh)
9. [Examples](#9-examples)
10. [Troubleshooting](#10-troubleshooting)
11. [Status and limits](#11-status-and-limits)

---

## 1. Overview

The functions build on each other. Each higher layer uses the one below:

```
movePath()              path planning: A* around ball and partner
        │  generates waypoints
        ▼
Point array             setPointArray / startArray / updateArray ...
        │  drives point by point, switches on
        ▼
moveToPoint()           one target, speed pattern, target circle, angle
        │
        ▼
setOmniWheelDir()       direction + speed + rotation → 4 motors
```

| Layer | When to use |
|---|---|
| `moveToPoint` | One target, clear path |
| Point array | Fixed route of several points (corner run, formation, patrol) |
| `movePath` | One target, but ball or partner may be in the way |

The position comes from `calculatePosition()` (odometry + radar, see the calibration checklist).

---

## 2. Coordinates, units, prerequisites

| Quantity | Unit / meaning |
|---|---|
| Position X, Y | cm, field coordinates. X = short axis (0 … `POS_FIELD_X_CM`), Y = long axis (0 … `POS_FIELD_Y_CM`) |
| Speed | percent, 0 … 100 |
| Heading setpoint | degrees, `int16_t`, target heading of the robot (same system as the BNO, ±180°) |
| Driving direction | degrees, 0° = towards +Y, positive angles turn counter-clockwise (+X equals −90°) |
| `setHeading()` | **radians!** The functions below convert `heading setpoint · DEG_TO_RAD` themselves |

**Prerequisites that must always be met**

- `readSensors()` runs every cycle (provides `Position`).
- `updateHeadingController()` runs every cycle (heading controller), as before.
- `Position.X` or `Position.Y` = **−1** means "position lost". All movement functions then stop and only keep controlling the angle.

---

## 3. Basic functions (existing)

These functions already existed; the new ones build on them.

| Function | Purpose |
|---|---|
| `setOmniWheelDir(direction°, Speed%, omega)` | Drives in a **field direction** (the robot's current heading is converted back), `omega` = rotation share from the heading controller |
| `setOmniWheelVek(vx, vy, omega)` | As above, but with a velocity vector in the robot frame |
| `moveDir(direction, Speed, heading setpoint)` | Drives in a direction; closer than 20 cm to the wall the speed is limited to 5 % |
| `moveToPoint(X, Y, Speed, heading setpoint)` | Old 4-argument variant: speed decreases linearly with distance (full speed from 40 cm), stop below 5 cm |
| `setHeading(rad)`, `giveHeadingController()` | set the target angle, read the controller output |

`setOmniWheelDir()` uses 0° for forward (+Y), with positive angles
counter-clockwise. The forward and rotation signs are configurable with
`MOVE_FWD_SIGN` and `MOVE_OMEGA_SIGN`; per-wheel signs and a shared wheel-angle
offset are also available in `params.h`; see
[Omni-drive direction signs](parameters.md#omni-drive-direction-signs).

---

## 4. `moveToPoint` with speed pattern

```cpp
void moveToPoint(uint16_t X, uint16_t Y,
                 uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed,
                 int16_t Andrehwinkel, bool Slow = false);
```

Drives to the point (X, Y) while turning to the `Andrehwinkel` (heading
setpoint). **Call every cycle.**

| Parameter | Meaning |
|---|---|
| `X`, `Y` | target in cm (clamped to the field) |
| `SpeedPattern` | `SPattern_*` from `params.h`, see [section 5](#5-speed-patterns) |
| `MaxSpeed` | speed in % at pattern value 1 (max. 100) |
| `MinSpeed` | speed in % at pattern value 0 (minimum drive, clamped to `MaxSpeed`) |
| `Andrehwinkel` | target heading in degrees, controlled during the whole drive |
| `Slow` | optional, default `false` = instant (as before). `true` = slow rotation profile for the calm turn in the corner towards the goal: heading controller with less bandwidth and output rate (values in `systemlib::setupHeadingController()`, overridable via build flags `HEADING_SLOW_WC` / `HEADING_SLOW_WO` / `HEADING_SLOW_KP` / `HEADING_SLOW_RATE`) |

### How the speed is computed

```
Progress     p = 1 − (remaining distance / start distance)     0 at start, 1 at target
Speed        = MinSpeed + (MaxSpeed − MinSpeed) · f(p)
```

`f(p)` is the curve of the chosen pattern (0 … 1). The pattern only defines
the **shape**; the scaling comes from Min and Max.

### Restart of the pattern

The pattern starts again at p = 0 (start distance is re-captured) when

- **target X/Y**, **pattern**, **MaxSpeed** or **MinSpeed** change compared to the last call,
- the function has **not been called for longer than `MOVE_RESTART_GAP_MS`** (300 ms),
- `resetMoveProfile()` is called,
- the position had been lost.

Repeated calls with unchanged values continue the curve. `Andrehwinkel`
(heading setpoint) does **not** trigger a restart; it may change during the drive.

### Target, target circle, correction

- **Target circle `MOVE_ARRIVE_CM`** (4 cm): inside it the speed is 0, `giveMoveArrived()` returns `true`. The angle keeps being controlled.
- **Hysteresis `MOVE_ARRIVE_HYST_CM`** (3 cm): if the robot is pushed further away than target circle + hysteresis, it drives back at `MinSpeed` (fine correction, no pattern).
- **Soft start `MOVE_MAX_ACCEL_PCT_S`** (600 %/s): the speed may **rise** at most this fast. Braking is never limited. After a call gap the start begins at 0.
- **Position lost (−1):** stop, profile is discarded, the angle keeps being controlled.

### Queries and reset

| Function | Result |
|---|---|
| `bool giveMoveArrived()` | `true` inside the target circle |
| `float giveMoveProgress()` | progress p, 0 … 1 |
| `void resetMoveProfile()` | the next call starts the pattern from scratch |

---

## 5. Speed patterns

The numbers live as `#define SPattern_…` in `params.h`. An unknown pattern
drives constantly at `MaxSpeed`.

| No. | Name | Curve f(p) | Behaviour |
|---|---|---|---|
| 0 | `SPattern_Linear` | 1 − p | max at the start, brake linearly to min at the target |
| 1 | `SPattern_LinearUp` | p | min at the start, accelerate linearly to max at the target |
| 2 | `SPattern_Constant` | 1 | constant max, stop only in the target circle |
| 3 | `SPattern_Trapezoid` | 20 % up, cruise, 40 % down | classic trapezoid |
| 4 | `SPattern_Triangle` | 1 − \|1 − 2p\| | up to the middle, then down |
| 5 | `SPattern_QuadDecel` | (1 − p)² | brake early, soft run-out |
| 6 | `SPattern_ConstDecel` | √(1 − p) | constant deceleration, late braking |
| 7 | `SPattern_SmoothStep` | 1 − smoothstep(p) | soft S-curve down |
| 8 | `SPattern_Cosine` | ½ (1 + cos πp) | cosine ramp down |
| 9 | `SPattern_Sine` | sin πp | soft up, peak in the middle, soft down |
| 10 | `SPattern_SCurve` | soft up (25 %), cruise, soft down | jerk-free at start and target |
| 11 | `SPattern_LateBrake` | 1 until 70 %, then cosine down | full throttle, late braking |
| 12 | `SPattern_FastThenCrawl` | 1 until 50 %, down to 70 %, then 0 | fast there, last 30 % crawl |
| 13 | `SPattern_QuadUp` | p² | slow start, fast at the target (ramming) |
| 14 | `SPattern_CubicUp` | p³ | even later acceleration |
| 15 | `SPattern_Expo` | exponentially decaying | steep drop at the beginning |
| 16 | `SPattern_Stairs` | 4 steps: 100 / 67 / 33 / 0 % | stepped braking |
| 17 | `SPattern_Wave` | (1 − p)·(0.6 + 0.4·sin 6πp) | pulsating, fading out |
| 18 | `SPattern_Pulse` | 5 periods max / min | alternating between max and min |
| – | `SPattern_COUNT` | | number of patterns (19) |

Notes on choosing:

- If the robot should **surely stand at the target**, take a pattern that goes towards 0 at the end (`Linear`, `ConstDecel`, `SCurve`, `Cosine`).
- `Constant`, `QuadUp`, `CubicUp`, `Pulse` do **not** brake before the target; they only stop in the target circle.
- `Trapezoid` and `SCurve` start at `MinSpeed`; `MinSpeed` must not be 0 there, otherwise the robot stands still.

---

## 6. Point array (routes)

A list of target points that are approached one after another. Each point has
its own target, angle and speed pattern.

### Data types

```cpp
struct ArrayPoint {
    uint16_t X;            // target X [cm]
    uint16_t Y;            // target Y [cm]
    int16_t  Andrehwinkel; // target heading [degrees]
    uint8_t  SpeedPattern; // SPattern_*
    uint8_t  MaxSpeed;     // % at pattern value 1
    uint8_t  MinSpeed;     // % at pattern value 0
    uint16_t HoldMs;       // wait time after reaching it [ms]
    uint8_t  PassCm;       // >0: pass-through point (no stop), 0 = stop
    bool     Slow;         // true = slow rotation profile (instant = as before)
};

enum ArrayState : uint8_t { ArrayIdle, ArrayRunning, ArrayPaused, ArrayFinished };
```

An `ArrayPoint` is initialised in this order:
`{ X, Y, angle, pattern, max, min, wait time, PassCm }`. Fields omitted at the
end are 0 (`HoldMs = 0`, `PassCm = 0` = stopping point).

### Functions

| Function | Behaviour |
|---|---|
| `bool setPointArray(const ArrayPoint* points, uint8_t count, bool loop = false)` | Replaces the list. **Safe to call cyclically:** unchanged list = nothing happens. On change it starts again at the first point. Returns `false` if `count` is larger than `ARRAY_MAX_POINTS` |
| `bool setPointArray(const ArrayPoint (&points)[N], bool loop = false)` | As above, the count is derived from the array |
| `bool addPointToArray(X, Y, angle, pattern, max, min, HoldMs = 0)` | Appends a point. A running drive is not interrupted. If the list had finished, the robot drives on to the new point. `false` when the list is full |
| `bool addPointToArray(const ArrayPoint& point)` | As above with a ready point |
| `void resetArray()` | Empties the list, state `ArrayIdle` |
| `void startArray(bool restart = false)` | Starts at the first point. **Safe to call cyclically:** if it is already running, paused or finished, nothing happens. `startArray(true)` starts from scratch in any state |
| `void pauseArray()` | Stops; the angle of the current point keeps being controlled, progress is kept |
| `void resumeArray()` | Continues at the current point (the pattern restarts for this point) |
| `void updateArray()` | **Call every cycle.** Drives and switches on |
| `ArrayState giveArrayState()` | Current state |
| `uint8_t giveArrayIndex()` | Current target point (0-based) |
| `uint8_t giveArrayCount()` | Number of points |

### States

```
            startArray()                 last point reached
 Idle ─────────────────────────────► Running ──────────────────────► Finished
  ▲                           │   ▲                                 │
  │ resetArray()              │   │ resumeArray()                   │ holds position
  │ (from any state)          ▼   │                                 │ and angle
  └──────────────────────────── Paused                    startArray(true) → Running
```

| State | what `updateArray()` does |
|---|---|
| `ArrayIdle` | Nothing, no motor commands. The robot belongs to your other logic again |
| `ArrayRunning` | Approaches the current point, switches on |
| `ArrayPaused` | Stands, controls the angle of the current point |
| `ArrayFinished` | Holds the position and angle of the last point |

### When does it switch on?

**Stopping point** (`PassCm = 0`, and always the last point): switch when
**all three** conditions are met:

1. target circle reached (`giveMoveArrived()`),
2. heading within `Andrehwinkel ± ARRAY_HEADING_TOL_DEG` (5°; at 0 the angle is not checked),
3. `HoldMs` has elapsed.

**Pass-through point** (`PassCm > 0`): switch as soon as the distance to the
point is ≤ `PassCm`. The robot does not stop; angle and wait time do not
count. The pace simply continues.

At every switch the speed pattern restarts for the new point, even for the
same target.

After the last point: `ArrayFinished`; with `loop = true` instead it
continues at point 0.

### Changes and cyclic calls

- `setPointArray()` with the **same content** and the same `loop` changes nothing.
- With **changed content** the list starts at point 0. A running or paused state is kept; a finished or idle state becomes `ArrayIdle` (then `startArray()`).
- `addPointToArray()` does **not** count as a change; the running drive is not interrupted.
- A **finished** list does **not** restart via cyclic `startArray()`; use `startArray(true)` or `resetArray()` + a new list.

---

## 7. Path planning (`movePath`)

Drives to a target while avoiding ball and partner. The A* pathfinder
(`lib/pathfinder`) plans on a grid of 90 × 120 cells (one cell ≈ 2 cm); the
weights live in `weights.cpp` (255 = blocked).

### Functions

```cpp
void setPathObstacles(int16_t ballX, int16_t ballY, int16_t robotX, int16_t robotY);
void movePath(uint16_t X, uint16_t Y,
                      uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed,
                      int16_t Andrehwinkel, bool Slow = false);
void resetPathPlan();
bool     givePathFound();      // A* found a path
uint8_t  givePathWaypoints();  // number of waypoints of the route
uint32_t givePathTimeUs();     // compute time of the last planning [µs]
```

| Function | Purpose |
|---|---|
| `setPathObstacles(...)` | set obstacles in cm, **−1 = no obstacle**. Ball = ball, robot = partner (or opponent). Safe to call cyclically, before `movePath()` |
| `movePath(...)` | parameters as with `moveToPoint`. **Call every cycle** |
| `resetPathPlan()` | discards planning, point array and drive profile. **Call when switching to another mode** |

### Flow

1. **A\*** plans from the current position to the target, with ball and partner as obstacles.
2. The cell path is **simplified**: from each point as far ahead as a straight free line is possible (at most `PF_LOS_MAX_CELLS` cells). The straight line never runs through more expensive cells than the A\* path.
3. The waypoints become **ArrayPoints** and are driven by the [point array](#6-point-array-routes). The last point is the exact target, not the cell centre.
4. The **speed pattern applies to the whole route:** intermediate points drive constantly at the pace the pattern has at that position of the route and are driven through without stopping (`PF_PASS_CM`). Only the last segment runs the pattern itself, with target circle and angle.

### When is it re-planned?

| Trigger | Behaviour |
|---|---|
| New target, pattern, MaxSpeed or MinSpeed | immediately, the pattern restarts |
| Obstacle moved by more than `PF_OBST_MOVE_CM` (8 cm) or is new / gone | immediately |
| Cyclically every `PF_REPLAN_MS` (300 ms) while the robot is on the way | the pattern keeps running and does not restart |
| Target reached | no re-planning |
| Planning failed | next attempt only after `PF_REPLAN_FAIL_MS` (1000 ms) |

`Andrehwinkel` (heading setpoint) may change without triggering a re-plan.

### If no path is found

Tried in this order:

1. with ball and partner as obstacles,
2. without the ball (the target is often inside the ball area),
3. without obstacles (the start lies inside a blocked area).

If that also fails, `PF_FALLBACK_DIRECT` applies: `1` = drive straight via
`moveToPoint()`, `0` = stand still and hold the angle. `givePathFound()` is
then `false`.

### Integrating it into the project

1. Copy `lib/pathfinder/` from the Pathfinding project into `lib/`.
2. Put `weights.cpp` into `src/`. Nothing from `include/` is compiled. Do not additionally `#include` it.
3. Adopt the compiler flags `-O2` and `build_type = release`.
4. Without the library the project still builds; `movePath()` then drives straight. With `-DPF_AVAILABLE=1` or `-DPF_AVAILABLE=0` in the `build_flags` you can force it.

### Compute time

Measured on the Teensy (912 MHz, `-O2`), per `findPath` call:

| Share of calls | Duration |
|---|---|
| 50 % | ≤ 1 ms |
| 90 % | ≤ 6 ms |
| 99 % | ≤ 18 ms |
| Maximum | 35 ms |

Expect roughly 1.5× that at 600 MHz. If the first attempt fails it can take up
to three times as long. The position fusion computes with `micros()` and caps
`dt` at 50 ms, so a standstill caused by planning has no consequences. If
needed, increase `PF_REPLAN_MS`.

### Notes

- **As long as `movePath()` is used, it owns the point array.** Do not set your own routes at the same time.
- The ball position in cm only becomes available once a position is computed from the IR measurement. Until then pass `−1`.

---

## 8. Parameters in `params.h`

All values are optional; the defaults live in `Move.cpp` (except the
`SPattern_*` numbers).

| Define | Default | Meaning |
|---|---|---|
| `SPattern_Linear` … `SPattern_Pulse` | 0 … 18 | pattern numbers, see section 5 |
| `MOVE_ARRIVE_CM` | 4.0 | target circle: inside it speed 0 |
| `MOVE_ARRIVE_HYST_CM` | 3.0 | hysteresis from which it drives back |
| `MOVE_MAX_ACCEL_PCT_S` | 600 | max. speed increase in %/s, 0 = off |
| `MOVE_RESTART_GAP_MS` | 300 | call gap from which the pattern restarts |
| `MOVE_TARGET_TOL_CM` | 0.0 | target change up to this value does not restart the pattern |
| `ARRAY_MAX_POINTS` | 16 | max. points in the list (approx. 14 bytes per point) |
| `ARRAY_HEADING_TOL_DEG` | 5.0 | angle tolerance for switching on, 0 = do not check |
| `PF_REPLAN_MS` | 300 | re-planning while on the way |
| `PF_REPLAN_FAIL_MS` | 1000 | re-planning after failed planning |
| `PF_OBST_MOVE_CM` | 8.0 | obstacle movement that triggers immediate re-planning |
| `PF_PASS_CM` | 12 | pass-through radius of the intermediate points |
| `PF_LOS_MAX_CELLS` | 80 | look-ahead when simplifying (cells) |
| `PF_FALLBACK_DIRECT` | 1 | without a path: 1 = straight, 0 = stand |
| `PF_AVAILABLE` | automatic | 1 = pathfinder integrated, 0 = not |

---

## 9. Examples

### Approach one target

```cpp
// every cycle
Robot.moveToPoint(90, 150, SPattern_Linear, 80, 25, 0);
if (Robot.giveMoveArrived()) {
    // target reached
}
```

### Fixed route (visiting corners)

```cpp
ArrayPoint route[] = {
    // X    Y   angle  pattern             Max Min  wait time
    {  60,  60,   0,   SPattern_Linear,     80, 10,  2000 },
    {  60, 180,   0,   SPattern_Trapezoid,  80, 10,     0 },
    { 120, 180,   0,   SPattern_LateBrake,  80, 10,   100 },
    { 120,  60,   0,   SPattern_QuadDecel,  80, 10,   100 },
};

// every cycle (all three calls are safe to call cyclically)
Robot.setPointArray(route);        // count is derived automatically
Robot.startArray();
Robot.updateArray();
```

Endless loop: `Robot.setPointArray(route, true);`

### Pause and resume

```cpp
if (Robot.giveStart() == false) Robot.pauseArray();
else                            Robot.resumeArray();
Robot.updateArray();
```

### Building a route at runtime

```cpp
Robot.resetArray();
Robot.addPointToArray(60, 80, 0, SPattern_Linear, 80, 25);
Robot.addPointToArray(120, 160, 90, SPattern_Trapezoid, 70, 25, 500);
Robot.startArray();
// every cycle:
Robot.updateArray();
```

### Avoiding partner and ball

```cpp
// every cycle
Robot.setPathObstacles(ballX, ballY, partnerX, partnerY);   // -1 when unknown
Robot.movePath(120, 180, SPattern_Trapezoid, 80, 25, 0);
```

### Mode change

```cpp
// when switching e.g. from "avoiding" to "driving a route"
Robot.resetPathPlan();
Robot.setPointArray(route);
Robot.startArray();
```

### What resets what?

| Function | Drive profile | Point array | Path planning |
|---|---|---|---|
| `resetMoveProfile()` | ✓ | | |
| `resetArray()` | ✓ | ✓ | |
| `resetPathPlan()` | ✓ (incl. speed 0) | ✓ | ✓ |

---

## 10. Troubleshooting

| Symptom | Cause and remedy |
|---|---|
| Robot does not move, only turns | position is −1 (radar lost): check `Position.X`/`Y`. Or `MinSpeed = 0` with a pattern that starts at min |
| Robot stops before the target | target circle reached (`MOVE_ARRIVE_CM`). If that is too early, reduce the value |
| Robot oscillates around the target | `MOVE_ARRIVE_CM` too small or position too restless: check the innovation (channel 192/193) |
| Pattern restarts constantly | target or parameters change every cycle. Then increase `MOVE_TARGET_TOL_CM` or keep the values constant |
| Array does not switch on | angle outside `ARRAY_HEADING_TOL_DEG` (heading controller running? `updateHeadingController()`), or target circle not reached (obstacle, wall). For testing set the tolerance to 0 |
| Array does not restart after the end | intended. `startArray(true)` or `loop = true` |
| Array does not drive at all | state is `ArrayIdle`: `startArray()` is missing. Do not forget `updateArray()` |
| `movePath` always drives straight | `PF_AVAILABLE` is 0 (library not found), or `givePathFound()` is `false` (no path, fallback active) |
| Jerking every 300 ms | re-planning takes too long: check `givePathTimeUs()`, increase `PF_REPLAN_MS`, smooth the ball/partner position |
| Start too sluggish / too harsh | adjust `MOVE_MAX_ACCEL_PCT_S` (0 = no limit) |

---

## 11. Status and limits

- All functions were tested in a simulation with the real code (patterns,
  target circle, restart, array states, path planning with the real
  pathfinder). **They are not yet proven on the robot.**
- Between the points of a route the robot stops (stopping points). Driving
  through without stopping only exists for waypoints of the path planning
  (`PassCm > 0`).
- There is no timeout per point: if the robot gets stuck, the list does not
  switch on by itself.
- The path planning only knows the ball and one more robot. A second opponent
  is not driven around.
