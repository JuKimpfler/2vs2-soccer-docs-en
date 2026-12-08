# Utils — small helper functions

> This page mirrors `lib/Utils/Utils.md` from the teensy_code and esp32_code repos (branch `master`); the two variants are identical except where noted.

Collection point for project-wide helper functions. The library provides a
**global instance `Util`** that can be used anywhere `Utils.h` is included.

Files: `Utils.h`, `Utils.cpp`

---

## Configuration

None. The global instance is defined in `Utils.cpp`:

```cpp
Utilslib Util;
```

and declared in the header as `extern Utilslib Util;`. Nothing needs to be
instantiated or initialised — just `#include <Utils.h>`.

---

## API

### `bool Range(float Value, float min, float max)`

Range check, bounds **inclusive**:

```cpp
return (Value >= min && Value <= max);
```

Used e.g. in `systemlib::setDBGChannel()` to guard the free debug channels
0–20.

### `float AMap(float Angle)`

Maps an angle to **±180°**:

```cpp
return fmod(Angle + 180.0f, 360.0f) - 180.0f;
```

Angle differences are normalised with it across the whole project, e.g.:

```cpp
BNO_eulerZ   = Util.AMap(BNO.eulHeading());              // 0..360 → ±180
BNO_OrbitDir = Util.AMap(BNO_eulerZ - BNO_calibration);  // normalise difference
IR_Angle     = Util.AMap(IR_rawAngle - BNO_OrbitDir);    // ball into robot CS
```

> **Caution — only works for `Angle >= -180`:** `fmod` in C takes the sign of
> the dividend. For `Angle < -180` the value therefore stays unchanged
> instead of being wrapped:
>
> | Input | `AMap()` returns | correct would be |
> |---|---|---|
> | `340` | `-20` | `-20` ✓ |
> | `200` | `-160` | `-160` ✓ |
> | `-200` | `-200` | `160` ✗ |
> | `-340` | `-340` | `20` ✗ |
>
> This is exactly the case "difference of two ±180° angles", e.g.
> `-170 - 170 = -340`. Correct variant:
>
> ```cpp
> float r = fmod(Angle + 180.0f, 360.0f);
> if (r < 0.0f) r += 360.0f;
> return r - 180.0f;
> ```

### `float DirOf(float dx, float dy)` — teensy variant only

Direction of the vector `(dx, dy)` in degrees, **±180°**. Same convention as
heading and ball angle: `0` = playing direction (+Y), positive = to the left (−X).

```cpp
return atan2f(-dx, dy) * 180 / PI;
```

| `(dx, dy)` | Result |
|---|---|
| `(0, 1)` forward | `0` |
| `(-1, 0)` left | `90` |
| `(1, 0)` right | `-90` |
| `(0, -1)` backward | `180` |

Typical: direction from the robot to a point on the field, e.g. to the goal or
to the bounce point on the wall:

```cpp
float soll = Util.DirOf(zielX - posX, zielY - posY);
float diff = Util.AMap(soll - heading);   // how far the robot must turn
```

---

## Example

```cpp
#include <Utils.h>

void loop() {
    float diff = Util.AMap(soll - ist);      // shortest turn path, ±180°

    if (Util.Range(diff, -5.0f, 5.0f)) {
        // aligned
    }
}
```

---

## Extension

New helper functions belong here when they are needed by more than one
library. Conventions from `lib/README`:

- exactly two files (`.h` and `.cpp`)
- unique function names
- `give` and `set` functions for access

For radian angle calculations there is additionally `PID::wrapPi()` resp.
`ADRC::wrapPi()` in the controller libraries (`lib/Regler/PID/README.md`).

---

## ESP32 variant (`esp32_code/lib/Utils`)

Identical to the teensy variant (global instance, configuration, `Range`,
`AMap`, example, extension) — **except** that the `DirOf()` function exists
only in the teensy variant.
