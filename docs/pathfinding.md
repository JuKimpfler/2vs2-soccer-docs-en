# Pathfinding

Source: [koalas/2vs2_soccer/pathfinding](https://git.markdorf-robotics.de/koalas/2vs2_soccer/pathfinding) · the library is also included in the Teensy code (`lib/pathfinding`)

A* pathfinding on a **weighted 90×120 map** for the 2vs2 soccer robot. Target platforms are Teensy 4.0 and Seeed XIAO ESP32-S3/C3 (PlatformIO).

## Layout

```
src/                        exactly one program lives here (see below)
lib/pathfinder/             pathfinding + telemetry protocol + map/masks
                            (full real implementation, plug-and-play)
lib/pathfinderdemo/         settings, scenario generator, output (demos/tests only)
test/pathfinder_example.cpp minimal example: one search, fixed points/obstacles
test/benchmark.cpp          program 1: runtime measurement
test/gui_demo.cpp           program 2: single paths for the GUI
test/integration_demo.cpp   program 3: example integration
test/native/                host test and PC execution
test/pathfinding_gui/       PyQt6 viewer for the telemetry
```

Everything under `lib/` is built automatically by PlatformIO. `src/` holds **exactly one** program — two at once cause a linker error (`setup` defined multiple times).

## Selecting and uploading a program

```bash
cp test/gui_demo.cpp src/       # Linux/macOS
copy test\gui_demo.cpp src\     # Windows (delete the old one in src/ first)
pio run -t upload
```

A fresh clone has an empty `src/`; `pio run` then reports *"Nothing to build. Please put your source code files to the 'src' folder"*.

| Program | what it does |
|---|---|
| `pathfinder_example.cpp` | a single search between two fixed points with fixed obstacles — shows how the library is used in the real robot code |
| `benchmark.cpp` | runs `PF_BENCHMARK_RUNS` random scenarios and reports min, mean, **median** and max of search duration and path length, plus the longest path and the slowest search |
| `gui_demo.cpp` | every `PF_GUI_INTERVAL_MS` (default 2000) generates a new scenario and sends map, path and metadata to the viewer |
| `integration_demo.cpp` | drives the path cell by cell, moves ball and opposing robots, and replans every tick — with telemetry |

### Example integration (game operation)

All at `PF_STEP_INTERVAL_MS` (default 200 ms):

1. Search a path from the current position to the target
2. Print the result or send it to the GUI
3. Drive **one** cell (`path[1]`) — the rest of the path is discarded because it is replanned anyway
4. Take in new sensor data (ball and opponents have moved)

When approaching the ball, the target follows the rolling ball; the approach point is derived from the cheapest zone of the ball mask (its centroid, 11 cells below the ball with the shipped mask).

## Using the library

```cpp
#include <Arduino.h>
#include "pathfinder.h"
#include "weights.h"

uint8_t path[pathfinder::kPathMaxLength][2];
uint16_t pathLength = 0;

void setup()
{
    pathfinder::begin(field, Ball, robot);   // once
}

void loop()
{
    const pathfinder::Obstacle obstacles[] = {
        {ballX,   ballY,   pathfinder::ObstacleKind::Ball},
        {enemy1X, enemy1Y, pathfinder::ObstacleKind::Robot},
        {enemy2X, enemy2Y, pathfinder::ObstacleKind::Robot},
    };

    auto status = pathfinder::search(startX, startY, targetX, targetY,
                                     obstacles, 3, path, pathLength);
    if (status == pathfinder::Status::Ok)
        drive(path, pathLength);
    else
        Serial.println(pathfinder::statusText(status));
}
```

- Up to `kMaxObstacles` (default 8) obstacles per search; array order does not matter (balls are stamped first, then robots).
- If the ball is in the dribbler, simply leave it out of the list — then there is no ball mask either.
- An obstacle far outside the map (e.g. 255/255) is skipped.
- `findPath(...)` with exactly one ball and one robot still exists and only returns `true`/`false`.
- `begin()` stores pointers to the passed arrays — they must remain valid and live in flash.

## Cost model

- Straight step: `10 * weight`, diagonal: `14 * weight` (14/10 ≈ √2). The weight of the target cell counts.
- Weight `255` (`kBlocked`) = impassable, `100` (`kNeutralWeight`) = normal ground.
- The **ball mask replaces** the base map (cheap approach zones). **Robot masks** are merged with a **maximum** — an obstacle can only make a cell more expensive, never cheaper.
- Diagonals through wall corners are blocked (`PATHFINDER_ALLOW_CORNER_CUTTING=1` allows them).
- The target cell is always considered passable, even under a stamp. Starting *inside* a wall is allowed: the robot may drive out, but not back in.

### Heuristic

`setHeuristicWeight(w)` — measured over 300 searches on the real map:

| Setting | expanded nodes | time | cost / optimum |
|---|---|---|---|
| `0` (pure Dijkstra) | 4857 | 264 µs | 1.0000 |
| `35` (smallest map weight) | 3376 | 198 µs | 1.0000 |
| `100` (default) | **665** | **54 µs** | 1.0175 |

The default expands 7× fewer nodes, is ~5× faster, and averages 1.8 % above optimum. For provably optimal paths use the smallest weight occurring in the map.

## Memory and runtime

Library RAM (without the caller's map): **79,792 bytes** (−41 % vs. before), plus 12.8 kB of map data in flash. On the Teensy 4.0 the GUI/integration programs need ~84.6 kB RAM1, the benchmark 102.2 kB.

The open set size is configurable via `PATHFINDER_OPEN_SET_CAPACITY` (6 bytes per entry); when it fills up, stale entries are evicted first. `stats().maxOpenSize` and `stats().openSetOverflow` show utilization.

## Running on a PC (`test/native`)

The library needs no Arduino; a small Arduino substitute is included. Requirement: a C++17 compiler (Windows: Visual Studio — the scripts find `vcvars64.bat` themselves — otherwise `g++`).

```bash
./test/native/run_test.sh                       # library test (vs. Dijkstra reference)
./test/native/run_program.sh benchmark
./test/native/run_program.sh gui_demo 40 500
./test/native/run_program.sh integration_demo 300 200
```

First parameter = file name from `test/` without `.cpp`, then the number of `loop()` iterations and milliseconds per iteration. `millis()` is a **virtual clock**; `micros()` measures real time.

Per-run settings: `PF_DEFINES="-DPF_ROBOT_COUNT=5" ./test/native/run_program.sh benchmark`

Worst case for the control loop: `-DPF_OBSTACLE_CLEARANCE=0` (unsolvable scenarios, ~800 µs instead of ~410 µs on the PC).

### Telemetry GUI

```bash
python test/pathfinding_gui/pathfinding_viewer.py
python test/pathfinding_gui/check_stream.py stream.bin --walk
```

`gui_demo` and `integration_demo` send binary frames (metadata, map, path) over `Serial`. The parser searches for sync bytes and skips everything else — regular `Serial.println` output does not interfere.
