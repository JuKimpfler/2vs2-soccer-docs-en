# GitLab project overview

All code and hardware repos live on the self-hosted GitLab instance [git.markdorf-robotics.de](https://git.markdorf-robotics.de). These docs cover the group **[koalas/2vs2_soccer](https://git.markdorf-robotics.de/koalas/2vs2_soccer)**.

## Core projects (2vs2 soccer)

| Project | Path | Contents |
|---|---|---|
| **Teensy_Code** | `koalas/2vs2_soccer/teensy_code` | PlatformIO firmware for the Teensy 4.0 (sensor fusion, control, sensors) |
| **ESP32_Code** | `koalas/2vs2_soccer/esp32_code` | PlatformIO firmware for the ESP32-S3 (pathfinding, tactics) |
| **pathfinding** | `koalas/2vs2_soccer/pathfinding` | Dedicated repo of the A* library with GUI, benchmark and PC build |
| **Cam_Code** | `koalas/2vs2_soccer/cam_code` | Camera code |
| **lwl-2v2** | `koalas/2vs2_soccer/lwl-2v2` | Planning & general (sensor fusion concept, TDP, ZeilenMesser, media) |
| **code_archive** | `koalas/2vs2_soccer/code_archive` | Archive of old program versions |

## Related projects (outside the group)

| Project | Path | Contents |
|---|---|---|
| Teensy libraries | `libraries/teensy-40/*` | `ir-ring`, `bno085`, `xm125-radar` |
| Individual sensor firmware | `firmware/*` | `ir-ring-fw`, `ir-golf-ball-fw`, `xm125-radar`, `lego-bno-fw` |
| Robot PCBs | `PCBs/Drachen-2vs2-Lightweight/*` | main, top, line, IR breakout, debugger boards |
| PCBs (older generation) | `PCBs/Adler-2vs2-Open/*`, `PCBs/Luchse-2vs2-Lightweight/*` | main, top, bottom, line, power, switch boards |
| Simulation | `soccersim/simulation`, `soccersim/teensy` | simulator and matching Teensy code |
| Tooling | `koalas/networkflasher`, `koalas/esp32_com` | network flasher, ESP communication |

## CI

The code repos each contain a `.gitlab-ci.yml` (GitLab pipelines, badge in the repo README).
