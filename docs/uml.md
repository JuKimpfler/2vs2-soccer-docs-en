# UML diagrams

All diagrams are **Mermaid source text** in separate files under `docs/diagrams/` — versioned in Git and manually editable at any time. The pages include them via snippet includes; below each diagram there is the download of the source file, and the button underneath exports the rendered SVG.

The class diagrams were modeled directly from the code of [teensy_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code) and [esp32_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code) (visibilities: `+` public, `-` private).

## Overview: system architecture

``` mermaid
--8<-- "diagrams/system-architecture.mmd"
```

[:material-download: download `system-architecture.mmd`](diagrams/system-architecture.mmd){: download }

## Data path at a glance

``` mermaid
--8<-- "diagrams/data-path.mmd"
```

[:material-download: download `data-path.mmd`](diagrams/data-path.mmd){: download }

## `DataSync` — Teensy ↔ ESP32 (comProtokoll)

``` mermaid
--8<-- "diagrams/class-comprotokoll.mmd"
```

[:material-download: download `class-comprotokoll.mmd`](diagrams/class-comprotokoll.mmd){: download }

## Teensy: system library

``` mermaid
--8<-- "diagrams/class-teensy-system.mmd"
```

[:material-download: download `class-teensy-system.mmd`](diagrams/class-teensy-system.mmd){: download }

## Teensy: movement (Move) and A* pathfinding

``` mermaid
--8<-- "diagrams/class-teensy-move.mmd"
```

[:material-download: download `class-teensy-move.mmd`](diagrams/class-teensy-move.mmd){: download }

## Sensors and SensorGuard (both boards)

``` mermaid
--8<-- "diagrams/class-sensors.mmd"
```

[:material-download: download `class-sensors.mmd`](diagrams/class-sensors.mmd){: download }

## Heading controller (ADRC)

``` mermaid
--8<-- "diagrams/class-regler.mmd"
```

[:material-download: download `class-regler.mmd`](diagrams/class-regler.mmd){: download }

## ESP32: position fusion, radar, BNO055 and partner link

``` mermaid
--8<-- "diagrams/class-esp32.mmd"
```

[:material-download: download `class-esp32.mmd`](diagrams/class-esp32.mmd){: download }

## DataSync sequence

``` mermaid
--8<-- "diagrams/datasync-sequence.mmd"
```

[:material-download: download `datasync-sequence.mmd`](diagrams/datasync-sequence.mmd){: download }
