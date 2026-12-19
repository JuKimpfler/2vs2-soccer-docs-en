# Changes

Overview of what changed in the robot code (GitLab) and has been followed up in the docs. This page is updated automatically by the docs-sync service.

## Change history Teensy (master)

<div class="gitgraph-container" markdown="0" data-src="../diagrams/historie-teensy_code.json"></div>

[:material-download: download `historie-teensy_code.json`](diagrams/historie-teensy_code.json){: download }

## Change history ESP32 (master)

<div class="gitgraph-container" markdown="0" data-src="../diagrams/historie-esp32_code.json"></div>

[:material-download: download `historie-esp32_code.json`](diagrams/historie-esp32_code.json){: download }

The graphs are rendered in the browser with GitGraph.js: one dot per commit, the color shows the author (see the legend below each graph), and the author is also shown after the commit description. Merge commits are labeled `Merge: <branch> -> master`.

## Recent changes (short)

| Date | Project | Commit | Author | Change (short) |
|---|---|---|---|---|
| 2026-12-18 | Teensy | `4a5d1235` | Tobias Schauer (Laptop) | Move: Vorwaertsfahrt korrigiert; PDS-Motorfeedback skaliert |
| 2026-12-18 | Teensy | `3e8cb763` | Tobias Schauer (Laptop) | SerialSync: MAX_VARS auf 64 erhoeht, fehlende Anmeldungen melden |
| 2026-12-18 | Teensy | `d353b92f` | Tobias Schauer (Laptop) | PID: D-Anteil-Vorzeichen fuer Heading-Regler korrigiert |
| 2026-12-18 | Teensy | `394fba39` | Tobias Schauer (Laptop) | PDS: ESCON-Rohspannungen und Motor-Ist-Richtung |
| 2026-12-18 | Teensy | `e8d95cff` | Tobias Schauer (Laptop) | Motorfeedback auf plausible ESCON-Ausgangswerte pruefen |
| 2026-12-18 | ESP32 | `b0996fff` | Tobias Schauer (Laptop) | SerialSync-Kapazitaet erhoeht; Radar-Setup blockiert Link nicht |
| 2026-12-18 | ESP32 | `cd18b8e0` | Tobias Schauer (Laptop) | ESP-I2C-Takt von 1 MHz auf 400 kHz gesenkt |
| 2026-12-18 | ESP32 | `de702e07` | Tobias Schauer (Laptop) | Serielle Ausgaben aus dem ESP-Spielcode entfernt |
| 2026-12-11 | ESP32 | `8c91ee18` | Julius Kimpfler | Radar-Messwerte per SerialSync an den Teensy |
| 2026-12-11 | ESP32 | `e89649f9` | Julius Kimpfler | RadarArray: I2C-Scan und Bereitschafts-Log beim Start |
| 2026-12-11 | ESP32 | `c0315d99` | Julius Kimpfler | RadarArray: Messwerte bei Sensorausfall nullen |
| 2026-12-11 | Teensy | `d9d72b0e` | JuKimpfler | Merge: origin/AI/pid-omega-vorzeichen -> master |
| 2026-12-11 | Teensy | `9534bc56` | Julius Kimpfler | params: MOVE_OMEGA_SIGN +1 -- Omega-Anteil war invertiert,… |
| 2026-12-11 | Teensy | `358b1ce6` | Julius Kimpfler | test: Motor-Test -- Taster sind aktiv-LOW, Logik invertiert… |
| 2026-12-11 | Teensy | `827007d4` | Julius Kimpfler | Merge: AI/test-grundtest-radar-pds -> master |
| 2026-12-11 | Teensy | `5d4d1a6c` | Julius Kimpfler | test: SW5 = Motor-Test -- Taster 1/2/3/5 treiben einzeln HR… |
| 2026-12-11 | Teensy | `20ad1a97` | Julius Kimpfler | Move/params: Vorzeichen-Schalter MOVE_VY_SIGN und MOVE_OMEG… |
| 2026-12-11 | Teensy | `db29bb3f` | Julius Kimpfler | PID: Referenzpunkt unterkritisch (Kp=1, Kd=1 als Defaults i… |
| 2026-12-11 | Teensy | `025be97d` | Julius Kimpfler | Move: vy-Vorzeichen korrigiert ((sin, cos) statt (sin, -cos… |
| 2026-12-11 | Teensy | `c4b7c9d2` | Julius Kimpfler | Move: Fahrwinkel-Umrechnung um 90 Grad entdreht (fahrenheit… |
| 2026-12-11 | Teensy | `10d4790a` | Julius Kimpfler | test/systemlib: Kp=0 aus der GUI nicht uebernehmen (sonst D… |
| 2026-12-11 | Teensy | `0962b0b4` | Julius Kimpfler | test: SW2 ist Motor-Enable (Kill in updateMotors) -- Modi a… |
| 2026-12-11 | Teensy | `1b41a208` | Julius Kimpfler | Doku: Radar-Kanaele 140-155, Sketch-Basis 156, Schalterbele… |
| 2026-12-11 | Teensy | `2852a120` | Julius Kimpfler | Test-Main (src/test.cpp) mit Schaltermodi + Radar-Kanaele i… |
| 2026-12-05 | ESP32 | `d5b3cf53` | Tobias Schauer HOME | enum.h an Teensy angeglichen (Motor-Zuordnung MO1=VL, MO2=H… |
| 2026-12-04 | Teensy | `866787aa` | Tobias Schauer (Laptop) | Link Teensy<->ESP: Prioritaeten und Sendebudget statt Sofor… |
| 2026-12-04 | ESP32 | `6fd3db2d` | Tobias Schauer (Laptop) | Link Teensy<->ESP: Prioritaeten und Sendebudget statt Sofor… |
| 2026-12-04 | Teensy | `2a612b38` | Tobias Schauer (Laptop) | Motor-Zuordnung angepasst (motorne) |
| 2026-12-04 | Teensy | `3d88788c` | Julius Kimpfler | Merge: vibe/adrc-aktiv -> master |
| 2026-12-04 | Teensy | `a0399116` | Julius Kimpfler | systemlib: ADRC statt PID als Standard-Heading-Regler (useA… |
| 2026-12-04 | Teensy | `98cc9032` | Julius Kimpfler | Merge: vibe/drehprofile-instant-slow -> master |
| 2026-12-04 | Teensy | `4409a525` | Julius Kimpfler | systemlib: Slow-Heading-Regler beim Umschalten PID <-> ADRC… |
| 2026-12-04 | Teensy | `da75c3a9` | Julius Kimpfler | Doku: Drehprofile Instant/Slow (Bewegungsfunktionen.md, Lib… |
| 2026-12-04 | Teensy | `7171d4d7` | Julius Kimpfler | systemlib: Heading-Regler mit zweitem Dreh-Profil 'Slow' (I… |
| 2026-12-04 | Teensy | `877a3dc8` | Julius Kimpfler | Move/systemlib: Drehprofile Instant/Slow fuer die Drehregel… |
| 2026-12-03 | ESP32 | `56d92174` | JuKimpfler | Merge: master synchronisiert |
| 2026-12-03 | ESP32 | `9f58569d` | JuKimpfler | Radar-Adressen angepasst |
| 2026-12-03 | Teensy | `0bdd3f60` | JuKimpfler | Sim-Tools aktualisiert |
| 2026-12-03 | Teensy | `e8662e93` | Julius Kimpfler | Doku: moveToPointAvoid in movePath umbenannt |
