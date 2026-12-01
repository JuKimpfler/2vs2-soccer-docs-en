# Taktik-Simulation (PC)

Kleine 2D-Simulation, um die Logik der Sketche `test/claudeTactic_*.cpp` ohne Roboter zu prüfen.
Der Sketch wird unverändert für den PC übersetzt und fährt in einer simulierten Welt.

**Was echt ist:** der Sketch selbst, `moveToPoint` / Punkt-Array / `moveToPointAvoid` (werden beim
Bauen aus `lib/systemlib/systemlib.cpp` herausgezogen), der A*-Pathfinder mit `weights.cpp`, `Utils`.

**Was nachgebildet ist:** alles andere. Roboter und Ball sind Kreise, der Roboter folgt den Radbefehlen
mit einer Verzögerung (100 % = 150 cm/s), der Heading-Regler ist ein einfacher PD-Regler, IR-Winkel
und -Distanz sowie die Position bekommen Rauschen. Die Zahlen sagen deshalb, ob die Logik stimmt —
nicht, wie gut der echte Roboter spielt. Vorzeichen von IR-Ring und Liniensensoren sind in der
Simulation so gesetzt, wie die Sketche sie annehmen; ein falsches Vorzeichen am Roboter fällt hier nicht auf.

## Voraussetzungen

- Windows, Visual Studio 2022 mit C++ (für `cl`). Anderer Pfad: Umgebungsvariable `VCVARS` auf `vcvars64.bat` setzen.
- Python im PATH.

## Benutzen

In PowerShell, aus diesem Ordner:

```powershell
.\run.ps1 claudeTactic_Standard_Dribbler.cpp std_d.exe all
```

Erstes Argument ist der Sketch in `test/`, zweites der Name der erzeugten `.exe`, danach das Szenario.
`-NoBuild` überspringt das Übersetzen.

| Szenario | Inhalt |
|---|---|
| `open` | 30 Versuche, Ball im freien Feld, bis zu 20 s |
| `edge` | 40 Versuche, Ball überall, auch an der Linie und im Aus |
| `keeper` | 30 Versuche gegen einen Torwart-Dummy, der dem Ball seitlich folgt |
| `two` | wie `keeper`, zusätzlich ein Störer, der zum Ball fährt und schiebt |
| `nopos` | 20 Versuche mit ungültiger Position (−1), nur IR und Liniensensoren |
| `all` | alle fünf nacheinander |
| `shots` | Torwart-Test: 40 Schüsse aus dem Mittelfeld aufs eigene Tor |
| `home` | 10 Versuche: RCJ-Modul steckt, Signal aus, Startschalter an → Sketch fährt auf die Startposition (`claude_Fable_custom_tactics.cpp`) |

Zusätze hinter dem Szenario:

| Zusatz | Wirkung |
|---|---|
| `id0` | `ROBO_ID`-Pin LOW (komplexe Taktik: Torwart) |
| `sw1` | Schalter SW1 an (komplexe Taktik: Rolle tauschen) |
| `k=7` | Verlauf von Versuch 7 alle 0,2 s ausgeben |
| `trace` | Verlauf aller Versuche ausgeben |

Beispiel Torwart: `.\run.ps1 claudeTactic_Complex_Dribbler.cpp cpx_d.exe shots id0`

Der Mock liefert auch `giveLineAngle()` / `giveLinePresent()` / `giveLineDepth()` (vereinfacht aus den
48 Sensoren gerechnet, nicht der echte LineDetector) und `giveRCJ()` / `giveRCJpresent()` / `giveRCJDisable()`.

## Ausgabe

Je Szenario eine Zeile: Tore, Eigentore, Timeouts und die Zeit, in der der Roboter die Wand berührt
hat, mit der Mitte über der Linie war oder komplett im Strafraum stand. „ohne Gegnerkontakt“ zählt
nur Verstöße, bei denen ihn in den 0,6 s davor kein Gegner-Dummy geschoben hat. `timeout`- und
`EIGENTOR`-Zeilen nennen die Versuchsnummer für `k=`.

Die Verlaufsausgabe braucht im Sketch eine globale `const char *stateName`.

## Dateien

| Datei | Zweck |
|---|---|
| `sim_main.cpp` | Welt, Sensoren, Szenarien |
| `systemlib.h` | Ersatz für die echte `systemlib.h`, nur die von den Sketchen benutzte API |
| `Arduino.h`, `elapsedMillis.h` | Ersatz für den Arduino-Kern |
| `extract_move.py` | zieht den Bewegungscode aus der Library (läuft bei jedem Bauen) |
| `build.bat`, `run.ps1` | Bauen und Starten |

Benutzt ein Sketch eine weitere `systemlib`-Funktion, muss sie in `systemlib.h` hier ergänzt werden.
