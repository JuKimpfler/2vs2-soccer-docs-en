# SensorGuard

Schaltet bei zu langem Zyklus **nur den Sensor ab, der ihn verursacht** (Radar, BNO055, IR-Ring,
Expander, ESP-NOW, ...). Motoren werden nie angefasst. Gleiche Header-Datei auf Teensy und ESP32.

## Ablauf

1. Jeder Zugriff wird vermessen: `if (g.allow()) { g.begin(); ...lesen...; g.end(ok); }`
2. Am Zyklusende: `hub.endCycle(zyklus_us)`. Nur wenn `zyklus_us > CYCLE_WARN_US` (10 ms) wird gesucht:
   - Sensor hat sein eigenes Budget (`SG_BUDGET_*_US`) überschritten → **Strike**
   - Kein Sensor über Budget, aber einer braucht ≥ 25 % des Zyklus → **Strike** (Verdacht)
   - Ein normaler, schneller Zugriff setzt die Strikes auf 0 (ein Ausreißer schaltet nichts ab).
3. 3 Strikes in Folge → dieser Sensor ist **aus**, `allow()` liefert `false`. Alle anderen laufen weiter
   (bei 4 Radaren nur der nicht gefundene).
4. **Wiederanlauf:** nach `SG_RETRY_MS` (2 s), dann 4, 8, 16, … bis `SG_RETRY_MAX_MS` (30 s) ein Versuch.
   Klappt er (ok und schnell, bei `setup=true` nur ok), ist der Sensor wieder an.
   Ein Versuch an einem weiter fehlenden Sensor kostet Bus-Timeout → `setSensorProbes(false)` sperrt
   Versuche (z. B. während des Spiels).

## Bits (`params.h`)

| Seite | Bit | Sensor |
|---|---|---|
| ESP (`Sensor_Mask`, ID 18 → Teensy-PDS 28) | 0–3 | Radar 0–3 |
| | 4 / 5 / 6 | BNO055 / SwitchBoard / ESP-NOW |
| Teensy (PDS 27) | 0 / 1 / 2 / 3 | IR / Linie (SPI-ADC) / Expander (nur I2C-Pfad) / INA219 |

## Verhalten bei abgeschaltetem Sensor

| Sensor | Ersatz |
|---|---|
| Radar *n* | `isCon = false` für diesen Sensor, Position nutzt nur die übrigen |
| BNO055 | ESP hält den alten Winkel; Teensy erkennt `BNO_Valid = false`, Heading-Regler gibt 0 aus (kein Weiterdrehen auf altem Winkel), danach Reset |
| SwitchBoard (ESP) | meldet „ungültig“ → bisheriger Kill-Schalter-Schutz des Teensy (`SW_FAILSAFE_KILL`) greift wie vorher, **unabhängig vom SensorGuard** |
| IR-Ring | Ball nicht gesehen (`IR_Distance = 0`) |
| Linie | keine Linie erkannt |
| Expander / INA219 | letzte Werte bleiben stehen |
| ESP-NOW | Verbindung verworfen, Link wird nicht mehr bedient |

## Grenzen

Erkannt werden nur Sensoren, die **Zeit kosten** (Bus-Timeout, blockierende Einrichtung). Ein Sensor, der
sofort Müll liefert (SPI-ADC ohne Platine) löst nichts aus. Die Budgets (`SG_BUDGET_*_US`) sind
Startwerte und sollten mit `printCycleStats` an der echten Hardware geprüft werden.
