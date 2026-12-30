# Lib-Changelog (Claude)

Alle Änderungen von Claude an `lib/`, für die Taktiken in `test/` und für `src/main.cpp`.
Einträge 1–4 auf Branch `AI/fable` (ab 12.11.2026), ab 5 auf `MainProgramm`.

## Geändert

### 1. `lib/systemlib/systemlib.cpp` — Build-Fehler behoben (2 Vorwärtsdeklarationen)

Die Datei ließ sich auf dem Branch nicht kompilieren, auch nicht mit `test/main.cpp`:

```
systemlib.cpp:113: error: 'buildBallLut' was not declared in this scope
systemlib.cpp:823: error: 'swValid' was not declared in this scope
```

Beide Namen werden weiter oben benutzt, als sie definiert sind.

- Nach den Instanzen (`CamC Cam1; CamC Cam2;`) eingefügt: `static void buildBallLut();`
- `static bool swValid = false;` von vor `readExpanders()` an dieselbe Stelle nach oben verschoben.

Kein Verhalten geändert, nur die Reihenfolge der Deklarationen.

### 2. `lib/pathfinding/library.json` — neu: Test-Gewichtskarten vom Build ausgeschlossen

Im Ordner liegen drei Dateien, die alle `field`, `Ball` und `robot` definieren:
`weights.cpp`, `weights-firstTest.cpp`, `weights-scndTest.cpp`. PlatformIO packt alle drei in
`libpathfinding.a`, der Linker nimmt die erste — das war **`weights-firstTest.cpp`**.
Nachgeprüft an der fertigen `firmware.elf` (`Ball` = `64 00 00 00 …`, also `{100}` aus der Testdatei).

Folge: Die Ball-Maske war leer. `moveToPointAvoid()` hat den Ball nicht als Hindernis gesehen und
zusätzlich die Feldgewichte in einem 64 × 64 cm großen Quadrat um den Ball auf 0 gesetzt.
Das passt zur Frage im Commit `07507ec` („kannst du kontrollieren ob das pathfinding wirklich lief?“).

Die neue `library.json` schließt die beiden Testdateien per `srcFilter` aus. Die Dateien selbst sind
unverändert. Nach der Änderung beginnt `Ball` in der `firmware.elf` mit `45 45 45 …` (= 69, aus `weights.cpp`).

Zum Zurücknehmen reicht es, `lib/pathfinding/library.json` zu löschen.

### 3. PDS-Konfiguration neu geordnet (12.11.2026)

Auftrag: alle Sensordaten sauber in den Ansichten des PDS Monitors, Konfiguration im Teensy-Code verankert.

- **neu `lib/PDS/pds_channels.h`** — der Kanalplan (`PDS_CH_*`). `setupPDS()` und `channel_config.h`
  benutzen nur noch diese Namen.
- **`lib/PDS/channel_config.h`** — neu aufgebaut: fünf Ansichten (Main-Platine, Linie, IR-Ring,
  SwitchBoard, Spielfeld), Bausteine als Makros (`PDS_TEXT`, `PDS_RING`, `PDS_PUNKTE`, …).
  Parameter und Joystick unverändert.
- **`lib/systemlib/systemlib.cpp` / `.h`**
  - `setupPDS()` neu geschrieben. Vorher waren die Kanäle 24–28 doppelt belegt (`Motor_*` Dir_real
    lag auf `Zyklus_zu_lang`, `Sensoren_aus`, `Sensoren_aus_ESP`; `Start` auf 28) und vier Namen
    doppelt vergeben. Jetzt 137 Kanäle, jeder einmal.
  - neu `updatePDS()` + `struct PdsMirror pds`: Werte nur für die Anzeige (Sollwert mit Vorzeichen,
    Chiptemperatur, `ROBO_ID`, Lichtschranke, SWITCH1/BUTTON1, Feldkoordinaten im Querformat).
    Aufruf in `readSensors()` direkt vor `PDS.update()`.
  - IR-Rohwerte und TSSP werden **nur im Test-Modus** alle `PDS_IR_RAW_PERIOD_MS` (50 ms) gelesen.
    `readIR()` selbst ist unverändert.
  - SWITCH1/BUTTON1: ein zusätzlicher Lesezugriff auf den Motor-Expander IC7 alle 100 ms, nur im Test-Modus.
- **`lib/include/params.h`** — `DPDS_Mode` ist jetzt per `-DDPDS_Mode=…` überschreibbar (`#ifndef`).
  Der Standard bleibt `D_Mode_Game`.
- **`platformio.ini`** — `PDS_AUTO_CHANNEL_BASE` 32 → 140, `PDS_MAX_UNITS` 48 → 64.
- **`test/MotorControll_Test.cpp`** — die Schleife `PDS.Channel(50 + i, line_array[i])` entfällt,
  die Kanäle bindet jetzt `setupPDS()`.

Im Game-Modus ändert sich nichts: alles davon steht hinter `#if DPDS_Mode == D_Mode_Test`.
`PDS.cpp`, `PDS.h` und `params_PDS.h` sind unverändert (weiter synchron mit `Robotic_PDS`).

Die Gegenstelle im Monitor (Overlay-Arten `textring`/`textpts`/`group`, Textstil, Teensy-Vorrang beim
Start) liegt im Repository `Robotic_PDS`, Branch `koalas/pds-ansichten`. Ohne diesen Stand zeigt die GUI
die Ring-/Punkt-Overlays und die Ansichtsnamen nicht an.

### 4. `lib/systemlib/systemlib.h` — neuer Getter `giveRCJDisable()` (13.11.2026)

Für `test/claude_Fable_custom_tactics.cpp`. Die Taktik unterscheidet „RCJ-Modul steckt und ist
aktiv“ von „steckt, aber per Schiebeschalter abgeschaltet“. `RCJ_Disable` war privat und nur
indirekt über `giveStart()` sichtbar.

```cpp
bool giveRCJDisable(void) const { return RCJ_Disable; };
```

Eine Zeile, kein Verhalten geändert.

### 5. `lib/ConfigMenu/` — neue Library (17.11.2026, Branch `MainProgramm`)

Das Config-System aus `src/main.cpp` ist in eine eigene Library gewandert: Button 3 schaltet
Configs durch und verstellt sie (Speed, Dribbler an/aus), die Anzeige läuft über die NeoPixel.
Beschreibung in `lib/ConfigMenu/ConfigMenu.md`. Andere Libraries sind dafür nicht geändert.

### 6. `lib/systemlib/systemlib.cpp` — Taster-Statuscodes wurden mehrfach gemeldet (17.11.2026, Branch `MainProgramm`)

Bei `SYS_SWITCHBOARD_ON_ESP 0` ist `readExpanders()` zwischen zwei Lesezugriffen (alle
`EXP_READ_PERIOD_MS` = 50 ms) mit `return` ausgestiegen, also auch vor `BTNx.update()`. Ein
`fancy_CLICKED`/`DOUBLE_CLICK`/`LONG_PRESS` blieb dadurch bis zu 50 ms in `fancyBTNstates`
stehen, und der Sketch hat es in jedem Schleifendurchlauf erneut gesehen (ConfigMenu: ein Klick ⇒
viele `next()`, mit 2 Configs zufälliges Ergebnis).

Jetzt wird nur der I2C-Zugriff gedrosselt, das Entpacken und `BTNx.update()` laufen jeden Zyklus.
Jeder Statuscode erscheint damit für genau einen Zyklus. Der ESP-Pfad (`SYS_SWITCHBOARD_ON_ESP 1`)
ist unverändert, der hatte das Problem nicht.

### 7. `lib/systemlib/systemlib.cpp` — fancyBTN-Schwellen an die Abfragezeit angepasst (17.11.2026, Branch `MainProgramm`)

Vorher `fancyBTN(50, 4, 8, false)`: Doppelklick-Fenster 100 ms = nur 2 Leseperioden, Entprellung
8 ms (wirkungslos, weil der Eingang nur alle 50 ms gelesen wird). Ein einmal mitgelesenes Prellen
beim Klick wurde so zum Doppelklick.

Jetzt aus `EXP_READ_PERIOD_MS` abgeleitet (Define dafür nach oben zu den Instanzen verschoben):
Doppelklick-Fenster 5 Perioden (250 ms), Entprellung Periode + 10 ms (60 ms), Long-Press 2 s
(unverändert). Ergibt `fancyBTN(125, 4, 60, false)`. Ein einfacher Klick wird dadurch 250 ms nach
dem Loslassen gemeldet statt nach 100 ms.

Nachtrag (17.11.2026): Doppelklick vergebender gemacht. Fenster 8 Perioden (400 ms), Entprellung
Periode − 10 ms (40 ms), damit auch ein Loslassen zählt, das nur bei einer Abfrage zu sehen war.
Ergibt `fancyBTN(200, 4, 40, false)`. Einfacher Klick kommt jetzt 400 ms nach dem Loslassen.

Nachtrag 2 (17.11.2026): Long-Press von 2 s auf 1,5 s. Ergibt `fancyBTN(200, 3, 40, false)`.

### 8. `lib/systemlib/` — Ballposition korrigiert, Getter `giveBallX/Y()` (25.11.2026, Branch `MainProgramm`)

- `readIR()`: `Ball_Position` rechnet jetzt wie vorher nur die PDS-Feldansicht: 0° = Spielrichtung (+Y),
  `X = Position.X - d*sin(a)`, `Y = Position.Y + d*cos(a)`, `d = IR_Distance * PDS_BALL_DIST_TO_CM` (mm -> cm),
  Vorzeichen über `PDS_BALL_ANGLE_SIGN`. Annahmen weiterhin am Roboter prüfen.
  `Position` stammt dabei vom letzten Zyklus (wird in `update()` erst nach `readIR()` gesetzt).
- `updatePDS()`: Feldansicht nimmt jetzt `Ball_Position` statt eigener Rechnung (gleiches Ergebnis).
- `systemlib.h`: neu `giveBallX()`, `giveBallY()` [cm, Feld-KS wie `Position`] und `giveBallPosValid()`
  (Ball gesehen und Roboterposition X/Y gültig).

### 9. `lib/Utils/` — neue Funktion `Util.DirOf(dx, dy)` (28.11.2026, Branch `MainProgramm`)

- `Utils.h`/`Utils.cpp`: `float DirOf(float dx, float dy)` = `atan2f(-dx, dy)` in Grad, ±180°.
  Konvention wie Heading/Ballwinkel: 0° = +Y, positiv = links. Entspricht `dirOf()` aus den Taktik-Sketches.
- `Utils.md`: Abschnitt zu `DirOf` ergänzt. Bestehende Funktionen unverändert.

### 10. `lib/comProtokoll/` + `lib/systemlib/` — Akkuspannung im DataSync (28.11.2026, Branch `MainProgramm`)

- `comProtokoll.h`/`.cpp`: neu `BatteryVoltage` (ID 30, `SYNC_SEND`, Schwelle 0,05 V) und
  `BatteryVoltage2` (ID 31, `SYNC_RECEIVE`) = Akkuspannung des anderen Roboters, in V.
- `systemlib.cpp` `update()`: `datasync.BatteryVoltage = Akku_V`. Im Game-Modus wurde `Akku_V` bisher nie
  gelesen; dort jetzt INA219 Main alle 100 ms (über `timer.power`, mit `gIna`-Guard). Test-Modus unverändert.
- **Gegenstelle auf dem ESP fehlt noch:** ID 30 empfangen und an den anderen Roboter weitergeben,
  dessen Wert als ID 31 an den Teensy senden. Bis dahin bleibt `BatteryVoltage2` 0.

### 11. `lib/systemlib/` + `lib/comProtokoll/` — A*-Pfadlänge zum Ball (28.11.2026, Branch `MainProgramm`)

Für die Rollenwahl in `src/main.cpp` (`checkRole()`).

- neu `giveBallPathCm()`: Länge des A*-Wegs Roboter -> Ball [cm], Partner (`datasync.PositionX2/Y2`,
  wenn `espCon`) als Hindernis, -1 = Ball oder Position unbekannt. Kein Weg -> Luftlinie.
- `updateBallPath()` läuft in `readSensors()`, höchstens alle `BP_PERIOD_MS` (100 ms) eine neue Suche,
  je Zyklus höchstens `PF_SLICE_US`. Sie teilt sich den Pathfinder mit `moveToPointAvoid()`: startet nur,
  wenn die Fahrplanung nicht sucht, und wird von einer neuen Fahrplanung abgebrochen (`startPlan()`,
  `resetPathPlan()` setzen `bp.searching = false`). Plant die Fahrt dauernd neu (Ziel ändert sich jeden
  Zyklus), kommt die Ball-Suche nicht dran und der letzte Wert bleibt stehen.
- DataSync: `BallPath` (ID 32, `SYNC_SEND`, Schwelle 1 cm), `BallPath2` (ID 33, `SYNC_RECEIVE`).
  ESP-Gegenstelle fehlt noch (wie bei 30/31).
- `readSensors()` setzt `datasync.Strategie` nicht mehr auf 0 — das macht jetzt der Sketch (Rolle).

### 12. `lib/comProtokoll/Serialsync.h` — `MAX_VARS` 32 -> 40 (28.11.2026, Branch `MainProgramm`)

- Mit ID 33 waren 33 Variablen angemeldet, `reg()` lehnte die 33. (`BallPath2`) still ab -> blieb immer 0,
  der Partner galt in `checkRole()` als direkt am Ball. Jetzt Platz für 40.
- Auf dem ESP muss `MAX_VARS` ebenfalls >= Anzahl der dort angemeldeten Variablen sein.

### 13. `lib/systemlib/` + `lib/include/params.h` + `lib/comProtokoll/` — `giveHasBall()` korrigiert, Teamball vom Partner (28.11.2026, Branch `MainProgramm`)

- **`giveHasBall()` (`systemlib.h`)**, zwei Fehler behoben:
  - Nahm `IR_Angle`, den Winkel im Feld (Roh + Heading). „Hat Ball“ galt nur bei Heading ±10°. Folge in
    `src/main.cpp`: Wandschuss konnte nie auslösen (eingedreht auf `soll` = Ball nicht mehr bei 0°),
    der Angreifer pendelte zwischen `AAAAANGRIFF` und `BALLANFAHRT`. Jetzt `Util.AMap(IR_rawAngle)`, relativ zum Roboter.
  - Ohne Ball ist `IR_Distance = 0 < IR_DISTANCE_SCHWELLE` -> mit altem Winkel „hat Ball“. Jetzt zusätzlich
    `IR_rawDistance > IR_BALL_SEEN_RAW`. Betrifft auch `datasync.hasBall` (Rollenwahl beim Partner) und PDS-Kanal 49.
- **`params.h`**: neu `IR_BALL_SEEN_RAW 25` (vorher feste 25 in `readIR()`, dort jetzt die Konstante) und
  `HAS_BALL_ANGLE 10.0f`. Werte unverändert.
- **Teamball**: neu `updateTeamBall()` (läuft in `readSensors()` nach dem Senden) und die Getter
  `giveTeamBallValid()`, `giveTeamBallX/Y()`, `giveTeamBallFromPartner()`, `giveTeamBallDir()`.
  Eigener Ball gültig -> der; sonst `BallPositionX2/Y2`, wenn `givePartnerLinked()`, `BallPath2 >= 0` (der Partner
  setzt -1, sobald sein Ball oder seine Position ungültig ist) und die eigene Position gültig ist.
  `giveTeamBallDir()` = Feldwinkel zum Ball: eigener Ball `IR_Angle`, Partnerball `Util.DirOf()` aus den Positionen.
  An den Partner geht weiter nur der **eigene** Ball, sonst würden sich die Roboter einen alten Ball zuspiegeln.
- **`givePartnerLinked()`** = `datasync.isConnected() && datasync.espCon`. Ohne Teensy-ESP-Link bleiben alle
  `*2`-Werte inkl. `espCon` stehen. `updateBallPath()` nimmt den Partner jetzt nur damit als Hindernis (vorher nur `espCon`).
- **`comProtokoll.h`**: `BallPath2` startet mit -1 statt 0. Solange der ESP ID 32 -> 33 nicht weitergibt (siehe 11.),
  galt der Partner sonst als „Ball gesehen, Pfad 0 cm“ — im Teamball und in `checkRole()`.
- **Voraussetzung auf dem ESP**: `BallPath` (32 -> 33) und `BallPositionX/Y` (21/22 -> 25/26) weitergeben.
  Ohne 32 -> 33 wird der Partnerball nie benutzt.

## Nicht geändert, aber aufgefallen

Die Taktik-Sketches in `test/` umgehen diese Punkte selbst. Was inzwischen in der Library behoben ist, steht in der Tabelle mit „behoben“.

| Stelle | Beobachtung | Was die Taktiken stattdessen tun |
|---|---|---|
| `readSensors()` ruft `updateArray()` auf | Solange das Punkt-Array des Pathfinders läuft, überschreibt es jeden direkten Motorbefehl aus dem Sketch, bevor `updateMotors()` ihn ausgibt. | Vor jeder direkten Fahrt `resetPathPlan()` (`leavePathMode()`). |
| `moveToPointAvoid()` | Jedes geänderte Ziel oder Tempo verwirft die laufende A*-Suche. Ein Ziel, das sich jeden Zyklus ändert (rollender Ball), bekommt nie einen Weg. | Ziel nur ab 6 cm Änderung neu setzen, Tempo in 3 festen Stufen. |
| Ball-Maske in `weights.cpp` | Der gesperrte Bereich um den Ball ist ±6 cm breit, der Roboter hat 11 cm Radius. Ein Weg „außen herum“ streift den Ball. | Näher als 38 cm am Ball wird ohne A* nach IR-Winkel umkreist. |
| `giveBallDistance()` | Wert ist 0, wenn kein Ball da ist **und** wenn er sehr nah ist (Rohwert über der Tabelle). Die Einheit ist dem Fit nach Millimeter. | Sichtbarkeit über `giveRawBallDistance() > 25`, Umrechnung `IR_DIST_TO_CM = 0.1`. |
| `giveHasBall()` (behoben, siehe 13.) | War: benutzt `IR_Angle`, das ist der Winkel im Feld (Roh + Heading). Stimmt nur bei Heading 0. | Eigene Prüfung mit dem Winkel relativ zum Roboter. |
| `readIR()` → `Ball_Position` (behoben, siehe 8.) | War: `X = cos`, `Y = sin`, Millimeter auf Zentimeter addiert, privat ohne Getter. | Ballposition wird im Sketch berechnet. |
| `updateLine()` (behoben, jetzt `lib/LineDetector`) | War: `LineWinkel` `int8_t` (±127), `line_depth` `uint16_t`, `LineDepth = line_array[0]`, `mitte1`/`mitte2` immer `mitte2`, Einzelsensor-Zweig mit 32 statt 48 Sensoren. Jetzt: `int16_t`, Tiefe 0…1 aus Sensorgeometrie, Winkel per Vektorsumme zur Linie. | `line_bool_array[48]` wird direkt ausgewertet. |
| `params.h` `LineSensorSchwelle` (nicht mehr benutzt) | War: alle 48 Schwellen fest 3000. Jetzt dynamische Schwellen je Sensor (Start: keine Linie angenommen). | Ein Sensor, der länger als 3 s dauernd anspricht, wird ignoriert. |
| `test/main.cpp` | Ruft `PDS.track()`/`PDS.log()` auf, im `D_Mode_Game` wird `PDS.init()` aber nicht ausgeführt. | Die Taktiken benutzen PDS nicht. |
| Kein Kicker in `systemlib` | `KICKER_PORT` wird nur auf LOW gesetzt. | Schussimpuls im Sketch (`kick()`/`kickerUpdate()`), nicht blockierend. |

### 14. `lib/Move/` + `lib/systemlib/` — Drehprofile Instant/Slow für die Drehregelung

Zwei Profile fürs Drehen: **Instant** (wie bisher) und **Slow** für die ruhige Drehung in der Ecke
zum Tor. Umschaltung als Bool direkt nach dem Andrehwinkel in den Move-Funktionen.

- `moveDir()`, `moveToPoint()` (beide Varianten) und `movePath()`: neuer letzter Parameter
  `bool Slow = false` nach dem Andrehwinkel. `ArrayPoint` hat dafür das Feld `bool Slow`
  (hinten angehängt, bestehende Initialisierungen bleiben gültig); Punkt-Array und `movePath()`
  reichen das Profil durch.
- `move.hooks.setHeadingRad` hat jetzt einen zweiten Parameter; `systemlib::setHeading(Heading, Slow)`
  merkt sich das Profil, `giveHeadingController()` liefert den Ausgang des passenden Profils.
- `setupHeadingController()` baut jetzt zwei Regler vom aktiven Typ (PID/ADRC): Instant + Slow.
  `updateHeadingController()` rechnet beide parallel und wählt per Flag. Beide werden zusammen
  zurückgesetzt (`resetHeadingController()`), bei ungültigem BNO beide auf 0.
- Slow-Konfig wird aus der Instant-Konfig abgeleitet: ADRC `wc 15 → 6`, `wo 80 → 30`;
  PID `Kp 0.2 → 0.08`; beide `outputRateLimit 6 → 3`. Per Build-Flag überschreibbar:
  `HEADING_SLOW_WC`, `HEADING_SLOW_WO`, `HEADING_SLOW_KP`, `HEADING_SLOW_RATE`.
- `setHeadingControllerConfig()` setzt jetzt auch die Slow-Regler auf `cfgASlow`/`cfgPSlow`.
- Doku: `lib/Move/Bewegungsfunktionen.md` (Abschnitte 4, 6, 7).

Beispiel: `Robot.moveToPoint(x, y, SPattern_Linear, 60, 20, sollWinkel, true);` — weglassen oder
`false` = Instant wie bisher. Auf dem Roboter noch nicht erprobt, die Slow-Werte sind Startpunkte.

### 15. `lib/systemlib/` — ADRC statt PID als Standard beim Heading-Regler

`setupHeadingController()` baut jetzt standardmäßig den ADRC (`useADRC = true`); den PID erreicht man
weiterhin über `setupHeadingController(false)`. Die Instant/Slow-Profile (siehe 14.) laufen dann als zwei
ADRCs: Instant mit `wc 15 / wo 80`, Slow mit `wc 6 / wo 30`, Stellrate je 6 / 3.

### 16. `lib/include/enum.h` — Rad-Zuordnung der Motortreiber korrigiert (04.12.2026)

Neue Zuordnung Rad -> ESCON-Modul (Motortreiber-Position):
`MO1 = VL`, `MO2 = HL`, `MO3 = VR`, `MO4 = HR` (vorher `MO1 = VR`, `MO2 = HR`, `MO3 = HL`, `MO4 = VL`).

Je Rad zusammen getauscht: PWM-Pin, Expanderbits (EN/DIR/STOP) und ADC-Kanäle (RPM/CUR).
Die Belegung je MOx ist gegen den Main-Schaltplan V2.0 geprüft und unverändert:

| MOx | Rad | PWM | Expander | Bits EN/DIR/STOP | ADC CUR/RPM |
|---|---|---|---|---|---|
| MO1 | VL | 3 | IC9 0x22 P0–P2 | 0 / 1 / 2 | IN0 / IN1 |
| MO2 | HL | 4 | IC9 0x22 P3–P5 | 3 / 4 / 5 | IN2 / IN3 |
| MO3 | VR | 5 | IC7 0x20 P0–P2 | 8 / 9 / 10 | IN4 / IN5 |
| MO4 | HR | 6 | IC7 0x20 P3–P5 | 11 / 12 / 13 | IN6 / IN7 |

`MotorXX_ID` sind reine Kennungen ohne Hardware-Wirkung; jetzt `ID = MOx - 1` (VL 0, HL 1, VR 2, HR 3, DR 4).


### 17. `lib/systemlib/`, `lib/ADC108S102/`, `lib/Move/` — Debug-Ausgaben entfernt (29.12.2026)

- MISO-Bustest samt Kanal `MISO_Status` und die `IC10 IN…`-Rohbits (alle 5 s, nur Test-Modus) entfernt,
  dazu die nur dafür genutzten `readDeselected()` / `getLastRaw()`. Der Fix bleibt: `updateMotors()` parkt
  den Linien-Decoder weiter per `deselect()`.
- Radar-Status wird nicht mehr alle 5 s wiederholt, sondern nur bei Änderung und nach einem Link-Wechsel.
- Auskommentierte `Serial.print`-Blöcke in `updateMotors()` und `setOmniWheelDir()` gelöscht.

### 18. `lib/systemlib/` — INA219-Abfrage auf 100 ms, Energiemessung repariert (29.12.2026)

- Test-Modus: INA219-Abfrage alle 100 ms statt alle 5 ms (I2C-Zeit). Der 6-Werte-Mittelwert in
  `giveMotorCurrent()` umfasst damit rund 0,6 s statt 30 ms.
- `Energy` blieb immer 0, weil `timer.power / 1000` eine Ganzzahldivision war. Jetzt
  `Leistung [W] * ms / 3600000` = Wh, wie in `systemlib.h` dokumentiert.

### 19. `lib/systemlib/`, `lib/Cam/`, `lib/include/params.h` — Fehler, Warnungen und Infos im PDS-Logbuch (29.12.2026)

- Neu `systemlib::updateDiagnose()` (nur Test-Modus) und `DiagMeldung.h` (Entprellung, Wiederholung).
  Ausgefallene Sensoren alle 5 s als Fehler, unplausible Werte alle 10 s als Warnung, Telemetrie alle 10 s
  als Info. Ersetzt die bisherigen Meldungen zu ESP-Link und Radar. Übersicht: `docs/PDS_Belegung.md`.
- `CamC`: neu `everReceived()` / `isAlive()`. Auch die Zeile `N` (kein Tor) zählt als Lebenszeichen.
- `Energy` zählt nur bei gültiger Akkuspannung (ein fehlender INA219 meldet -100 V).
