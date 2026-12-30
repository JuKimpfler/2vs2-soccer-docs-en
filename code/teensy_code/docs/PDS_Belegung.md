# PDS – Kanalbelegung und Ansichten

Gegenstelle ist der [Power Debug Monitor](../lib/PDS/README.md) auf dem
RPi 5 / PC. Der Teensy schickt **200 Kanäle mit 100 Hz** raus und empfängt
**50 Floats + 50 Bools + 5 Fast-Floats** zurück.

> PDS läuft nur im Test-Modus. In [`params.h`](../lib/include/params.h) steht
> `DPDS_Mode` auf `D_Mode_Test`; zum Ausschalten dort auf `D_Mode_Game`
> stellen oder in `platformio.ini` `-DDPDS_Mode=D_Mode_Game` setzen.

## Wo steht was?

| Was | Datei |
|---|---|
| Kanalnummern (`PDS_CH_*`) | [`lib/PDS/pds_channels.h`](../lib/PDS/pds_channels.h) |
| Werte an Kanäle binden | `systemlib::setupPDS()` / `updatePDS()` in [`systemlib.cpp`](../lib/systemlib/systemlib.cpp) |
| Ansichten, Parameter, Einstellungen der GUI | [`lib/PDS/channel_config.h`](../lib/PDS/channel_config.h) |

In `setupPDS()` und `channel_config.h` steht nie eine nackte Kanalnummer, beide
benutzen die Namen aus `pds_channels.h`. Wer einen Kanal verschiebt, ändert
nur diese eine Datei.

Die Bibliothek selbst (`PDS.cpp`, `PDS.h`, `params_PDS.h`) ist eine Kopie aus
dem Repository `Robotic_PDS` und wird mit `python tools/sync_pds.py`
aktualisiert. `channel_config.h` und `pds_channels.h` gehören dem Roboter und
werden dabei nicht angefasst.

**Beim Start der GUI gewinnt immer der Teensy:** der erste Deskriptor nach
dem Start ersetzt, was auf dem Rechner gespeichert ist – auch von Hand im
Editor verschobene Overlays. Was bleiben soll, gehört in `channel_config.h`.

---

## Kanalplan

| Bereich | Inhalt |
|---|---|
| **0 – 15** | System, Versorgung, Ball |
| **16 – 19** | Feldposition |
| **20 – 35** | Motoren (Ist, Soll, Strom), Schalter der Main-Platine |
| **36 – 49** | Kameras, Lichtschranke, Linie (Ergebnis), Feldansicht |
| **50 – 97** | Liniensensoren 1 – 48 (98/99 Reserve) |
| **100 – 115** | IR-Ring, Rohwerte 1 – 16 |
| **116 – 123** | IR-Ring, TSSP 1 – 8 |
| **124 – 138** | SwitchBoard |
| **140 – 155** | Radar (Werte kommen per SerialSync vom ESP32) |
| **156 – 167** | Motor-Diagnose: ESCON-Rohspannungen, Ist-Richtung |
| **168 – 193** | der Sketch: `PDS.plot()` / `PDS.track()` |
| 194 – 199 | `PDS.enableSelfDiagnostics()`, falls benutzt |

Dass der Sketch erst bei 168 anfängt, macht `-DPDS_AUTO_CHANNEL_BASE=168` in
[`platformio.ini`](../platformio.ini). Ein kleinerer Wert bricht den Build ab
(`static_assert` vor `setupPDS()`).

### System, Versorgung, Position

| Kanal | Name | Einheit | Quelle |
|---|---|---|---|
| `0` | Timer | s | Laufzeit seit Start |
| `1` | Akku_V | V | INA219 Akku, 10 Hz nachgeführt |
| `2` | Akku_I | mA | |
| `3` | Motor_V | V | INA219 VMOT |
| `4` | Motor_I | mA | |
| `5` | Heading | ° | `BNO_OrbitDir` (BNO055 am ESP32) |
| `6` | CPU_Temp | °C | Chiptemperatur des Teensy |
| `7` | ESP_Link | 0/1 | `datasync.isConnected()` |
| `8` | Ball_Winkel | ° | `IR_Angle` (feldbezogen) |
| `9` | Zykluszeit | ms | read → read |
| `10` | Zykluszeit_us | us | |
| `11` | Ball_Dist | – | `IR_Distance`, 0 = kein Ball |
| `12` | Zyklus_zu_lang | – | Zähler: Zyklen > `CYCLE_WARN_US` |
| `13` | Sensoren_aus | – | SensorGuard Teensy: Bit 0 IR, 1 Linie, 2 Expander, 3 INA219 |
| `14` | Sensoren_aus_ESP | – | SensorGuard ESP: Bit 0–3 Radar, 4 BNO, 5 SwitchBoard, 6 Link |
| `15` | ESP_Zyklus | us | Zykluszeit des ESP32 |
| `16` | Pos_X | cm | 0 … 182, links → rechts |
| `17` | Pos_Y | cm | 0 … 243, eigenes Tor → gegnerisches |
| `18` | Pos_Guete | – | 0 … 1 |
| `19` | Pos_AmTor | 0/1 | |

### Motoren und Main-Platine

| Kanal | Name | Einheit | Quelle |
|---|---|---|---|
| `20`–`23` | Motor_Ist_VL / VR / HL / HR | % | `MoData*.Speed_real` (ESCON-Rückmeldung) / `PDS_MOTOR_IST_FULLSCALE` × 100 |
| `24`–`27` | Motor_Soll_VL / VR / HL / HR | % | Sollwert **mit Vorzeichen** (+ = `Dir` true) |
| `28` | Dribbler_Soll | % | |
| `29` | Motoren_gesperrt | 0/1 | Kill-Schalter oder SwitchBoard ungültig |
| `30` | Main_SW1 | 0/1 | SWITCH1, Motor-Expander IC7 P6 |
| `31` | Main_BTN1 | 0/1 | BUTTON1, Motor-Expander IC7 P7 |
| `32`–`35` | Motor_Strom_VL / VR / HL / HR | – | `MoData*.Current` |
| `36` | Cam1_Winkel | ° | |
| `37` | Cam2_Winkel | ° | |
| `38` | Lichtschranke | – | ADC-Rohwert `LDR_IN` |
| `39` | Robo_ID | 0/1 | Pin `ROBO_ID` |

### Linie, Ball, Feldansicht

| Kanal | Name | Einheit | Quelle |
|---|---|---|---|
| `40` | Linie_Winkel | ° | `LineWinkel` |
| `41` | Linie_Tiefe | – | `LineDepth` |
| `42` | Linie_erkannt | 0/1 | `LinePresent` |
| `43` | Ball_Roh_Winkel | ° | `IR_rawAngle` (roboterbezogen) |
| `44` | Ball_Roh_Dist | – | `IR_rawDistance` |
| `45` / `46` | Feld_Robo_X / _Y | cm | Roboter in Bildschirm-Koordinaten der Feldansicht |
| `47` / `48` | Feld_Ball_X / _Y | cm | Ball, NaN solange keiner gesehen wird |
| `49` | Hat_Ball | 0/1 | `giveHasBall()` |
| `50`–`97` | L1 … L48 | – | `line_array[0…47]`, ADC-Rohwerte |
| `100`–`115` | IR1 … IR16 | – | `IR_rawSensorData[]` |
| `116`–`123` | TSSP1 … TSSP8 | 0/1 | `IR_TSSP[]` |

**Anordnung der Sensoren**

* Linie: L1 sitzt mittig oben, danach im Uhrzeigersinn, 7,5° je Sensor.
  Die Platine hat 6 ADCs × 8 Kanäle = **48** Sensoren.
* IR-Ring: IR1 sitzt rechts neben „mittig oben" (11,25°), danach im
  Uhrzeigersinn, 22,5° je Sensor.

**IR-Rohwerte kosten Zeit.** Im Spiel liest `readIR()` nur Winkel und Abstand.
Die 16 Rohwerte und die 8 TSSP holt `updatePDS()` nur im Test-Modus, alle
`PDS_IR_RAW_PERIOD_MS` (Standard 50 ms, rund 0,5 ms je Abruf). Mit
`-DPDS_IR_RAW_PERIOD_MS=0` bleiben die Kanäle auf 0.

**Feldansicht.** Die GUI zeichnet im Querformat (x nach rechts, y nach oben),
der Roboter rechnet im Hochformat. `updatePDS()` rechnet um:
`Feld_X = Pos_Y`, `Feld_Y = 182 − Pos_X`. Die Ballposition wird dort nur für
die Anzeige aus `IR_Angle` und `IR_Distance` gerechnet, mit denselben Annahmen
wie in den Taktiken (Abstand in mm, positiver Winkel = links). Stimmt das am
Roboter nicht: `PDS_BALL_DIST_TO_CM` / `PDS_BALL_ANGLE_SIGN` in `systemlib.cpp`.

### SwitchBoard

| Kanal | Name | Quelle |
|---|---|---|
| `124` | Start | Kippschalter START |
| `125`–`129` | SW1 … SW5 | Schiebeschalter |
| `130`–`134` | BTN1 … BTN5 | fancyBTN-Statuscode, 0 = losgelassen |
| `135` | RCJ | Startsignal des RCJ-Moduls |
| `136` | RCJ_erkannt | RCJ-Modul steckt |
| `137` | RCJ_Disable | Schiebeschalter „Disable" |
| `138` | SW_gueltig | SwitchBoard-Daten gültig (ESP-Link steht) |

### Radar

Die vier XM125-Sensoren hängen am ESP32. Ihre Messwerte kommen per SerialSync
(IDs 34–49, `lib/comProtokoll` auf beiden Controllern) an den Teensy und liegen
einzeln auf eigenen Kanälen. Je Sensor vier Kanäle; die Reihenfolge der Sensoren
ist wie `RadarPos` in `lib/RadarArray` auf dem ESP: Vo (vorne), Re (rechts),
Hi (hinten), Li (links).

| Kanal | Name | Einheit | Quelle |
|---|---|---|---|
| `140`–`143` | Radar_Dist_Vo … _Li | Counts | `Radar[pos].Dist`, Peak 0, gefiltert (kein mm, siehe lib/XM125) |
| `144`–`147` | Radar_Staerke_Vo … _Li | mdB | `Radar[pos].Strenght`, Signalstärke von Peak 0 |
| `148`–`151` | Radar_Peaks_Vo … _Li | – | `Radar[pos].Peaks`, 0 = nichts gesehen |
| `152`–`155` | Radar_OK_Vo … _Li | 0/1 | `Radar[pos].isCon`, Sensor antwortet und ist konfiguriert |

Die Tabelle „Radar (ESP)" hängt in der Main-Ansicht (`channel_config.h`);
gebunden werden die Kanäle in `systemlib::setupPDS()`.

### Motor-Diagnose (ESCON-Rückmeldung roh)

| Kanal | Name | Einheit | Quelle |
|---|---|---|---|
| `156`–`159` | Motor_AO_Drehz_VL … _HR | mV | `MoData*.AO_rpm_mV`, Rohspannung ESCON AO2 (Mitte 1650 = steht) |
| `160`–`163` | Motor_AO_Strom_VL … _HR | mV | `MoData*.AO_cur_mV`, Rohspannung ESCON AO1 |
| `164`–`167` | Motor_Richtung_VL … _HR | −1/0/+1 | aus `Speed_real`: +1 = dreht wie `Dir` true, 0 = steht |

Bewegt sich `Motor_AO_Drehz_*` beim Fahren nicht (fest 0, 1650 oder 3300 mV), liefert
der ESCON keine Drehzahl: Analogausgang 2 in ESCON Studio auf „Actual Speed“
(0 V … 3,3 V = −N … +N) stellen bzw. Leitung prüfen. Bewegt er sich, aber
`Motor_Ist_*` bleibt 0, passt `MOTOR_RPM_FULLSCALE` (params.h) nicht.

### Meldungen im Logbuch

`systemlib::updateDiagnose()` prüft alle 100 ms, ab 5 s nach dem Einschalten. Schwellen und
Abstände: `DIAG_*` in [`params.h`](../lib/include/params.h).

| Stufe | Wann | Wiederholung |
|---|---|---|
| Fehler | ausgefallen: ESP-Link, BNO055, SwitchBoard, Radar, IR-Ring, Linien-ADC, INA219, Port-Expander, Kamera | alle 5 s, danach einmal „wieder OK“ |
| Warnung | unplausibel: Akkuspannung (4S), CPU-Temperatur, Heading, Position außerhalb des Feldes, Motor-Drehzahlsignal | alle 10 s |
| Warnung | Zyklen über 10 ms, gesammelt | höchstens alle 10 s |
| Info | Motoren gesperrt/freigegeben, Partner verbunden/getrennt | bei Änderung |
| Info | Telemetrie: Akku, Energie, CPU, Zyklus, Position, Heading, Ball | alle 10 s |

- Ohne ESP-Link werden BNO, Radar und SwitchBoard nicht einzeln gemeldet.
- Linien-ADCs werden nur bei eingeschalteten Linien-LEDs geprüft (Ausfall = alle 8 Kanäle genau 0 mV).
- Motoren werden nur ab 20 % Sollwert und ohne Motorsperre geprüft.
- Eine Kamera, die noch nie Daten geschickt hat, wird nur einmal als Warnung gemeldet.

### Eigene Werte dazunehmen

Im Sketch, ohne Kanalnummer und ohne Eintrag in einer Tabelle:

```cpp
PDS.track("Fahrt_Winkel", &angle, "°");   // einmal in setup(), Zeiger gebunden
PDS.plot("Ball_X", ballX);                // direkt im loop()
```

Die Kanalnummer vergibt PDS selbst (ab 168), der Name geht automatisch an die
GUI. Soll ein Wert in eine Ansicht: Nummer in `pds_channels.h` eintragen, in
`setupPDS()` binden, in `channel_config.h` anzeigen.

---

## Ansichten der GUI

Definiert in Abschnitt 4 von [`channel_config.h`](../lib/PDS/channel_config.h),
je Platine eine Ansicht mit ihrem Bild (`bild/BildN.png` im PDS-Repo):

| Nr. | Ansicht | Bild | Auf dem Bild | Spalte daneben |
|---|---|---|---|---|
| 1 | Main-Platine | Bild1 | Akku, VMOT, Teensy, BNO055, ESP32, Schalter, Kameras, Lichtschranke, Statusblock | Zeiger Akku/VMOT, Drehanzeigen Soll + Ist je Rad und Dribbler, Tabellen (Motorstrom, System, Radar) |
| 2 | Linie | Bild2 | 48 Rohwerte an den Sensoren (gelb über der Schwelle), Ergebnis in der Mitte | Vektor, Tabellen |
| 3 | IR-Ring | Bild3 | 16 Rohwerte (orange mit steigendem Wert), 8 TSSP, Ball in der Mitte | Vektor, Tabellen |
| 4 | SwitchBoard | Bild4 | Start, Taster 1–5, Schalter 1–5, RCJ | Tabellen |
| 5 | Spielfeld | Bild5 | Roboter mit Heading, Ball | – |

Positionen sind Prozent der Bildfläche und gelten für jede Fenstergröße. Die
Bausteine (`PDS_TEXT`, `PDS_RING`, `PDS_PUNKTE`, `PDS_DREHUNG`, …) und die
Stil-Schlüssel sind am Anfang von Abschnitt 4 beschrieben.

Die Liniensensoren sitzen enger, als eine Zahl breit ist. Ihre Werte stehen
deshalb abwechselnd außen (ungerade Nummern) und innen (gerade) neben dem
Sensor. Die Punkte sind aus `Bild2.png` vermessen.

> Die Schwelle für „gelb" steht als `LINIE_SCHWELLE` in `channel_config.h`
> Der Detektor arbeitet inzwischen mit dynamischen Schwellen je Sensor (`lib/LineDetector`); die PDS-Faerbung
> ist nur noch ein fester Richtwert und zeigt nicht mehr exakt, was der Detektor als Linie wertet.

---

## Write – Parameter von der GUI

Definiert in Abschnitt 1 und 2 von `channel_config.h`; die GUI baut ihren
Parameter-Tab genau daraus auf.

### Fast (5 Floats, 100 Hz) – Joystick / PS4-Controller

| Index | Name | Bereich | Benutzt in |
|---|---|---|---|
| `0` | Fahrt_Y | −100 … 100 | `MotorControll_Test.cpp` → `PDS.fastParam(0)` |
| `1` | Fahrt_X | −100 … 100 | `MotorControll_Test.cpp` → `PDS.fastParam(1)` |
| `2`–`4` | *frei* | | |

Index 0 und 1 sind zusätzlich als **ein** Joystick-Pad (`PARAM_JOYSTICKS`)
gebündelt.

> Fast-Parameter können in der GUI nur `slider` oder `number` sein. Die
> Widgets `toggle`/`button` schreiben dort immer auf einen **Slow-Bool** – ein
> Taster gehört deshalb in die Tabelle darunter.

### Slow-Bools (50, 2 Hz) – Schalter und Taster

| Index | Name | Art |
|---|---|---|
| `0` | Zielpunkt_anfahren | Taster |
| `1` | BNO_kalibrieren | Taster |
| `2` | Radar_setzen | Taster |

### Slow-Floats (50, 2 Hz) – Tuning

| Index | Name | Bereich |
|---|---|---|
| `0` | PID_P | 0 … 10 |
| `1` | PID_D | 0 … 5 |
| `2` | Multi | 0 … 5 |

---

## Verkabelung

```
Teensy Pin 1 (TX1) ──→ DBG-INTERCON ──→ RPi Pin 10 (GPIO15, UART RX)
Teensy Pin 0 (RX1) ←── DBG-INTERCON ←── RPi Pin  8 (GPIO14, UART TX)   ← PFLICHT
Teensy GND          ─── DBG-INTERCON ─── RPi GND
```

Ab der Main V2.0 läuft der Debug-UART über den DBG-INTERCON (J17) zum
Debugger-Board, also `Serial1` statt früher `Serial3` (14/15 ist jetzt der
UART/DIO-Stecker). Ohne die RX-Leitung gibt es keine Parameter und keinen
Joystick. Die UART-Instanz `UART_DBG` wird per `-DUART_DBG=Serial1` in
`platformio.ini` gesetzt; der Default in
[`lib/PDS/params_PDS.h`](../lib/PDS/params_PDS.h) (`Serial3`) gilt dann nicht.
