# LineDetector – Winkel und Eindringtiefe der Linie

Wertet die 48 Rohwerte des Linienrings (mV, 0..3300) aus. Hardwareunabhängig, wird
von `systemlib::updateLine()` aufgerufen. Host-Test: `tools/line_test` (siehe unten).

## Annahme beim Start
Beim Start und nach `resetLineCalibration()` liegt **keine Linie** unter dem Roboter
(„alles dunkel“). Während `LINE_INIT_MS` (300 ms, mindestens 20 Zyklen) misst jeder Sensor
Mittelwert (= Boden) und Rauschen. In dieser Zeit meldet der Detektor „keine Linie“
(`giveLineCalibrated() == false`). Der gelernte Linienkontrast bleibt bei einem Reset
erhalten (`resetLineCalibration(false)` setzt ihn zurück, z. B. bei neuem Untergrund).

## Dynamische Schwelle (je Sensor)
`Kontrast = Wert − Boden`, `Linienkontrast (peak)` = global gelernt.

* EIN ab `LINE_FRAC_ON` (55 %) von `peak`, AUS unter `LINE_FRAC_OFF` (40 %) – Hysterese.
* Nie unter `max(LINE_MIN_CONTRAST_MV, LINE_NOISE_K · σ)`, σ aus der Startmessung.
* Entprellung: `LINE_DEBOUNCE_ON/OFF` Zyklen (je 2).
* `peak` startet bei `LINE_PEAK_INIT_MV` (500), steigt schnell auf den Kontrast eines
  Sensor-Clusters (≥ 2 Nachbarn, Einzelspitzen zählen nicht) und fällt ohne Linie in 60 s zurück.
* Boden folgt langsam (steigt 2 s, fällt 0,2 s, knapp unter der Schwelle 8 s) – nur für Sensoren,
  die gerade nicht ansprechen.
* Einzelner Sensor ohne aktiven Nachbarn > `LINE_STUCK_S` (3 s): Boden neu lernen (Schmutz, Defekt).
* ≥ `LINE_MASS_COUNT` (36) Sensoren > 3 s „an“: Untergrund hat sich geändert, alle Böden neu lernen.

## Winkel
Vektorsumme der Einheitsvektoren aller aktiven Sensoren (gewichtet mit der weichen Abdeckung).
Funktioniert für jeden Bogen, auch > 180° und über die Nahtstelle 47 → 0.
`LineWinkel`: ±180°, 0 = vorne, im Uhrzeigersinn, **zeigt zur Linie**. Fluchtrichtung = +180°
(oder `-DLINE_ANGLE_TO_LINE=0`). Ohne Linie bleibt der letzte Winkel stehen.

## Tiefe (0..1)
Mit den echten Sensorpositionen (Ring-Radius R = 1, Sensoren 46, 47, 0, 1, 2 sind eingedellt auf
einer Sehne bei `LINE_FRONT_CHORD` = 0,855 R, **aus dem Bild geschätzt**; genaue Werte per
`LineDetector::setGeometry()` aus dem Layout setzen): Alle Positionen werden auf die Winkelrichtung
projiziert, der Linienabstand `d` liegt in der Mitte zwischen kleinster Projektion eines aktiven
und größter Projektion eines freien Sensors. `depth = (1 − d/R) / 2`.

| depth | Bedeutung |
|---|---|
| 0 | keine Linie / Linie berührt gerade den Sensorkreis |
| ≈ 0,07 | erster Kontakt von vorne (eingedellte Sensoren) |
| 0,5 | Linie läuft durch den Mittelpunkt |
| 1 | ganzer Ring „an“ |

## Grenzen
* Modell ist eine gerade Linie (Halbebene). Ecken (zwei Linien) liefern eine mittlere Richtung.
* Beim ersten Kontakt von vorne sprechen Sensor 45 und 3 (auf dem Kreis) vor den eingedellten an:
  Winkelfehler bis ca. ±22°, danach genau.
* Ein globaler `peak` für alle Sensoren; bei stark unterschiedlicher Sensorhelligkeit je Sensor führen.
* Fremdlicht-Blitze, die den ganzen Ring kurz anheben, werden nicht gesondert kompensiert.

## Test auf dem PC
```
cd tools/line_test
g++ -O2 -I../../lib/LineDetector line_test.cpp ../../lib/LineDetector/LineDetector.cpp -o line_test && ./line_test
```
Die Simulation ist ein eigenes, idealisiertes Sensormodell. Die Parameter (Schwellen, Zeitkonstanten)
bitte mit echten Logs auf den Untergründen prüfen.
