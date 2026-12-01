# Tastenbelegung

## OnBoard

| Switch Nr | I | O |
|---|---|---|
| 1 | Show Debug LEDs | Do NOT show Debug LEDs |
| 2 | - | - |

| Button Nr | Single Click | Double Click | Tripple Click|
|---|---|---|---|
| 0 | - | - | - |

## Switchboard

| Button Nr | Single Click | Double Click | long Click|
|---|---|---|---|
| 1 | Autoposition | StartIRCalibration | StartLineCalibration |
| 2 | CamCalibration | - | - |
| 3 | CycleConfig | Decrease (−) | Increase (+) |
| 4 | - | - | - |
| 5 | - | - | - |

| Switch Nr | I | O |
|---|---|---|
| Main | Allow robot to move | Do NOT allow robot to move |
| RCJ Module | Start Game Loop | Start Paused Game Loop |
| RCJ Disable | Ignore RCJ Module | Use RCJ Module |
| 1 | - | - |
| 2 | - | - |
| 3 | - | - |
| 4 | - | - |
| 5 | - | - |

## Config-Anzeige (NeoPixel)

Einstellbar mit Button 3, nur außerhalb des Spiels. Im Spiel sind alle LEDs aus. Configs: Speed, Dribbler an/aus (erweiterbar, siehe `lib/ConfigMenu/ConfigMenu.md`).

| LED | Bedeutung |
|---|---|
| Main LED17–19 (übereinander) | Wert als Balken in der Config-Farbe · an/aus: alle grün/rot |
| Main LED20 | Farbcode des Werts: rot (min) → gelb → grün (max) · an/aus: grün/rot |
| IR-Ring hinten (LED11–13) | welche Config, in der Farbe der Config (Speed blau, Dribbler magenta) |
| IR-Ring Rest (LED14, 15, 8, 9, 10) | Wert als Balken in der Config-Farbe · an/aus: alle grün/rot |
