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

Belegung der Schalter im Test-Sketch `src/test.cpp`:

| Switch Nr | I | O |
|---|---|---|
| START (Kippschalter) | Freigabe für die Test-Modi | Motoren stehen |
| RCJ Module | Start Game Loop | Start Paused Game Loop |
| RCJ Disable | Ignore RCJ Module | Use RCJ Module |
| 1 | PID-Test: Heading 0° halten (von Hand stoerbar) | - |
| 2 | Motor-Enable: Motoren freigegeben | Kill: Motoren aus (systemlib::updateMotors) |
| 3 | Gerade ausfahren mit Heading-PID | - |
| 4 | Linien-LEDs an (auch ohne START) | Linien-LEDs aus |
| 5 | Motor-Test: Taster 1/2/3/5 treiben HR/HL/VL/VR (halten) | - |

| Button Nr | Single Click | Double Click | long Click|
|---|---|---|---|
| 1 | - | - | - |
| 2 | - | - | - |
| 3 | - | - | - |
| 4 | - | - | - |
| 5 | - | - | - |

Im Motor-Test (SW5) treiben die gehaltenen Taster einzeln einen Motor:
BTN1 = HR, BTN2 = HL, BTN3 = VL, BTN5 = VR (BTN4 ohne Funktion).
Die Taster sind aktiv-LOW: gedrueckt = 0 (daher die Invertierung im Sketch).

## Fahrtrichtung kalibrieren (WHEEL_SIGN_* / MOVE_WHEEL_ANGLE_OFFSET, params.h)

Der Motor-Test zeigt nur, WELCHES Rad anlaeuft -- nicht, in welche Richtung es
dreht. Die Drehrichtung je Rad ueber die Fahrt kalibrieren:

1. SW2 (gerade ausfahren): der Roboter soll nach VORN fahren.
2. Beobachtung -> Vorzeichen in params.h setzen:

   | Fahrt                  | Aenderung                              |
   |------------------------|----------------------------------------|
   | gerade rueckwaerts     | alle vier WHEEL_SIGN_* auf -1          |
   | schraeg vor-links      | VL oder HR auf -1 (ausprobieren)       |
   | schraeg vor-rechts     | VR oder HL auf -1 (ausprobieren)       |
   | schraeg zurueck-links  | nur VR korrekt: VL, HL, HR auf -1      |
   | schraeg zurueck-rechts | VL, VR, HL auf -1 (nur HR korrekt)     |

   Passt die Fahrt danach noch nicht, den anderen Kandidaten der Zeile testen.
3. SW1 (PID) pruefen: die Rotation muss weiter rein auf der Stelle laufen.
4. Fahrt schraeg in KONSTANTEM Winkel, obwohl alle Vorzeichen stimmen:
   MOVE_WHEEL_ANGLE_OFFSET (params.h) auf den beobachteten Winkel setzen
   (Vorzeichen ausprobieren, z.B. +/-45).

## Config-Anzeige (NeoPixel)

Einstellbar mit Button 3, nur außerhalb des Spiels. Im Spiel sind alle LEDs aus. Configs: Speed, Dribbler an/aus (erweiterbar, siehe `lib/ConfigMenu/ConfigMenu.md`).

| LED | Bedeutung |
|---|---|
| Main LED17–19 (übereinander) | Wert als Balken in der Config-Farbe · an/aus: alle grün/rot |
| Main LED20 | Farbcode des Werts: rot (min) → gelb → grün (max) · an/aus: grün/rot |
| IR-Ring hinten (LED11–13) | welche Config, in der Farbe der Config (Speed blau, Dribbler magenta) |
| IR-Ring Rest (LED14, 15, 8, 9, 10) | Wert als Balken in der Config-Farbe · an/aus: alle grün/rot |
