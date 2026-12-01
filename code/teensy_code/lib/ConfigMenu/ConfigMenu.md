# ConfigMenu

Config-System für den Roboter: Werte (Speed, Dribbler an/aus, …) mit einem Button durchschalten und verstellen. Die Anzeige läuft über das OLED (ELEGOO 0,96", SSD1306, 128x64, I2C-Adresse 0x3C) und parallel über die WS2812B-Kette (4 LEDs auf der Main-Platine + 8 auf dem IR-Ring).

## Benutzung

```cpp
#include <Adafruit_NeoPixel.h>
#include <ConfigMenu.h>

Adafruit_NeoPixel pixels(4 + 8, 22, NEO_GRB + NEO_KHZ800);
ConfigMenu config(pixels);               // OLED an Wire1 (SDA 17, SCL 16), Adresse 0x3C
// ConfigMenu config(pixels, Wire, 0x3D); // anderer Bus / Adresse

void setup()
{
  sys.initialize();   // vorher, damit PDS und Wire1 laufen
  config.begin(8);    // NeoPixel-Helligkeit 8, Configs per PDS.track() in die Telemetrie
}

void loop()
{
  // ...
  if (!inGame)
    config.handleButton(buttons[2]);  // fancyBTN-Statuscode von BTN3
  config.showLeds(!inGame);           // im Spiel LEDs aus UND Display abgeschaltet

  sys.enableVDRIB(config.dribbler());
  int16_t v = config.speed();
}
```

## OLED-Verkabelung

| Display-Pin | Teensy 4.0 (Wire1, Voreinstellung) |
|---|---|
| VCC | 3,3 V oder 5 V |
| GND | GND |
| SCL | 16 (SCL1) |
| SDA | 17 (SDA1) |

Der Bus läuft mit 1 MHz (wie die Systemperipherie); die Bibliothek setzt denselben Takt für die Display-Transfers, damit die übrigen I2C-Geräte nicht verlangsamt werden. Ein anderer Bus/Adresse über den Konstruktor.

## Bedienung

| Button-Ereignis | Wirkung |
|---|---|
| Klick | nächste Config |
| Long Press (≥ 2 s, beim Loslassen) | Wert + |
| Doppelklick | Wert − |

An `min`/`max` bleibt der Wert stehen.

## Anzeige (OLED, 128x64)

```
┌──────────────────────────────┐
│ CONFIG                  1/2  │   Kopfzeile invertiert, Auswahl n/m
│ > Speed                60    │   eine Zeile je Config, '>' = ausgewählt
│   Dribbler             AN    │   (ausgewählte Zeile invers), Wert rechts
│──────────────────────────────│
│ [██████████░░░░░░░░░░░░░░░]  │   Balken des ausgewählten Werts
│ 10                       100 │   Skala min/max
└──────────────────────────────┘
```

Bei an/aus-Configs ist der Balken voll (AN) oder leer (AUS); Skala entfällt. Sind mehr Configs als auf 64 px Höhe passen, wird die Zeilenhöhe verengt und die Detailzeile (Balken) weggelassen.

Das Display ist außerhalb des Spiels an, im Spiel abgeschaltet (`showLeds(false)`) – Einbrennschutz. Neu gezeichnet wird nur bei Änderung (Full-Frame ≈ 12 ms bei 1 MHz).

### NeoPixel (parallel)

| LEDs | Bedeutung |
|---|---|
| Main LED17–19 (übereinander) | Wert als Balken in der Config-Farbe |
| Main LED20 | Farbcode des Werts: rot (min) → gelb → grün (max) |
| IR-Ring hinten (LED11–13) | welche Config, in der Config-Farbe |
| IR-Ring Rest (LED14, 15, 8, 9, 10) | Wert als Balken in der Config-Farbe |

Bei an/aus-Configs leuchten die Balken-LEDs grün (an) oder rot (aus), LED20 zeigt dann die Config-Farbe. Die letzte LED eines Balkens ist je nach Wert nur teilweise hell.

Die LED-Indizes stehen in `namespace cfgled` in `ConfigMenu.h`.

## Neue Config hinzufügen

1. In `ConfigMenu.h` einen Eintrag in `enum ConfigId` vor `CFG_COUNT` ergänzen.
2. In `ConfigMenu.cpp` eine Zeile in `DEFAULTS[]` an derselben Stelle ergänzen: Name, Startwert, Min, Max, Schritt, Farbe, an/aus.
3. Lesen mit `config.get(CFG_…)`, optional einen Getter wie `speed()` dazuschreiben.

Anzeige (OLED-Zeile, LEDs) und Bedienung passen sich automatisch an; ab mehr als ~4 Configs rückt die Balkenzeile weg.

## API

| Funktion | |
|---|---|
| `begin(brightness)` | NeoPixel + OLED starten, PDS-Kanäle `CfgIndex` und je Config einen anlegen |
| `handleButton(state)` | fancyBTN-Statuscode auswerten |
| `showLeds(on)` | Anzeige aktualisieren, `on = false` → LEDs aus, OLED ab |
| `next()` / `change(dir)` | Config wechseln / Wert um `dir * step` ändern |
| `get(id)` / `set(id, value)` | Wert lesen / setzen (wird auf min/max begrenzt) |
| `item(id)`, `selected()` | ganzer Eintrag / ausgewählte Config |
| `speed()`, `dribbler()` | Kurzform für die vorhandenen Configs |

Werte werden nicht gespeichert und stehen nach einem Neustart wieder auf den Startwerten.
