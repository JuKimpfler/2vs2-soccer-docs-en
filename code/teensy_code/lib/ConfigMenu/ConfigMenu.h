#pragma once
// ============================================================
//  ConfigMenu -- Config-System mit Anzeige auf dem OLED (SSD1306)
// ============================================================
//  Bedienung (ein fancyBTN, im Sketch BTN3 = buttons[2] am SwitchBoard):
//    Klick        -> naechste Config
//    Long Press   -> Wert +   (fancyBTN meldet ihn beim Loslassen nach >= 2 s)
//    Double Click -> Wert -
//
//  Anzeige (ELEGOO 0,96" OLED, 128x64, SSD1306, I2C-Adresse 0x3C):
//    Kopfzeile (invertiert)  -> "CONFIG" + Auswahl "n/m"
//    eine Zeile je Config    -> Cursor '>' markiert die ausgewaehlte,
//                               Wert rechtsbuendig (an/aus: "AN"/"AUS")
//    unten                   -> Balken des ausgewaehlten Werts mit
//                               Min-/Max-Beschriftung
//  Das Display zeigt das Menue nur ausserhalb des Spiels (showLeds(false)
//  im Spiel schaltet es ab -> Einbrennschutz) und zeichnet nur bei
//  Veraenderungen neu (ein Full-Frame dauert ~12 ms bei 1 MHz I2C).
//
//  Die NeoPixel-Kette wird parallel weiterbedient (gleiche Informationen,
//  siehe cfgled unten) -- im Spiel bleiben alle Anzeigen aus.
//
//  Verkabelung: SDA/SCL des OLED an den I2C-Bus des Teensy. Voreinstellung
//  ist Wire1 (Teensy 4.0: SDA = Pin 17, SCL = Pin 16, 1 MHz -- derselbe Bus
//  wie die Systemperipherie auf der Main-Platine). Anderen Bus ueber den
//  Konstruktor waehlen: ConfigMenu config(pixels, Wire);
//
//  Neue Config: Eintrag in ConfigId (hier) UND in der Tabelle in
//  ConfigMenu.cpp ergaenzen, fertig. Bedienung und Anzeige laufen mit.

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <Adafruit_SSD1306.h>
#include <Wire.h>

enum ConfigId : uint8_t
{
    CFG_SPEED,
    CFG_DRIBBLER,
    // hier erweitern ...
    CFG_COUNT
};

struct ConfigItem
{
    const char *name;
    int16_t value;
    int16_t min;
    int16_t max;
    int16_t step;
    uint32_t color; // Farbe der Config (hintere 3 IR-Ring-LEDs, Balken)
    bool isBool;    // true: an/aus (gruen/rot) statt Balken
};

// ------------------------------------------------------------
//  NeoPixel-Belegung (eine Kette an Teensy 22)
// ------------------------------------------------------------
//  Main V2.0 (Blatt 12): LED17 -> LED18 -> LED19 -> LED20 = Index 0..3,
//  dann RGB_OUT (J25) weiter zum IR-Ring.
//  IR-Ring V1.1 (Blatt 4): LED8 .. LED15 = Index 4..11. LED8 sitzt bei 0 Grad
//  (vorn), die Kette laeuft im 45-Grad-Raster um den Ring, LED12 sitzt bei
//  180 Grad (hinten).
namespace cfgled
{
    constexpr uint8_t MAIN_COUNT = 4;
    constexpr uint8_t RING_COUNT = 8;
    constexpr uint8_t RING = MAIN_COUNT; // erster Ring-Index
    constexpr uint8_t TOTAL = MAIN_COUNT + RING_COUNT;

    // Main-Platine: LED17..LED19 (die drei uebereinander) = Wert als Balken,
    // LED20 = Farbcode des Werts.
    constexpr uint8_t MAIN_VALUE[3] = {1, 2, 3};
    constexpr uint8_t VALUE_COLOR = 0;

    // IR-Ring hinten (135/180/225 Grad = LED11, LED12, LED13): welche Config
    constexpr uint8_t RING_CONFIG[3] = {RING + 3, RING + 4, RING + 5};

    // IR-Ring Rest als Balken fuer den Wert, laeuft von hinten-links ueber vorn
    // nach hinten-rechts (LED14, LED15, LED8, LED9, LED10)
    constexpr uint8_t RING_VALUE[5] = {RING + 6, RING + 7, RING + 0, RING + 1, RING + 2};
}

class ConfigMenu
{
public:
    /// Uebernimmt die Startwerte aus der Tabelle in ConfigMenu.cpp.
    /// wire/i2cAddress: I2C-Bus und Adresse des OLED (Voreinstellung Wire1/0x3C).
    explicit ConfigMenu(Adafruit_NeoPixel &pixels, TwoWire &wire = Wire1,
                        uint8_t i2cAddress = 0x3C);

    /// NeoPixel + OLED starten und Configs per PDS.track() in die Telemetrie
    /// haengen. Nach sys.initialize() aufrufen, damit PDS und Wire1 laufen.
    void begin(uint8_t brightness = 8);

    /// fancyBTN-Statuscode des Config-Buttons auswerten (Klick/Long/Double).
    void handleButton(uint8_t fancyState);

    /// Anzeige aktualisieren. on = false: LEDs aus, OLED abgeschaltet
    /// (z. B. im Spiel). Sendet nur, wenn sich etwas geaendert hat.
    void showLeds(bool on);

    void next();               ///< naechste Config auswaehlen
    void change(int8_t dir);   ///< Wert der ausgewaehlten Config um dir * step aendern

    int16_t get(ConfigId id) const { return _items[id].value; }
    void set(ConfigId id, int16_t value);
    const ConfigItem &item(ConfigId id) const { return _items[id]; }
    ConfigId selected() const { return (ConfigId)_index; }

    // Bequeme Getter fuer die vorhandenen Configs
    int16_t speed() const { return get(CFG_SPEED); }
    bool dribbler() const { return get(CFG_DRIBBLER) != 0; }

    static constexpr uint32_t rgb(uint8_t r, uint8_t g, uint8_t b)
    {
        return ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
    }

private:
    Adafruit_NeoPixel &_pixels;
    Adafruit_SSD1306 _display;
    uint8_t _i2cAddr;
    ConfigItem _items[CFG_COUNT];
    uint8_t _index = 0; // aktuell ausgewaehlte Config

    uint32_t _lastFrame[cfgled::TOTAL] = {0};
    bool _firstShow = true;

    bool _dispOn = false;                       // OLED ist eingeschaltet
    uint8_t _lastDispIndex = 0;                 // zuletzt gezeichnete Auswahl
    int16_t _lastDispValues[CFG_COUNT] = {0};   // zuletzt gezeichnete Werte

    void showDisplay(bool on);
    static void formatValue(const ConfigItem &c, char *buf, size_t n);

    static uint32_t scale(uint32_t color, float f);
    static uint32_t redToGreen(float f);
    template <size_t N>
    static void drawBar(uint32_t (&frame)[cfgled::TOTAL], const uint8_t (&idx)[N], const ConfigItem &c);
};
