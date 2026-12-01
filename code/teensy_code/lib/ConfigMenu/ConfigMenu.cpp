#include "ConfigMenu.h"
#include <PDS.h>
#include <fancyBTN.h>

// ------------------------------------------------------------
//  Config-Tabelle: Startwerte. Reihenfolge = ConfigId in ConfigMenu.h.
// ------------------------------------------------------------
static const ConfigItem DEFAULTS[CFG_COUNT] = {
    //  name        wert min  max step  farbe                         bool
    {"Speed",       60,  10, 100, 10,  ConfigMenu::rgb(0, 80, 255),  false},
    {"Dribbler",     1,   0,   1,  1,  ConfigMenu::rgb(255, 0, 200), true},
};

ConfigMenu::ConfigMenu(Adafruit_NeoPixel &pixels, TwoWire &wire, uint8_t i2cAddress)
    : _pixels(pixels),
      // OLED ueber denselben Takt wie der Bus (systemlib: 1 MHz). Beide
      // Takte identisch halten, sonst verlangsamt das Display die anderen
      // Geraete auf dem Bus (clkAfter = 100 kHz Default!).
      _display(128, 64, &wire, -1, 1000000UL, 1000000UL),
      _i2cAddr(i2cAddress)
{
    for (uint8_t i = 0; i < CFG_COUNT; i++)
        _items[i] = DEFAULTS[i];
}

void ConfigMenu::begin(uint8_t brightness)
{
    PDS.track("CfgIndex", &_index);
    for (ConfigItem &c : _items)
        PDS.track(c.name, &c.value);

    // OLED: Wire1 laeuft schon (systemlib::initialize(), 1 MHz), deshalb
    // periphBegin = false -- kein Wire.begin(), kein setWireTimeout(),
    // die Bus-Konfiguration wird nicht angefasst.
    _display.begin(SSD1306_SWITCHCAPVCC, _i2cAddr, /*reset=*/false, /*periphBegin=*/false);
    _display.setRotation(0);
    _display.clearDisplay();
    _display.display();
    _display.ssd1306_command(SSD1306_DISPLAYOFF); // an bis zum ersten showLeds(true)
    _dispOn = false;

    _pixels.begin();
    _pixels.setBrightness(brightness);
    _pixels.clear();
    _pixels.show();
    _firstShow = true;
}

void ConfigMenu::handleButton(uint8_t fancyState)
{
    if (fancyState == fancy_CLICKED)
        next();
    else if (fancyState == fancy_LONG_PRESS)
        change(+1);
    else if (fancyState == fancy_DOUBLE_CLICK)
        change(-1);
}

void ConfigMenu::next()
{
    _index = (_index + 1) % CFG_COUNT;
    PDS.log(_items[_index].name);
}

void ConfigMenu::change(int8_t dir)
{
    const ConfigItem &c = _items[_index];
    set((ConfigId)_index, c.value + dir * c.step);
}

void ConfigMenu::set(ConfigId id, int16_t value)
{
    ConfigItem &c = _items[id];
    if (value > c.max)
        value = c.max;
    if (value < c.min)
        value = c.min;
    if (value == c.value)
        return;

    c.value = value;
    PDS.event(c.name, c.value);
}

// ------------------------------------------------------------
//  OLED-Anzeige
// ------------------------------------------------------------

// Wert als Text: an/aus-Configs als "AN"/"AUS", sonst Zahl
void ConfigMenu::formatValue(const ConfigItem &c, char *buf, size_t n)
{
    if (c.isBool)
        snprintf(buf, n, "%s", c.value ? "AN" : "AUS");
    else
        snprintf(buf, n, "%d", (int)c.value);
}

void ConfigMenu::showDisplay(bool on)
{
    if (!on)
    {
        if (_dispOn)
        {
            _display.clearDisplay();
            _display.display();
            _display.ssd1306_command(SSD1306_DISPLAYOFF); // Einbrennschutz im Spiel
            _dispOn = false;
        }
        return;
    }

    // Nur neu zeichnen, wenn sich etwas geaendert hat: ein Full-Frame
    // (1 KB) braucht bei 1 MHz I2C rund 12 ms, das gibt der Loop nicht
    // in jedem Zyklus her.
    bool changed = !_dispOn || _index != _lastDispIndex;
    if (!changed)
        for (uint8_t i = 0; i < CFG_COUNT && !changed; i++)
            changed = _items[i].value != _lastDispValues[i];
    if (!changed)
        return;

    _lastDispIndex = _index;
    for (uint8_t i = 0; i < CFG_COUNT; i++)
        _lastDispValues[i] = _items[i].value;

    _display.clearDisplay();

    // Kopfzeile invertiert: Titel links, Auswahl "n/m" rechts
    char buf[16];
    _display.fillRect(0, 0, 128, 10, SSD1306_WHITE);
    _display.setTextColor(SSD1306_BLACK);
    _display.setCursor(2, 1);
    _display.print(F("CONFIG"));
    snprintf(buf, sizeof(buf), "%d/%d", (int)(_index + 1), (int)CFG_COUNT);
    _display.setCursor(128 - 2 - 6 * (int)strlen(buf), 1);
    _display.print(buf);

    // Eine Zeile je Config: '>' markiert die ausgewaehlte (invers),
    // Wert rechtsbuendig. Zeilenhohe passt sich der Anzahl an (bis ~4
    // Configs mit 11 px, danach gedraengt bis die Hoehe voll ist).
    int rowH = (64 - 12) / CFG_COUNT;
    if (rowH > 11)
        rowH = 11;
    int y = 13;
    for (uint8_t i = 0; i < CFG_COUNT; i++)
    {
        const ConfigItem &c = _items[i];
        const bool sel = (i == _index);
        if (sel)
        {
            _display.fillRect(0, y - 2, 128, rowH - 1, SSD1306_WHITE);
            _display.setTextColor(SSD1306_BLACK);
        }
        else
            _display.setTextColor(SSD1306_WHITE);
        _display.setCursor(2, y);
        _display.print(sel ? '>' : ' ');
        _display.print(c.name);
        formatValue(c, buf, sizeof(buf));
        _display.setCursor(128 - 2 - 6 * (int)strlen(buf), y);
        _display.print(buf);
        y += rowH;
    }

    // Unten: Balken des ausgewaehlten Werts (min -> max), darunter die
    // Skala. Nur wenn nach der Config-Liste noch Platz ist.
    const ConfigItem &c = _items[_index];
    const int barY = y + 4;
    if (barY + 9 <= 63)
    {
        _display.drawRect(0, barY, 128, 9, SSD1306_WHITE);
        if (c.isBool)
        {
            if (c.value)
                _display.fillRect(1, barY + 1, 126, 7, SSD1306_WHITE); // AN = voll
        }
        else
        {
            const int w = (int)((float)(c.value - c.min) * 126.0f / (float)(c.max - c.min));
            if (w > 0)
                _display.fillRect(1, barY + 1, w, 7, SSD1306_WHITE);
            if (barY + 17 <= 63)
            {
                _display.setTextColor(SSD1306_WHITE);
                snprintf(buf, sizeof(buf), "%d", (int)c.min);
                _display.setCursor(2, barY + 10);
                _display.print(buf);
                snprintf(buf, sizeof(buf), "%d", (int)c.max);
                _display.setCursor(128 - 2 - 6 * (int)strlen(buf), barY + 10);
                _display.print(buf);
            }
        }
    }

    _display.display();
    _dispOn = true;
}

// ------------------------------------------------------------
//  NeoPixel-Anzeige (unveraendert)
// ------------------------------------------------------------

// Farbe mit Faktor 0..1 abdunkeln
uint32_t ConfigMenu::scale(uint32_t color, float f)
{
    if (f <= 0.0f)
        return 0;
    if (f > 1.0f)
        f = 1.0f;
    uint8_t r = (uint8_t)(((color >> 16) & 0xFF) * f);
    uint8_t g = (uint8_t)(((color >> 8) & 0xFF) * f);
    uint8_t b = (uint8_t)((color & 0xFF) * f);
    return rgb(r, g, b);
}

// 0 = rot, 0.5 = gelb, 1 = gruen
uint32_t ConfigMenu::redToGreen(float f)
{
    if (f < 0.0f)
        f = 0.0f;
    if (f > 1.0f)
        f = 1.0f;
    if (f < 0.5f)
        return rgb(255, (uint8_t)(510 * f), 0);
    return rgb((uint8_t)(510 * (1.0f - f)), 255, 0);
}

// Wert als Balken auf die LEDs in idx[] legen, letzte LED mit Teilhelligkeit
template <size_t N>
void ConfigMenu::drawBar(uint32_t (&frame)[cfgled::TOTAL], const uint8_t (&idx)[N], const ConfigItem &c)
{
    if (c.isBool)
    {
        const uint32_t col = c.value ? rgb(0, 255, 0) : rgb(255, 0, 0);
        for (uint8_t i : idx)
            frame[i] = col;
        return;
    }
    // Anteil inkl. erster Stufe, damit auch der Minimalwert sichtbar ist
    const float frac = (float)(c.value - c.min + c.step) / (float)(c.max - c.min + c.step);
    const float level = frac * N;
    for (size_t k = 0; k < N; k++)
        frame[idx[k]] = scale(c.color, level - k);
}

void ConfigMenu::showLeds(bool on)
{
    showDisplay(on);

    uint32_t frame[cfgled::TOTAL] = {0};

    if (on)
    {
        const ConfigItem &c = _items[_index];

        // Welche Config: hintere 3 Ring-LEDs in der Config-Farbe
        for (uint8_t i : cfgled::RING_CONFIG)
            frame[i] = c.color;

        // Wert: Balken auf dem Ring-Rest und auf den 3 Main-LEDs
        drawBar(frame, cfgled::RING_VALUE, c);
        drawBar(frame, cfgled::MAIN_VALUE, c);

        // LED20: bei an/aus-Configs die Config-Farbe (Balken zeigt schon gruen/rot),
        // sonst Farbcode des Werts
        if (c.isBool)
            frame[cfgled::VALUE_COLOR] = c.color;
        else
            frame[cfgled::VALUE_COLOR] = redToGreen((float)(c.value - c.min) / (float)(c.max - c.min));
    }

    // Nur senden, wenn sich etwas geaendert hat: show() sperrt fuer ~0,4 ms
    // die Interrupts.
    if (!_firstShow && memcmp(frame, _lastFrame, sizeof(frame)) == 0)
        return;
    _firstShow = false;
    memcpy(_lastFrame, frame, sizeof(frame));

    for (uint8_t i = 0; i < cfgled::TOTAL; i++)
        _pixels.setPixelColor(i, frame[i]);
    _pixels.show();
}
