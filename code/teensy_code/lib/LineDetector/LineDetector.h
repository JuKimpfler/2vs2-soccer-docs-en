#pragma once
/*
 * LineDetector -- Linienerkennung fuer den 48er Sensorring (Winkel, Eindringtiefe)
 *
 * Hardwareunabhaengig (nur Rohwerte rein, Ergebnis raus) -> auf dem PC testbar
 * (tools/line_test). Beschreibung: LineDetector.md
 *
 * Annahme: Beim (Neu-)Start ist KEINE Linie unter dem Roboter ("alles dunkel").
 * In den ersten LINE_INIT_MS werden Boden-Mittelwert und Rauschen je Sensor
 * gemessen. Danach adaptieren die Schwellen selbststaendig an den Untergrund.
 *
 * Konvention des Ergebnisses
 *   angle   : -180..180 Grad, 0 = vorne, im Uhrzeigersinn (Coding_Rules.md)
 *             Standard: zeigt ZUR Linie (Richtung der ansprechenden Sensoren).
 *             Fluchtrichtung = angle + 180 (oder -DLINE_ANGLE_TO_LINE=0).
 *   depth   : 0..1 Eindringtiefe. 0 = Linie beruehrt den Sensorkreis (R),
 *             0.5 = Linie laeuft durch den Mittelpunkt, 1 = Linie hinter dem Gegenueber.
 *             Die eingedellten Frontsensoren sprechen erst bei ca. 0.07 an.
 *             Ohne Linie: 0 (present = false).
 *
 * Alle Werte lassen sich per build_flags (-DLINE_...) ueberschreiben.
 */
#include <stdint.h>
#include <math.h>

// ---- Kalibrierung beim Start ------------------------------------------------
#ifndef LINE_INIT_MS
#define LINE_INIT_MS 300            // Messdauer Boden/Rauschen (Roboter steht, keine Linie)
#endif
#ifndef LINE_INIT_MIN_SAMPLES
#define LINE_INIT_MIN_SAMPLES 20    // mindestens so viele Zyklen, auch wenn LINE_INIT_MS schon um ist
#endif

// ---- Schwellen --------------------------------------------------------------
#ifndef LINE_MIN_CONTRAST_MV
#define LINE_MIN_CONTRAST_MV 200.0f // kleinster Kontrast [mV] ueber Boden, der als Linie zaehlt
#endif
#ifndef LINE_NOISE_K
#define LINE_NOISE_K 6.0f           // Mindestkontrast = K * Rauschen (Std-Abw. aus der Startmessung)
#endif
#ifndef LINE_PEAK_INIT_MV
#define LINE_PEAK_INIT_MV 500.0f    // angenommener Linienkontrast bis die erste Linie gesehen wurde
#endif
#ifndef LINE_PEAK_MAX_MV
#define LINE_PEAK_MAX_MV 3300.0f
#endif
#ifndef LINE_FRAC_ON
#define LINE_FRAC_ON 0.55f          // EIN ab 55 % des Linienkontrasts
#endif
#ifndef LINE_FRAC_OFF
#define LINE_FRAC_OFF 0.40f         // AUS unter 40 % (Hysterese)
#endif
#ifndef LINE_DEBOUNCE_ON
#define LINE_DEBOUNCE_ON 2          // Zyklen in Folge ueber der Schwelle bis ein Sensor "an" ist
#endif
#ifndef LINE_DEBOUNCE_OFF
#define LINE_DEBOUNCE_OFF 2
#endif

// ---- Nachfuehren (Zeitkonstanten in Sekunden) -------------------------------
#ifndef LINE_FLOOR_TAU_UP_S
#define LINE_FLOOR_TAU_UP_S 2.0f    // Boden steigt langsam nach (Untergrund wird heller)
#endif
#ifndef LINE_FLOOR_TAU_DOWN_S
#define LINE_FLOOR_TAU_DOWN_S 0.2f  // Boden faellt schneller (nach Schatten / falschem Start)
#endif
#ifndef LINE_PEAK_ATTACK_S
#define LINE_PEAK_ATTACK_S 0.02f    // Linienkontrast steigt schnell auf den gesehenen Wert
#endif
#ifndef LINE_PEAK_DECAY_S
#define LINE_PEAK_DECAY_S 60.0f     // und faellt ohne Linie langsam Richtung LINE_PEAK_INIT_MV
#endif
#ifndef LINE_FLOOR_TAU_SUSPECT_S
#define LINE_FLOOR_TAU_SUSPECT_S 8.0f // Boden steigt noch langsamer, wenn der Sensor knapp unter der Schwelle liegt
#endif
#ifndef LINE_STUCK_S
#define LINE_STUCK_S 3.0f           // einzelner Sensor ohne aktiven Nachbarn so lange an -> Boden neu lernen
#endif
#ifndef LINE_MASS_COUNT
#define LINE_MASS_COUNT 36          // ab so vielen aktiven Sensoren (von 48) gilt es als "Untergrund hat sich geaendert"
#endif

// ---- Geometrie / Ausgabe ----------------------------------------------------
#ifndef LINE_FRONT_CHORD
#define LINE_FRONT_CHORD 0.855f     // Sehne der eingedellten Sensoren 46,47,0,1,2 in Einheiten von R
#endif
#ifndef LINE_ANGLE_TO_LINE
#define LINE_ANGLE_TO_LINE 1        // 1 = Winkel zeigt zur Linie, 0 = Fluchtrichtung
#endif

struct LineResult
{
    float   angle   = 0.0f;   ///< Grad, +-180, 0 = vorne, CW (bei present=false: letzter Wert)
    float   depth   = 0.0f;   ///< 0..1
    bool    present = false;  ///< mindestens ein Sensor an
    uint8_t count   = 0;      ///< Anzahl ansprechender Sensoren
};

class LineDetector
{
public:
    static constexpr uint8_t N = 48;

    LineDetector();

    /// Neu kalibrieren (Annahme: keine Linie sichtbar). keepPeak=true behaelt den gelernten
    /// Linienkontrast (gleicher Untergrund), false setzt ihn auf LINE_PEAK_INIT_MV.
    void reset(bool keepPeak = true);

    /// Genaue Sensorpositionen [R-Einheiten, x rechts, y vorne] aus dem Layout setzen (optional).
    void setGeometry(const float (&x)[N], const float (&y)[N]);

    /// Ein Zyklus. v = 48 Rohwerte [mV], nowUs = micros().
    void update(const uint16_t *v, uint32_t nowUs);

    const LineResult &result() const { return res_; }
    bool  calibrated() const { return calibrated_; }
    bool  active(uint8_t i) const { return state_[i]; }
    float floorMv(uint8_t i) const { return floor_[i]; }
    float peakMv() const { return peak_; }
    float posX(uint8_t i) const { return px_[i]; }
    float posY(uint8_t i) const { return py_[i]; }

private:
    void buildGeometry();
    void initStep(const uint16_t *v, uint32_t nowUs);
    void evaluate();

    // Geometrie
    float px_[N], py_[N];       // Position im Ring
    float sinT_[N], cosT_[N];   // nominale Richtung (7.5 Grad je Sensor)

    // Kalibrierung
    bool     calibrated_ = false;
    uint16_t initCount_ = 0;
    uint32_t initStartUs_ = 0;
    float    mean_[N], m2_[N];
    float    floor_[N], minC_[N];

    // Laufzeit
    float    peak_ = LINE_PEAK_INIT_MV;
    bool     state_[N];
    uint8_t  deb_[N];
    float    iso_[N];           // Sekunden "allein an"
    float    mass_ = 0;         // Sekunden mit >= LINE_MASS_COUNT aktiven Sensoren
    float    c_[N];             // Kontrast normiert 0..1
    uint32_t lastUs_ = 0;
    bool     haveLast_ = false;
    LineResult res_;
};
