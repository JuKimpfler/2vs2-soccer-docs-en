#pragma once
#include <Arduino.h>
#include "params_PDS.h"    // PARAM_*_COUNT und die Strukturen ParamDef/OverlayDef/...
#include "pds_channels.h"  // PDS_CH_* -- der Kanalplan dieses Roboters

/* ============================================================
 *  channel_config.h — was der Power Debug Monitor von DIESEM Roboter zeigt
 * ============================================================
 *
 *  Der Teensy ist die Quelle der Wahrheit fuer die komplette Oberflaeche:
 *  beim Boot baut PDS.cpp aus dieser Datei einen JSON-Deskriptor und schickt
 *  ihn ueber UART_DBG -> RPi Zero -> UDP -> GUI. Beim Start der GUI gewinnt
 *  immer dieser Stand gegen das, was auf dem Rechner gespeichert ist — was
 *  dauerhaft gelten soll, gehoert also HIER hinein und nicht in den Editor
 *  der GUI.
 *
 *  ── Aufbau dieser Datei ─────────────────────────────────────────────────
 *      1) Parameter        GUI -> Teensy: Regler, Taster, Joystick
 *      2) Joysticks
 *      3) Kanalnamen       leer — die Namen vergibt systemlib::setupPDS()
 *      4) Ansichten        Systemansicht der GUI, je Platine eine:
 *           4.1  Main-Platine     bild/Bild1.png
 *           4.2  Linie            bild/Bild2.png   48 Liniensensoren
 *           4.3  IR-Ring          bild/Bild3.png   16 IR-Sensoren, 8 TSSP
 *           4.4  SwitchBoard      bild/Bild4.png   Schalter, Taster, RCJ
 *           4.5  Spielfeld        bild/Bild5.png   Roboter und Ball
 *      5) Einstellungen der Oberflaeche
 *
 *  ── Was gehoert wohin? ──────────────────────────────────────────────────
 *      Kanalnummern   lib/PDS/pds_channels.h        (PDS_CH_*)
 *      Werte binden   lib/systemlib/systemlib.cpp   setupPDS() / updatePDS()
 *      Anzeige        diese Datei
 *      Uebersicht     docs/PDS_Belegung.md
 *
 *  Eigene Debug-Werte brauchen hier KEINEN Eintrag:
 *      PDS.plot("Ball_X", ballX);        // Kanal wird automatisch vergeben
 *      PDS.track("Winkel", &winkel);     // einmal in setup()
 * ============================================================ */


// ══════════════════════════════════════════════════════════════════════════
//  1) Parameter (GUI -> Teensy) — Name, Bedienelement und Wertebereich
// ══════════════════════════════════════════════════════════════════════════
//  Was hier steht, baut die GUI im Parameter-Tab exakt so auf.
//  Im Sketch danach:   PDS.param("PID_P")   statt   PDS.param(0)
//
//  Felder:  index, name, widget, min, max, step, default, gruppe [, momentary]
//  widget:  "slider" | "number"      (Floats)
//           "toggle" | "button"      (Bools; button + momentary = Taster)

static const ParamDef PARAM_SLOW_FLOATS[] = {
     {  0, "PID_P",  "slider",   0.0f,  10.0f, 0.05f,  1.0f, "Regler" },
     {  1, "PID_D",  "slider",   0.0f,   5.0f, 0.01f,  1.0f, "Regler" },
     {  2, "Multi",  "slider",   0.0f,   5.0f, 0.01f,  0.8f, "Regler" },
};
static constexpr size_t PARAM_SLOW_FLOATS_COUNT =
    sizeof(PARAM_SLOW_FLOATS) / sizeof(PARAM_SLOW_FLOATS[0]);

static const ParamDef PARAM_SLOW_BOOLS[] = {
    {  0, "Zielpunkt_anfahren", "button", 0, 1, 1, 0, "Fahren", true },
    {  1, "BNO_kalibrieren",    "button", 0, 1, 1, 0, "Kalibrierung", true },
    {  2, "Radar_setzen",       "button", 0, 1, 1, 0, "Kalibrierung", true },
};
static constexpr size_t PARAM_SLOW_BOOLS_COUNT =
    sizeof(PARAM_SLOW_BOOLS) / sizeof(PARAM_SLOW_BOOLS[0]);

//  ACHTUNG: Fast-Floats koennen nur "slider" oder "number" sein. Die Widgets
//  "toggle"/"button" schreiben in der GUI auf einen SLOW-BOOL (siehe
//  qml/ParamsView.qml) -- ein Taster gehoert deshalb nach PARAM_SLOW_BOOLS.
static const ParamDef PARAM_FAST_FLOATS[] = {
    // Die 5 Echtzeit-Kanaele (Joystick / PS4-Controller / Tastatur).
    {  0, "Fahrt_Y", "slider", -100.0f, 100.0f, 1.0f, 0.0f, "Fahren" },
    {  1, "Fahrt_X", "slider", -100.0f, 100.0f, 1.0f, 0.0f, "Fahren" },
};
static constexpr size_t PARAM_FAST_FLOATS_COUNT =
    sizeof(PARAM_FAST_FLOATS) / sizeof(PARAM_FAST_FLOATS[0]);


// ══════════════════════════════════════════════════════════════════════════
//  2) Joysticks im Parameter-Tab (je zwei Parameter zu einem Pad gebuendelt)
// ══════════════════════════════════════════════════════════════════════════
//  Felder: name, source ("fast"|"slow"), x_index, y_index,
//          x_min, x_max, y_min, y_max, return_to_center

static const JoystickDef PARAM_JOYSTICKS[] = {
    // x = Fast-Param 1, y = Fast-Param 0 -- genau die Reihenfolge, mit der
    // test/MotorControll_Test.cpp Winkel und Betrag rechnet.
    { "Fahrtrichtung", "fast", 1, 0, -100.0f, 100.0f, -100.0f, 100.0f, true },
};
static constexpr size_t PARAM_JOYSTICKS_COUNT =
    sizeof(PARAM_JOYSTICKS) / sizeof(PARAM_JOYSTICKS[0]);


// ══════════════════════════════════════════════════════════════════════════
//  3) Feste Kanalnamen — hier leer
// ══════════════════════════════════════════════════════════════════════════
//  Alle Systemkanaele bekommen Namen und Einheit in systemlib::setupPDS()
//  (PDS.bind(name, zeiger, PDS_CH_..., einheit)). Ein zweiter Ort fuer
//  dieselben Namen waere nur eine zweite Stelle, an der sie veralten.

static const ChannelNameDef CHANNEL_NAMES[] = {
    // {PDS_CH_..., "Name", "Einheit"},
};
static constexpr size_t CHANNEL_NAMES_COUNT = sizeof(CHANNEL_NAMES) / sizeof(CHANNEL_NAMES[0]);


// ══════════════════════════════════════════════════════════════════════════
//  4) Ansichten — die Systemansicht der GUI
// ══════════════════════════════════════════════════════════════════════════
//  Jede Ansicht ist eine Gruppe: ein Platinenbild mit Textfeldern DARAUF und
//  eine Spalte mit Widgets (Zeiger, Drehanzeigen, Tabellen) DANEBEN.
//
//  Positionen sind Prozent der Bildflaeche: x = 0 links … 100 rechts,
//  y = 0 oben … 100 unten. Sie gelten damit fuer jede Fenstergroesse.
//
//  ── Bausteine (Makros weiter unten) ─────────────────────────────────────
//    PDS_ANSICHT (g, name, "image=N")          Ansicht g heisst so, Bild N
//    PDS_TEXT    (g, label, kanal, x, y, stil) EIN Wert auf dem Bild
//    PDS_RING    (g, name, x, y, extra)        viele Werte auf einem Kreis
//    PDS_PUNKTE  (g, name, extra)              viele Werte an freien Punkten
//    PDS_RASTER  (g, name, x, y, extra)        viele Werte als Block
//    PDS_ZEIGER  (g, label, kanal, min, max)   Balken                 (Spalte)
//    PDS_DREHUNG (g, label, kanal, max)        Drehanzeige, +/-       (Spalte)
//    PDS_VEKTOR  (g, label, k_winkel, k_betrag, max)  Pfeil           (Spalte)
//    PDS_TABELLE (g, titel, "kanaele")         Wertetabelle           (Spalte)
//    PDS_FELD    (g, label, extra)             Spielfeld mit 2 Objekten
//
//  ── `extra` / `stil`: "schluessel=wert;schluessel=wert" ─────────────────
//    Darstellung einer Textbox (alle Textarten):
//      anchor=c        x/y ist die MITTE der Box (sonst linke obere Ecke)
//      size=12         Schriftgroesse bei 800 px Bildbreite, skaliert mit
//      dec=0           Nachkommastellen
//      color=#19f3ec   feste Farbe
//      cmode=thr       Box nach dem Wert einfaerben, Schwelle cthr:
//                        Wert <  cthr -> clow,  Wert >= cthr -> chigh
//      cmode=lin       ... oder als Verlauf von cmin (clow) bis cmax (chigh)
//      cch=12          Farbe nach einem ANDEREN Kanal als dem angezeigten
//    Bloecke (Ring, Punkte, Raster):
//      channels=50-97  Kanalliste, Bereiche mit '-', mehrere mit ','
//      prefix=IR       Beschriftung "IR1", "IR2", …  (leer: nur "1", "2", …)
//      labels=0        gar keine Beschriftung, nur der Wert
//    Ring:     r=38 (Radius in % der Bildbreite)   start=11.25 (Winkel des
//              ersten Kanals, 0 = oben, im Uhrzeigersinn)   step=22.5
//    Punkte:   pts=x:y,x:y,…   der i-te Punkt gehoert zum i-ten Kanal
//    Raster:   cols=2;dx=22;dy=5

#define PDS_ANSICHT(g, name, extra)             { g, "group",    name,  -1, -1, 0.0f, 0.0f, -1.0f, -1.0f, extra }
#define PDS_TEXT(g, label, ch, x, y, stil)      { g, "text",     label, ch, -1, 0.0f, 0.0f, x, y, stil }
#define PDS_RING(g, name, x, y, extra)          { g, "textring", name,  -1, -1, 0.0f, 0.0f, x, y, extra }
#define PDS_PUNKTE(g, name, extra)              { g, "textpts",  name,  -1, -1, 0.0f, 0.0f, -1.0f, -1.0f, extra }
#define PDS_RASTER(g, name, x, y, extra)        { g, "textgrid", name,  -1, -1, 0.0f, 0.0f, x, y, extra }
#define PDS_ZEIGER(g, label, ch, lo, hi)        { g, "gauge",    label, ch, -1, lo, hi }
#define PDS_DREHUNG(g, label, ch, hi)           { g, "rotation", label, ch, -1, 0.0f, hi }
#define PDS_VEKTOR(g, label, chW, chB, hi)      { g, "vector",   label, chW, chB, 0.0f, hi }
#define PDS_TABELLE(g, titel, kanaele)          { g, "table",    titel, -1, -1, 0.0f, 0.0f, -1.0f, -1.0f, kanaele }
#define PDS_FELD(g, label, extra)               { g, "bodies",   label, -1, -1, 0.0f, 0.0f, -1.0f, -1.0f, extra }

// ── Nummern der Ansichten (= Reihenfolge in der Auswahl der GUI) ──────────
#define ANS_MAIN    1
#define ANS_LINIE   2
#define ANS_IR      3
#define ANS_SWITCH  4
#define ANS_FELD    5

// ── Stile ─────────────────────────────────────────────────────────────────
//  Ein Wert auf einem Bauteil: mittig, ganze Zahl bzw. eine Nachkommastelle.
#define STIL_ZAHL   "anchor=c;size=12;dec=0"
#define STIL_KOMMA  "anchor=c;size=12;dec=1"
//  Ein/Aus: die Box wird gruen, sobald der Wert 1 ist.
#define STIL_SCHALTER \
    "anchor=c;size=12;dec=0;cmode=thr;cthr=0.5;clow=#3a4654;chigh=#a5dc6e"
//  Ein/Aus, bei dem 1 der Fehlerfall ist (rot).
#define STIL_ALARM \
    "anchor=c;size=12;dec=0;cmode=thr;cthr=0.5;clow=#3a4654;chigh=#e0524d"

//  Ab diesem Rohwert gilt ein Liniensensor als "auf der Linie" und seine Box
//  wird gelb. Muss zu LineSensorSchwelle[] in lib/include/params.h passen
//  (dort je Sensor einstellbar, derzeit ueberall 3000).
#define LINIE_SCHWELLE "3000"


static const OverlayDef CHANNEL_OVERLAYS[] = {

    // ──────────────────────────────────────────────────────────────────────
    //  4.1  Main-Platine  (bild/Bild1.png, Main V2.0)
    // ──────────────────────────────────────────────────────────────────────
    PDS_ANSICHT(ANS_MAIN, "Main-Platine", "image=1"),

    // Akku am XT60-Stecker (oben Mitte), VMOT bei den Spannungs-LEDs.
    PDS_TEXT(ANS_MAIN, "Akku_V",   PDS_CH_AKKU_V,          50.0f,  6.0f, "anchor=c;size=12;dec=2"),
    PDS_TEXT(ANS_MAIN, "Akku_mA",  PDS_CH_AKKU_I,          50.0f, 23.5f, STIL_ZAHL),
    PDS_TEXT(ANS_MAIN, "VMot_V",   PDS_CH_MOTOR_V,         83.0f,  5.0f, "anchor=c;size=12;dec=2"),
    PDS_TEXT(ANS_MAIN, "VMot_mA",  PDS_CH_MOTOR_I,         83.0f, 10.5f, STIL_ZAHL),

    // Teensy 4.0
    PDS_TEXT(ANS_MAIN, "Zyklus_us", PDS_CH_ZYKLUS_US,      38.0f, 42.0f, STIL_ZAHL),
    PDS_TEXT(ANS_MAIN, "CPU_°C",    PDS_CH_CPU_TEMP,       38.0f, 47.5f, STIL_KOMMA),
    PDS_TEXT(ANS_MAIN, "Robo_ID",   PDS_CH_ROBO_ID,        38.0f, 53.0f, STIL_ZAHL),

    // BNO055 (Heading kommt ueber den ESP32)
    PDS_TEXT(ANS_MAIN, "Heading",   PDS_CH_HEADING,        49.6f, 60.0f, STIL_KOMMA),

    // ESP32-C3 (SubCPU)
    PDS_TEXT(ANS_MAIN, "ESP_Link",  PDS_CH_ESP_LINK,       63.5f, 42.0f, STIL_SCHALTER),
    PDS_TEXT(ANS_MAIN, "ESP_us",    PDS_CH_ESP_ZYKLUS_US,  63.5f, 47.5f, STIL_ZAHL),

    // Schalter und Taster der Main-Platine (links, beim Debug-Stecker)
    PDS_TEXT(ANS_MAIN, "SW1",       PDS_CH_MAIN_SW1,       13.0f, 21.5f, STIL_SCHALTER),
    PDS_TEXT(ANS_MAIN, "BTN1",      PDS_CH_MAIN_BTN1,      10.5f, 38.0f, STIL_SCHALTER),

    // Kamera-Stecker CAM2 / CAM1
    PDS_TEXT(ANS_MAIN, "Cam2_°",    PDS_CH_CAM2_WINKEL,    15.5f, 64.5f, STIL_KOMMA),
    PDS_TEXT(ANS_MAIN, "Cam1_°",    PDS_CH_CAM1_WINKEL,    15.5f, 71.0f, STIL_KOMMA),

    // Motoren: Sperre am Motor-Stecker, Dribbler am ESCON-Modul rechts
    PDS_TEXT(ANS_MAIN, "Gesperrt",  PDS_CH_MOTOR_GESPERRT, 80.0f, 66.5f, STIL_ALARM),
    PDS_TEXT(ANS_MAIN, "Dribbler_%", PDS_CH_MOTOR_SOLL_DR, 90.0f, 50.0f, STIL_ZAHL),

    // Ballschacht (Aussparung unten Mitte): Lichtschranke und Ballbesitz
    PDS_TEXT(ANS_MAIN, "Lichtschr", PDS_CH_LICHTSCHRANKE,  50.0f, 76.0f, STIL_ZAHL),
    PDS_TEXT(ANS_MAIN, "Hat_Ball",  PDS_CH_HAT_BALL,       50.0f, 82.0f, STIL_SCHALTER),

    // Systemstatus als Block in der freien Ecke unten links
    PDS_RASTER(ANS_MAIN, "Status", 0.5f, 80.5f,
        "channels=" PDS_S(PDS_CH_TIMER) "," PDS_S(PDS_CH_ZYKLUS_ZU_LANG) ","
                    PDS_S(PDS_CH_SENSOREN_AUS) "," PDS_S(PDS_CH_SENSOREN_AUS_ESP)
        ";cols=1;dy=5;size=12;dec=0"),

    // Spalte: Versorgung, dann je Rad Soll (Ausgang) und Ist (Rueckmeldung)
    // 4S-Akku: der LTC4365 trennt bei 13,2 V, voll = 16,8 V
    PDS_ZEIGER (ANS_MAIN, "Akku [V]",  PDS_CH_AKKU_V,  13.2f, 16.8f),
    PDS_ZEIGER (ANS_MAIN, "VMot [V]",  PDS_CH_MOTOR_V, 13.2f, 16.8f),
    PDS_DREHUNG(ANS_MAIN, "Soll VL",   PDS_CH_MOTOR_SOLL_VL, 100.0f),
    PDS_DREHUNG(ANS_MAIN, "Soll VR",   PDS_CH_MOTOR_SOLL_VR, 100.0f),
    PDS_DREHUNG(ANS_MAIN, "Soll HL",   PDS_CH_MOTOR_SOLL_HL, 100.0f),
    PDS_DREHUNG(ANS_MAIN, "Soll HR",   PDS_CH_MOTOR_SOLL_HR, 100.0f),
    PDS_DREHUNG(ANS_MAIN, "Ist VL",    PDS_CH_MOTOR_IST_VL,  100.0f),
    PDS_DREHUNG(ANS_MAIN, "Ist VR",    PDS_CH_MOTOR_IST_VR,  100.0f),
    PDS_DREHUNG(ANS_MAIN, "Ist HL",    PDS_CH_MOTOR_IST_HL,  100.0f),
    PDS_DREHUNG(ANS_MAIN, "Ist HR",    PDS_CH_MOTOR_IST_HR,  100.0f),
    PDS_DREHUNG(ANS_MAIN, "Dribbler",  PDS_CH_MOTOR_SOLL_DR, 100.0f),
    PDS_TABELLE(ANS_MAIN, "Motorstrom",
        PDS_S(PDS_CH_MOTOR_STROM_VL) "-" PDS_S(PDS_CH_MOTOR_STROM_HR) "," PDS_S(PDS_CH_MOTOR_I)),
    PDS_TABELLE(ANS_MAIN, "System",
        PDS_S(PDS_CH_TIMER) "," PDS_S(PDS_CH_ZYKLUS_MS) "," PDS_S(PDS_CH_ZYKLUS_US) ","
        PDS_S(PDS_CH_ZYKLUS_ZU_LANG) "-" PDS_S(PDS_CH_ESP_ZYKLUS_US) "," PDS_S(PDS_CH_CPU_TEMP)),
    PDS_TABELLE(ANS_MAIN, "Radar (ESP)",
        PDS_S(PDS_CH_RADAR_DIST) "-" PDS_S(PDS_CH_RADAR_LETZTER)),



    // ──────────────────────────────────────────────────────────────────────
    //  4.2  Linie  (bild/Bild2.png, Bottom-Platine)
    // ──────────────────────────────────────────────────────────────────────
    //  48 Fototransistoren: Sensor 1 mittig oben, dann im Uhrzeigersinn,
    //  7,5° je Sensor. Angezeigt wird der ADC-Rohwert (0..4095); ueber der
    //  Schwelle wird die Box gelb.
    //
    //  Die Sensoren sitzen enger, als eine Zahl breit ist. Deshalb stehen die
    //  Werte abwechselnd AUSSEN (ungerade Nummern) und INNEN (gerade) neben
    //  ihrem Sensor. Die Punkte sind aus bild/Bild2.png vermessen
    //  (Sensormitte, radial um 3,4 % nach aussen bzw. 4,3 % nach innen
    //  versetzt) — ein Kreis passt nicht, weil die Platine oben ein gerades
    //  Stueck hat.
    PDS_ANSICHT(ANS_LINIE, "Linie", "image=2"),

    PDS_PUNKTE(ANS_LINIE, "Liniensensoren",
        "channels=" PDS_S(PDS_CH_LINIE_ERSTER) "-" PDS_S(PDS_CH_LINIE_LETZTER)
        ";prefix=;size=12;dec=0"
        ";cmode=thr;cthr=" LINIE_SCHWELLE ";clow=#1f3a52;chigh=#f2d94e"
        ";pts="
        "49.9:11.7,53.9:19.4,60.1:11.8,64.1:15.8,"   // L1  .. L4
        "73.8:8.7,74.9:17.5,84.3:15.5,82.4:25.0,"    // L5  .. L8
        "92.1:25.6,87.8:34.3,96.9:37.3,90.6:44.6,"   // L9  .. L12
        "98.6:49.9,90.6:55.3,97.0:62.5,87.8:65.6,"   // L13 .. L16
        "92.1:74.3,82.5:74.9,84.4:84.3,74.9:82.4,"   // L17 .. L20
        "74.3:92.0,65.6:87.7,62.5:96.9,55.3:90.5,"   // L21 .. L24
        "49.9:98.5,44.6:90.5,37.4:96.9,34.3:87.7,"   // L25 .. L28
        "25.6:92.0,25.1:82.4,15.6:84.3,17.5:74.8,"   // L29 .. L32
        "7.8:74.2,12.2:65.6,3.0:62.5,9.4:55.3,"      // L33 .. L36
        "1.3:49.9,9.4:44.6,2.9:37.3,12.1:34.3,"      // L37 .. L40
        "7.8:25.6,17.5:25.0,15.6:15.5,25.0:17.4,"    // L41 .. L44
        "26.1:8.7,35.8:15.8,39.7:11.8,46.0:19.4"),   // L45 .. L48

    // Ergebnis von updateLine(), in der Aussparung in der Mitte
    PDS_TEXT(ANS_LINIE, "Linie_erkannt", PDS_CH_LINIE_ERKANNT, 50.0f, 43.0f,
        "anchor=c;size=14;dec=0;cmode=thr;cthr=0.5;clow=#3a4654;chigh=#f2d94e"),
    PDS_TEXT(ANS_LINIE, "Winkel_°",      PDS_CH_LINIE_WINKEL,  50.0f, 50.0f, "anchor=c;size=14;dec=0"),
    PDS_TEXT(ANS_LINIE, "Tiefe",         PDS_CH_LINIE_TIEFE,   50.0f, 57.0f, "anchor=c;size=14;dec=0"),

    PDS_VEKTOR (ANS_LINIE, "Linie", PDS_CH_LINIE_WINKEL, PDS_CH_LINIE_ERKANNT, 1.0f),
    PDS_TABELLE(ANS_LINIE, "Linie",
        PDS_S(PDS_CH_LINIE_WINKEL) "-" PDS_S(PDS_CH_LINIE_ERKANNT)),
    PDS_TABELLE(ANS_LINIE, "Rohwerte L1-L48",
        PDS_S(PDS_CH_LINIE_ERSTER) "-" PDS_S(PDS_CH_LINIE_LETZTER)),


    // ──────────────────────────────────────────────────────────────────────
    //  4.3  IR-Ring  (bild/Bild3.png)
    // ──────────────────────────────────────────────────────────────────────
    //  16 Sensoren im 22,5°-Raster: IR1 sitzt rechts neben "mittig oben"
    //  (11,25°), dann im Uhrzeigersinn. Die Box wird mit steigendem Rohwert
    //  orange. Die Rohwerte holt updatePDS() nur im Test-Modus
    //  (PDS_IR_RAW_PERIOD_MS in systemlib.cpp).
    PDS_ANSICHT(ANS_IR, "IR-Ring", "image=3"),

    PDS_RING(ANS_IR, "IR-Sensoren", 50.0f, 50.0f,
        "channels=" PDS_S(PDS_CH_IR_ERSTER) "-" PDS_S(PDS_CH_IR_LETZTER)
        ";r=38;start=11.25;step=22.5;prefix=IR;size=12;dec=0"
        ";cmode=lin;cmin=0;cmax=1000;clow=#22313f;chigh=#ff9800"),

    //  8 TSSP an den 45°-Stellen (0° = oben), aussen am Rand.
    PDS_RING(ANS_IR, "TSSP", 50.0f, 50.0f,
        "channels=" PDS_S(PDS_CH_TSSP_ERSTER) "-" PDS_S(PDS_CH_TSSP_LETZTER)
        ";r=47;start=0;step=45;prefix=T;size=11;dec=0"
        ";cmode=thr;cthr=0.5;clow=#3a4654;chigh=#a5dc6e"),

    // Ergebnis in der Ringmitte
    PDS_TEXT(ANS_IR, "Ball_°",     PDS_CH_BALL_WINKEL,     50.0f, 36.0f, "anchor=c;size=14;dec=1"),
    PDS_TEXT(ANS_IR, "Ball_Dist",  PDS_CH_BALL_DIST,       50.0f, 42.5f, "anchor=c;size=14;dec=0"),
    PDS_TEXT(ANS_IR, "Roh_°",      PDS_CH_BALL_ROH_WINKEL, 50.0f, 49.0f, STIL_KOMMA),
    PDS_TEXT(ANS_IR, "Roh_Dist",   PDS_CH_BALL_ROH_DIST,   50.0f, 54.5f, STIL_ZAHL),
    PDS_TEXT(ANS_IR, "Hat_Ball",   PDS_CH_HAT_BALL,        50.0f, 60.5f, STIL_SCHALTER),

    PDS_VEKTOR (ANS_IR, "Ball (roh)", PDS_CH_BALL_ROH_WINKEL, PDS_CH_BALL_ROH_DIST, 1300.0f),
    PDS_TABELLE(ANS_IR, "Ball",
        PDS_S(PDS_CH_BALL_WINKEL) "," PDS_S(PDS_CH_BALL_DIST) ","
        PDS_S(PDS_CH_BALL_ROH_WINKEL) "," PDS_S(PDS_CH_BALL_ROH_DIST) "," PDS_S(PDS_CH_HAT_BALL)),
    PDS_TABELLE(ANS_IR, "Rohwerte IR1-IR16",
        PDS_S(PDS_CH_IR_ERSTER) "-" PDS_S(PDS_CH_IR_LETZTER)),
    PDS_TABELLE(ANS_IR, "TSSP1-8",
        PDS_S(PDS_CH_TSSP_ERSTER) "-" PDS_S(PDS_CH_TSSP_LETZTER)),


    // ──────────────────────────────────────────────────────────────────────
    //  4.4  SwitchBoard  (bild/Bild4.png, DasSwitchBoard V2.0)
    // ──────────────────────────────────────────────────────────────────────
    PDS_ANSICHT(ANS_SWITCH, "SwitchBoard", "image=4"),

    // Kippschalter START
    PDS_TEXT(ANS_SWITCH, "START", PDS_CH_START, 43.6f, 44.0f,
        "anchor=c;size=14;dec=0;cmode=thr;cthr=0.5;clow=#3a4654;chigh=#a5dc6e"),

    // Taster 1..5 (fancyBTN-Statuscode, 0 = losgelassen) — Reihenfolge der
    // Punkte = Nummer auf der Platine: 1 und 2 unten, 3/4/5 darueber.
    PDS_PUNKTE(ANS_SWITCH, "Taster",
        "channels=" PDS_S(PDS_CH_BTN_ERSTER) "-" PDS_S(PDS_CH_BTN_LETZTER)
        ";prefix=B;size=12;dec=0"
        ";cmode=thr;cthr=0.5;clow=#3a4654;chigh=#a5dc6e"
        ";pts=57.5:87.5,45.2:87.5,40.8:61.6,49.7:61.6,58.6:61.6"),

    // Schiebeschalter 1..5 — abwechselnd hoeher/tiefer, sie sitzen zu eng
    PDS_PUNKTE(ANS_SWITCH, "Schalter",
        "channels=" PDS_S(PDS_CH_SW_ERSTER) "-" PDS_S(PDS_CH_SW_LETZTER)
        ";prefix=S;size=12;dec=0"
        ";cmode=thr;cthr=0.5;clow=#3a4654;chigh=#a5dc6e"
        ";pts=66.6:63.0,72.0:73.5,77.4:63.0,82.8:73.5,88.2:63.0"),

    // RCJ-Startmodul und Verbindung — auf der Flaeche des Displays
    PDS_TEXT(ANS_SWITCH, "RCJ",         PDS_CH_RCJ,         22.0f, 36.0f, STIL_SCHALTER),
    PDS_TEXT(ANS_SWITCH, "RCJ_erkannt", PDS_CH_RCJ_ERKANNT, 22.0f, 45.0f, STIL_SCHALTER),
    PDS_TEXT(ANS_SWITCH, "RCJ_Disable", PDS_CH_RCJ_DISABLE, 22.0f, 54.0f, STIL_ALARM),
    PDS_TEXT(ANS_SWITCH, "SW_gueltig",  PDS_CH_SW_GUELTIG,  22.0f, 63.0f, STIL_SCHALTER),

    PDS_TABELLE(ANS_SWITCH, "SwitchBoard",
        PDS_S(PDS_CH_START) "-" PDS_S(PDS_CH_SW_GUELTIG)),
    PDS_TABELLE(ANS_SWITCH, "Verbindung",
        PDS_S(PDS_CH_ESP_LINK) "," PDS_S(PDS_CH_SENSOREN_AUS_ESP) "," PDS_S(PDS_CH_MOTOR_GESPERRT)),


    // ──────────────────────────────────────────────────────────────────────
    //  4.5  Spielfeld  (bild/Bild5.png)
    // ──────────────────────────────────────────────────────────────────────
    //  Die GUI zeichnet im QUERFORMAT: x nach rechts (0..243 cm, Richtung
    //  gegnerisches Tor), y nach oben (0..182 cm). updatePDS() rechnet die
    //  Roboterkoordinaten dafuer um (Feld_*-Kanaele, siehe pds_channels.h).
    //  Winkel: 0° = nach rechts, positiv im Uhrzeigersinn.
    PDS_ANSICHT(ANS_FELD, "Spielfeld", "image=5"),

    PDS_FELD(ANS_FELD, "Feldposition",
        "field_x_cm=243;field_y_cm=182;goal_width_cm=60;show_image=1;"
        "body1_label=Ball;body1_color=#ff9800;body1_diameter=7;"
        "body1_channel_x=" PDS_S(PDS_CH_FELD_BALL_X) ";"
        "body1_channel_y=" PDS_S(PDS_CH_FELD_BALL_Y) ";"
        "body2_label=Roboter;body2_color=#4ec9b0;body2_diameter=18;"
        "body2_channel_x=" PDS_S(PDS_CH_FELD_ROBO_X) ";"
        "body2_channel_y=" PDS_S(PDS_CH_FELD_ROBO_Y) ";"
        "body2_channel_angle=" PDS_S(PDS_CH_HEADING)),
};
static constexpr size_t CHANNEL_OVERLAYS_COUNT = sizeof(CHANNEL_OVERLAYS) / sizeof(CHANNEL_OVERLAYS[0]);


// ══════════════════════════════════════════════════════════════════════════
//  5) Einstellungen der OBERFLAECHE, die der Roboter vorgibt
// ══════════════════════════════════════════════════════════════════════════
//  Derselbe Punktpfad wie in der settings.json der GUI; der Typ ergibt sich
//  aus dem geschriebenen Wert:
//      { "ui.dark",                true      }   Wahrheitswert
//      { "plotter.historySeconds", 20        }   Zahl
//      { "theme.colors.dark.bg",   "#101010" }   Text/Farbe
//
//  Wirkt nur, wenn in der GUI "Einstellungen vom Teensy uebernehmen"
//  eingeschaltet ist (ui.autoApplyTeensySettings, Standard: aus).
//  "network.*" verwirft die GUI grundsaetzlich. Alle Schluessel:
//  lib/PDS/README.md, Abschnitt "Die Oberflaeche vom Roboter aus einstellen".

#define PDS_HAS_GUI_SETTINGS 1
static const SettingDef GUI_SETTINGS[] = {
    // Akkuanzeige in der Kopfzeile der GUI
    { "battery.enabled",          true          },
    { "battery.channel",          PDS_CH_AKKU_V },
    // Schwellen fuer den 4S-Akku der Main V2.0. Der LTC4365 trennt bei
    // 13,2 V; "kritisch" liegt mit 13,6 V (3,4 V/Zelle) wie in CheckSystems
    // (CHK_AKKU_V_LEER) knapp darueber, damit die Warnung vor dem Abschalten kommt.
    { "battery.warn_below",       14.0f         },   // 3,5 V/Zelle
    { "battery.critical_below",   13.6f         },
};
static constexpr size_t GUI_SETTINGS_COUNT =
    sizeof(GUI_SETTINGS) / sizeof(GUI_SETTINGS[0]);
