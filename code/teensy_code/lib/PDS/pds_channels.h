#pragma once

/* ============================================================
 *  pds_channels.h — der Kanalplan dieses Roboters
 * ============================================================
 *
 *  EINE Stelle fuer alle festen PDS-Kanalnummern. Benutzt wird sie von
 *
 *      lib/systemlib/systemlib.cpp   setupPDS() bindet die Werte an die Kanaele
 *      lib/PDS/channel_config.h      die Ansichten der GUI zeigen auf die Kanaele
 *
 *  Vorher standen die Nummern an beiden Stellen als nackte Zahlen. Wer in
 *  setupPDS() etwas verschob, musste channel_config.h von Hand nachziehen —
 *  und merkte den vergessenen Rest erst an einer falschen Anzeige.
 *
 *  Bewusst #define und kein enum: die Overlays brauchen die Nummern auch als
 *  TEXT ("channels=50-97"), und das geht nur ueber den Praeprozessor
 *  (PDS_S(...) weiter unten).
 *
 *  Diese Datei gehoert dem Roboter. tools/sync_pds.py fasst sie nicht an.
 *
 *  ── Aufteilung ──────────────────────────────────────────────────────────
 *      0 ..  15   System, Versorgung, Ball
 *     16 ..  19   Feldposition
 *     20 ..  35   Motoren (Ist, Soll, Strom), Schalter der Main-Platine
 *     36 ..  49   Kameras, Lichtschranke, Linie (Ergebnis), Feldansicht
 *     50 ..  97   Liniensensoren 1 – 48 (98/99 Reserve)
 *    100 .. 115   IR-Ring, Rohwerte 1 – 16
 *    116 .. 123   IR-Ring, TSSP 1 – 8
 *    124 .. 138   SwitchBoard
 *    140 .. 155   Radar (Werte kommen per SerialSync vom ESP32)
 *    156 .. 167   Motor-Diagnose: ESCON-Rohspannungen, Ist-Richtung
 *    168 .. 193   frei fuer den Sketch: PDS.plot() / PDS.track()
 *                 (-DPDS_AUTO_CHANNEL_BASE=168 in platformio.ini)
 *    194 .. 199   PDS.enableSelfDiagnostics(), falls benutzt
 * ============================================================ */

// ── System ────────────────────────────────────────────────────────────────
#define PDS_CH_TIMER             0   // s     Laufzeit seit Start
#define PDS_CH_AKKU_V            1   // V     INA219 Akku
#define PDS_CH_AKKU_I            2   // mA
#define PDS_CH_MOTOR_V           3   // V     INA219 VMOT
#define PDS_CH_MOTOR_I           4   // mA
#define PDS_CH_HEADING           5   // °     BNO055 (kommt vom ESP)
#define PDS_CH_CPU_TEMP          6   // °C    Chiptemperatur des Teensy
#define PDS_CH_ESP_LINK          7   // 0/1   SerialSync zum ESP32 steht
#define PDS_CH_BALL_WINKEL       8   // °     feldbezogen
#define PDS_CH_ZYKLUS_MS         9   // ms
#define PDS_CH_ZYKLUS_US        10   // us
#define PDS_CH_BALL_DIST        11   //       0 = kein Ball
#define PDS_CH_ZYKLUS_ZU_LANG   12   //       Zaehler: Zyklen > CYCLE_WARN_US
#define PDS_CH_SENSOREN_AUS     13   //       Bitfeld SensorBitTeensy
#define PDS_CH_SENSOREN_AUS_ESP 14   //       Bitfeld SensorBitEsp
#define PDS_CH_ESP_ZYKLUS_US    15   // us    Zykluszeit des ESP32

// ── Feldposition ──────────────────────────────────────────────────────────
#define PDS_CH_POS_X            16   // cm    0..182, links -> rechts
#define PDS_CH_POS_Y            17   // cm    0..243, eigenes Tor -> gegnerisches
#define PDS_CH_POS_GUETE        18   // 0..1
#define PDS_CH_POS_AM_TOR       19   // 0/1

// ── Motoren ───────────────────────────────────────────────────────────────
//  Reihenfolge ueberall VL, VR, HL, HR — die Ansichten zaehlen von _VL aus.
#define PDS_CH_MOTOR_IST_VL     20   // %     Rueckmeldung ESCON (Drehzahl)
#define PDS_CH_MOTOR_IST_VR     21
#define PDS_CH_MOTOR_IST_HL     22
#define PDS_CH_MOTOR_IST_HR     23
#define PDS_CH_MOTOR_SOLL_VL    24   // %     Sollwert mit Vorzeichen (+ = Dir true)
#define PDS_CH_MOTOR_SOLL_VR    25
#define PDS_CH_MOTOR_SOLL_HL    26
#define PDS_CH_MOTOR_SOLL_HR    27
#define PDS_CH_MOTOR_SOLL_DR    28   // %     Dribbler
#define PDS_CH_MOTOR_GESPERRT   29   // 0/1   Kill-Schalter bzw. SwitchBoard fehlt
#define PDS_CH_MAIN_SW1         30   // 0/1   SWITCH1, Motor-Expander IC7 P6
#define PDS_CH_MAIN_BTN1        31   // 0/1   BUTTON1, Motor-Expander IC7 P7
#define PDS_CH_MOTOR_STROM_VL   32   //       Rueckmeldung ESCON (Strom)
#define PDS_CH_MOTOR_STROM_VR   33
#define PDS_CH_MOTOR_STROM_HL   34
#define PDS_CH_MOTOR_STROM_HR   35

// ── Kameras, Lichtschranke ────────────────────────────────────────────────
#define PDS_CH_CAM1_WINKEL      36   // °
#define PDS_CH_CAM2_WINKEL      37   // °
#define PDS_CH_LICHTSCHRANKE    38   //       ADC-Rohwert LDR_IN
#define PDS_CH_ROBO_ID          39   // 0/1   Pin ROBO_ID

// ── Linie (Ergebnis von updateLine()) ─────────────────────────────────────
#define PDS_CH_LINIE_WINKEL     40   // °
#define PDS_CH_LINIE_TIEFE      41
#define PDS_CH_LINIE_ERKANNT    42   // 0/1

// ── Ball (Rohwerte des IR-Rings) ──────────────────────────────────────────
#define PDS_CH_BALL_ROH_WINKEL  43   // °     roboterbezogen
#define PDS_CH_BALL_ROH_DIST    44
#define PDS_CH_HAT_BALL         49   // 0/1

// ── Feldansicht ───────────────────────────────────────────────────────────
//  Die GUI zeichnet das Feld im Querformat: x nach rechts, y nach oben. Der
//  Roboter rechnet im Hochformat (Y = Spielrichtung). Diese vier Kanaele sind
//  die fertig umgerechneten Bildschirm-Koordinaten:
//      Feld_X = Pos_Y            Feld_Y = POS_FIELD_X_CM - Pos_X
#define PDS_CH_FELD_ROBO_X      45   // cm
#define PDS_CH_FELD_ROBO_Y      46   // cm
#define PDS_CH_FELD_BALL_X      47   // cm
#define PDS_CH_FELD_BALL_Y      48   // cm

// ── Liniensensoren: Rohwerte der 6 ADC108S102 ─────────────────────────────
//  Sensor 1 sitzt mittig oben, danach im Uhrzeigersinn, 7,5° je Sensor
//  (line_array[0] .. line_array[47]).
#define PDS_CH_LINIE_ERSTER     50
#define PDS_CH_LINIE_LETZTER    97
#define PDS_LINIE_ANZAHL        48
//  98, 99: Reserve

// ── IR-Ring ───────────────────────────────────────────────────────────────
//  IR1 sitzt rechts neben "mittig oben", danach im Uhrzeigersinn, 22,5° je
//  Sensor.
#define PDS_CH_IR_ERSTER       100
#define PDS_CH_IR_LETZTER      115
#define PDS_IR_ANZAHL           16
#define PDS_CH_TSSP_ERSTER     116
#define PDS_CH_TSSP_LETZTER    123
#define PDS_TSSP_ANZAHL          8

// ── SwitchBoard ───────────────────────────────────────────────────────────
#define PDS_CH_START           124   // 0/1   Kippschalter START
#define PDS_CH_SW_ERSTER       125   // 0/1   Schiebeschalter 1..5
#define PDS_CH_SW_LETZTER      129
#define PDS_CH_BTN_ERSTER      130   //       Taster 1..5, fancyBTN-Statuscode
#define PDS_CH_BTN_LETZTER     134
#define PDS_CH_RCJ             135   // 0/1   Startsignal des RCJ-Moduls
#define PDS_CH_RCJ_ERKANNT     136   // 0/1   RCJ-Modul steckt
#define PDS_CH_RCJ_DISABLE     137   // 0/1   Schiebeschalter "Disable"
#define PDS_CH_SW_GUELTIG      138   // 0/1   SwitchBoard-Daten gueltig

// ── Radar (XM125, Werte kommen per SerialSync vom ESP32) ──────────────────
//  Je Einbauposition ein 4er-Block, Reihenfolge wie RadarPos in
//  lib/RadarArray auf dem ESP: 1 = Vo (vorne), 2 = Re (rechts),
//  3 = Hi (hinten), 4 = Li (links).
#define PDS_CH_RADAR_DIST      140   // Radar_Dist_Vo .. _Li, Peak 0 (Counts, KEIN mm)
#define PDS_CH_RADAR_STAERKE   144   // Radar_Staerke_Vo .. _Li [mdB]
#define PDS_CH_RADAR_PEAKS     148   // Radar_Peaks_Vo .. _Li (0 = nichts gesehen)
#define PDS_CH_RADAR_OK        152   // Radar_OK_Vo .. _Li (Sensor antwortet)
#define PDS_CH_RADAR_LETZTER   155

// ── Motor-Diagnose (ESCON-Rueckmeldung roh) ─────────────────────────────────
#define PDS_CH_MOTOR_AO_DREHZ  156   // mV    Motor_AO_Drehz_VL .. _HR: Rohspannung ESCON AO2 (0..3300, Mitte 1650 = steht)
#define PDS_CH_MOTOR_AO_STROM  160   // mV    Motor_AO_Strom_VL .. _HR: Rohspannung ESCON AO1
#define PDS_CH_MOTOR_RICHTUNG  164   // -1/0/+1 Motor_Richtung_VL .. _HR: Ist-Drehrichtung (0 = steht)
#define PDS_CH_MOTOR_DIAG_LETZTER 167

// ── Sketch ────────────────────────────────────────────────────────────────
//  Erster freier Kanal. Muss zu -DPDS_AUTO_CHANNEL_BASE in platformio.ini
//  passen (setupPDS() prueft das beim Uebersetzen).
#define PDS_CH_SKETCH_ERSTER   168


// ── Kanalnummer als Text ──────────────────────────────────────────────────
//  PDS_S(PDS_CH_LINIE_ERSTER) -> "50". Gebraucht fuer die Kanallisten der
//  Overlays:   "channels=" PDS_S(PDS_CH_LINIE_ERSTER) "-" PDS_S(PDS_CH_LINIE_LETZTER)
#define PDS_S_(x) #x
#define PDS_S(x)  PDS_S_(x)
