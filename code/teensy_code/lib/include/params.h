#pragma once
#include <Arduino.h>

// Wire  = "ESP"-Bus (Teensy 18/19): BNO055 und alles am I2C-INTERCON
// Wire1 = "TNS"-Bus (Teensy 16/17): Portexpander und INA219 der Main-Platine
#define I2C_IR Wire1
#define I2C_SW Wire1
#define I2C_MAIN Wire1

#define IR_ADDRESS 0x0A

#define INA_MAIN_ADDRESS 0x40  // Akku VBAT-4S
#define INA_MOTOR_ADDRESS 0x41 // VMOT
#define INA_DRIB_ADDRESS 0x45  // VDrib (in systemlib noch nicht ausgelesen)

#define EXP_MO34_ADDRESS 0x20  // IC7: MO3, MO4, SWITCH1/BUTTON1
#define EXP_MO12_ADDRESS 0x22  // IC9: MO1, MO2, Dribbler
#define EXP_POWER_ADDRESS 0x23 // IC8: Freigaben
#define SW_SWITCH_ADDRESS 0x26 // SwitchBoard IC1: SW1-5, Start, RCJ (Jumper JP1-3)
#define SW_BUTTON_ADDRESS 0x27 // SwitchBoard IC2: BTN1-5, RCJ-Out (Jumper JP4-6)

// ── Feldgeometrie [cm] ───────────────────────────────────────────────────────
// Masse nach RCJ_SF23, gemessen von Wandinnenseite zu Wandinnenseite -- also
// genau die Strecke, die die Radarsensoren sehen. Nullpunkt ist die linke
// untere Ecke am eigenen Tor (siehe Coding_Rules.md, dort 0-182 / 0-243).
static constexpr float POS_FIELD_X_CM = 182.0f; ///< Breite: linke Wand -> rechte Wand
static constexpr float POS_FIELD_Y_CM = 243.0f; ///< Laenge: Wand am eigenen Tor -> Wand am gegnerischen Tor

// ── Hardware ein/aus ─────────────────────────────────────────────────────────
// 1 = wird in systemlib::initialize() eingerichtet und in readSensors() gelesen,
// 0 = wird komplett uebersprungen (kein Buszugriff, keine Wartezeit). Die
// Messwerte bleiben dann auf 0 stehen. Gedacht zum Testen mit abgesteckten
// Platinen oder zum Eingrenzen, wer die Zykluszeit/den Start ausbremst.
// Ueberschreibbar per build_flags, z. B. -DSYS_EN_RADAR=0
#ifndef SYS_EN_LINE
#define SYS_EN_LINE 1        // 6x ADC108S102 der Linienplatinen
#endif
#ifndef SYS_EN_POWER
#define SYS_EN_POWER 1       // INA219 Akku/Motor (Spannung, Strom)
#endif
#ifndef SYS_SWITCHBOARD_ON_ESP
#define SYS_SWITCHBOARD_ON_ESP 0 // 1 = SwitchBoard haengt am I2C des ESP32 (Radar-Bus); Zustand kommt per SerialSync (SW_Bits)
#endif
#ifndef CYCLE_WARN_US
#define CYCLE_WARN_US 10000 // Zyklus (readSensors -> readSensors) laenger als das [us] -> Zaehler cycleOverCount
#endif
#ifndef SW_FAILSAFE_KILL
#define SW_FAILSAFE_KILL 1       // 1 = Motoren stoppen, solange ESP-Link fehlt oder der ESP das SwitchBoard nicht lesen kann
#endif

// ── Fahr-Vorzeichen (am Roboter nachmessen, wirken in lib/Move/Move.cpp) ─────
// MOVE_FWD_SIGN: -1 setzen, wenn der Roboter RUECKWAERTS faehrt, wo er vorne
//               fahren soll (SW3 "gerade ausfahren"). Wirkt auf den
//               Vorwaertsanteil in Move::setOmniWheelDir() (frueher MOVE_VY_SIGN).
// MOVE_OMEGA_SIGN: Vorzeichen des Drehanteils im Rad-Mix (Move.cpp). Am
//               Roboter nachgemessen (Motor-Test, SW5): eine Drehung im
//               Uhrzeigersinn (von oben) erhoht den BNO-OrbitDir, und der
//               unveraenderte Omega-Anteil (+1) dreht in dieselbe Richtung.
//               Der PID-Ausgang (error = soll - ist) muss deshalb mit +1 in
//               den Mix; -1 invertiert die Regelung -> der Heading-Regler
//               laeuft davon (SW1: Roboter dreht vom Sollwinkel weg).
#ifndef MOVE_FWD_SIGN
#ifdef MOVE_VY_SIGN
#define MOVE_FWD_SIGN MOVE_VY_SIGN // alter Name aus build_flags weiter gueltig
#else
#define MOVE_FWD_SIGN 1
#endif
#endif
#ifndef MOVE_OMEGA_SIGN
#define MOVE_OMEGA_SIGN 1
#endif

// HEADING_PID_D_SIGN: Vorzeichen des D-Anteils im Heading-PID
//               (systemlib::setupHeadingController, PIDConfig::dSign).
//               Am Roboter festgestellt (18.12.26): mit +1 (Lehrbuch) wirkte der
//               D-Anteil falsch herum -- mehr Kd machte die Regelung unruhiger
//               statt ruhiger. -1 dreht ihn um; P bleibt unberuehrt.
#ifndef HEADING_PID_D_SIGN
#define HEADING_PID_D_SIGN -1
#endif

// ── Motor-Rueckmeldung (ESCON-Analogausgaenge ueber den Motor-ADC) ─────────
// MOTOR_RPM_FULLSCALE: Speed_real bei 0 V / 3,3 V am Drehzahl-Ausgang (= -/+ 100 %),
//   siehe ADC108S102::scaleMotorRpm(). MOTOR_RUN_THRESHOLD: ab diesem |Speed_real|
//   gilt ein Rad als drehend (is_running, Richtung Dir_real) -- liegt ueber der
//   Totzone von scaleMotorRpm (1600..1700 mV = ca. +-180).
#ifndef MOTOR_RPM_FULLSCALE
#define MOTOR_RPM_FULLSCALE 6000.0f
#endif
#ifndef MOTOR_RUN_THRESHOLD
#define MOTOR_RUN_THRESHOLD 200.0f
#endif
// Gueltiger Bereich der ESCON-Ausgaenge [mV]. Ein richtig konfigurierter Ausgang
// steht im Stillstand bei ~1650 mV. Liegt er am Anschlag (0 V / 3,3 V), liefert
// der ESCON nichts (keine Versorgung, Analogausgang in ESCON Studio nicht
// konfiguriert, Leitung offen) -- dann gilt die Rueckmeldung als ungueltig:
// Speed_real = 0 statt -6000 (sonst -100 % im PDS und Odometrie-Drift am ESP).
#ifndef MOTOR_AO_VALID_MIN_MV
#define MOTOR_AO_VALID_MIN_MV 100
#endif
#ifndef MOTOR_AO_VALID_MAX_MV
#define MOTOR_AO_VALID_MAX_MV 3200
#endif

// ── Rad-Kalibrierung (wirken in lib/Move/Move.cpp) ─────────────────────────
// WHEEL_SIGN_*: Dreht ein Rad elektrisch falsch herum (Fahrtest SW2 liefert
//   schraege/rueckwaertige Fahrt, siehe docs/Tastenbelegung.md), das Vorzeichen
//   des Rades auf -1 setzen. Kalibrieren mit SW2 (geradeaus) + SW1 (Rotation
//   muss rein auf der Stelle bleiben).
#ifndef WHEEL_SIGN_VL
#define WHEEL_SIGN_VL 1
#endif
#ifndef WHEEL_SIGN_VR
#define WHEEL_SIGN_VR 1
#endif
#ifndef WHEEL_SIGN_HL
#define WHEEL_SIGN_HL 1
#endif
#ifndef WHEEL_SIGN_HR
#define WHEEL_SIGN_HR 1
#endif
// MOVE_WHEEL_ANGLE_OFFSET [Grad]: faehrt der Roboter schraeg in KONSTANTEM
//   Winkel (z.B. immer ~45 Grad daneben), obwohl alle Vorzeichen stimmen,
//   hier den beobachteten Winkel eintragen (Vorzeichen ausprobieren).
#ifndef MOVE_WHEEL_ANGLE_OFFSET
#define MOVE_WHEEL_ANGLE_OFFSET 0.0f
#endif
#ifndef SYS_EN_SWITCHBOARD
#define SYS_EN_SWITCHBOARD 1 // SwitchBoard: Schalter, Taster, Start, RCJ-Modul
#endif
#ifndef ADC_SPI_HZ
#define ADC_SPI_HZ 16000000   // SPI-Takt [Hz] aller ADC108S102 (Motor-ADC und Linien-ADCs). Datenblatt: 8..16 MHz
#endif
#ifndef SYS_LINE_ADC_BURST
#define SYS_LINE_ADC_BURST 1    // 1 = Linien-ADCs je ADC als ein Burst (Transaktion + Decoder einmal) statt 48 Einzelzugriffe; gleiche Werte, weniger Overhead
#endif
#ifndef SYS_MOTOR_ADC_INORDER
// 1 = Motor-ADC als In-Order-Burst (korrekte Pipeline-Zuordnung, Standard).
// 0 = alte Einzelzugriffe: der ADC108S102 ist gepipelinet und comandlist[k] waehlt Kanal k+1,
//     dadurch landeten Drehzahl/Strom auf dem FALSCHEN Motor (z.B. VL_Ist = Drehzahl von HR)
//     -- im PDS zeigte der laufende Motor keine Rueckmeldung. Nur zum Vergleich.
#define SYS_MOTOR_ADC_INORDER 1
#endif
#ifndef SYS_EN_MOTORS
#define SYS_EN_MOTORS 1      // Motor-Expander (ESCON-Freigaben) und Motor-ADC; 0 = PWM bleibt auf 0
#endif

// HINWEIS: Die Linienerkennung nutzt keine festen Schwellen mehr, sondern dynamische je Sensor
// (lib/LineDetector, Parameter dort als LINE_* per build_flags aenderbar). Das Array unten wird von
// updateLine() nicht mehr gelesen; es bleibt nur als Richtwert fuer CheckSystems / die PDS-Faerbung.
const uint16_t LineSensorSchwelle[48] = 
{3000,3000,3000,3000,3000,3000,3000,3000 // pex1
,3000,3000,3000,3000,3000,3000,3000,3000 // pex2
,3000,3000,3000,3000,3000,3000,3000,3000 // pex3
,3000,3000,3000,3000,3000,3000,3000,3000 // pex4
,3000,3000,3000,3000,3000,3000,3000,3000 // pex5
,3000,3000,3000,3000,3000,3000,3000,3000}; // pex6

/* ========================================================================
 * Speed-Pattern fuer systemlib::moveToPoint()   -> in params.h einfuegen
 *
 * Ein Pattern beschreibt nur den VERLAUF der Geschwindigkeit ueber den
 * Fahrweg. Fortschritt p = 0 (Start) ... 1 (Ziel), f(p) = 0 ... 1.
 * Gefahren wird:   Speed = MinSpeed + (MaxSpeed - MinSpeed) * f(p)
 * ===================================================================== */
#define SPattern_Linear         0   // f = 1 - p             linear bremsen: Max am Start -> Min am Ziel
#define SPattern_LinearUp       1   // f = p                 linear beschleunigen: Min am Start -> Max am Ziel
#define SPattern_Constant       2   // f = 1                 konstant MaxSpeed (Halt erst im Zielkreis)
#define SPattern_Trapezoid      3   // 20 % hoch, Reise, 40 % runter
#define SPattern_Triangle       4   // hoch bis zur Mitte, dann runter
#define SPattern_QuadDecel      5   // f = (1-p)^2           frueh bremsen, sanfter Auslauf
#define SPattern_ConstDecel     6   // f = sqrt(1-p)         konstante Verzoegerung (spaet bremsen)
#define SPattern_SmoothStep     7   // weiche S-Kurve runter (ruckfrei an Start und Ziel)
#define SPattern_Cosine         8   // Cosinus-Rampe runter
#define SPattern_Sine           9   // sin(pi*p): weich hoch, Spitze in der Mitte, weich runter
#define SPattern_SCurve         10  // weich anfahren, Reise, weich bremsen
#define SPattern_LateBrake      11  // Vollgas bis 70 %, dann weich runter
#define SPattern_FastThenCrawl  12  // Vollgas bis 50 %, dann runter, letzte 30 % Schleichfahrt (Min)
#define SPattern_QuadUp         13  // f = p^2               Anlauf, am Ziel schnell (Rammen)
#define SPattern_CubicUp        14  // f = p^3               noch spaeter beschleunigen
#define SPattern_Expo           15  // exponentiell abklingend
#define SPattern_Stairs         16  // 4 Stufen: 100 / 67 / 33 / 0 %
#define SPattern_Wave           17  // Sinus-Welle mit abklingender Huellkurve
#define SPattern_Pulse          18  // abwechselnd Max / Min (5 Perioden)
#define SPattern_COUNT          19

/* Feineinstellung moveToPoint */
#define MOVE_ARRIVE_CM          4.0f    // Zielkreis: darin Speed = 0
#define MOVE_ARRIVE_HYST_CM     3.0f    // erst ausserhalb Zielkreis + Hysterese wird nachgefahren
#define MOVE_MAX_ACCEL_PCT_S    10000.0f  // max. Zunahme des Speed [%/s], 0 = aus (Bremsen ist nie begrenzt)
#define MOVE_RESTART_GAP_MS     200     // Pause zwischen zwei Aufrufen, ab der das Pattern neu startet
#define MOVE_TARGET_TOL_CM      3.0f    // Zielaenderung bis zu diesem Wert startet das Pattern NICHT neu


#define D_Mode_Test 0
#define D_Mode_Game 1

// Test = PDS-Telemetrie an (setupPDS(), PDS.update()), Game = alles davon
// herausuebersetzt. Ueberschreibbar per build_flags: -DDPDS_Mode=D_Mode_Test
#ifndef DPDS_Mode
#define DPDS_Mode D_Mode_Test
#endif

// ── Meldungen im PDS-Logbuch (systemlib::updateDiagnose(), nur Test-Modus) ──
#define DIAG_START_MS    5000   // so lange nach dem Einschalten keine Pruefung (ESP/Radar/Kameras fahren hoch)
#define DIAG_PRUEF_MS    100    // Pruefabstand, je Durchlauf hoechstens eine Meldung
#define DIAG_ENTPRELL_MS 500    // Stoerung muss so lange anstehen, bevor sie gemeldet wird
#define DIAG_FEHLER_MS   5000   // Fehler (Sensor ausgefallen) wiederholen
#define DIAG_WARN_MS     10000  // Warnungen (unplausibler Wert) wiederholen
#define DIAG_INFO_MS     10000  // Telemetrie-Info
#define DIAG_AKKU_DA_V   5.0f   // darunter: kein Akku angeschlossen, keine Warnung
#define DIAG_AKKU_MIN_V  14.0f  // 4S, 3,5 V/Zelle (wie battery.warn_below in channel_config.h)
#define DIAG_AKKU_MAX_V  17.4f  // 4S voll = 16,8 V (wie CHK_AKKU_V_MAX in CheckSystems)
#define DIAG_CPU_TEMP_C  80.0f  // siehe platformio.ini (f_cpu)
#define DIAG_POS_TOL_CM  10.0f  // Position darf so weit ausserhalb des Feldes liegen
#define DIAG_MOTOR_MIN_PCT 20   // Motor-Rueckmeldung erst ab diesem Sollwert [%] pruefen

// Logik
#define IR_DISTANCE_SCHWELLE 100 // giveHasBall(): Ballabstand (IR_Distance, mm) darunter = Ball am Kicker
#define IR_BALL_SEEN_RAW 25      // IR-Rohabstand darueber = Ball gesehen (readIR(), giveHasBall())
#define HAS_BALL_ANGLE 10.0f     // giveHasBall(): Ball hoechstens so weit [Grad] neben der Robotervorderseite

// ── SensorGuard (lib/SensorGuard): Sensoren bei zu langem Zyklus einzeln abschalten ──
// Bit-Nummern im Abschalt-Bitfeld. ESP-Seite (wird per SerialSync als Sensor_Mask an den Teensy gesendet):
enum SensorBitEsp : uint8_t { SB_ESP_RADAR0 = 0, /* ..3 = Radar 0..3 */ SB_ESP_BNO = 4, SB_ESP_SWITCH = 5, SB_ESP_LINK = 6 };
// Teensy-Seite:
enum SensorBitTeensy : uint8_t { SB_T_IR = 0, SB_T_LINE = 1, SB_T_EXP = 2, SB_T_INA = 3 };

// Zeitbudget je Zugriff [us]. Ueberschreitet ein Sensor es bei einem langen Zyklus 3x in Folge, wird NUR er abgeschaltet.
#ifndef SG_BUDGET_RADAR_US
#define SG_BUDGET_RADAR_US 3000
#endif
#ifndef SG_BUDGET_BNO_US
#define SG_BUDGET_BNO_US 3000
#endif
#ifndef SG_BUDGET_SWITCH_US
#define SG_BUDGET_SWITCH_US 3000
#endif
#ifndef SG_BUDGET_LINK_US
#define SG_BUDGET_LINK_US 4000
#endif
#ifndef SG_BUDGET_IR_US
#define SG_BUDGET_IR_US 2500
#endif
#ifndef SG_BUDGET_LINE_US
#define SG_BUDGET_LINE_US 2500
#endif
#ifndef SG_BUDGET_EXP_US
#define SG_BUDGET_EXP_US 2500
#endif
#ifndef SG_BUDGET_INA_US
#define SG_BUDGET_INA_US 4000
#endif
// Wiederanlauf eines abgeschalteten Sensors: erst nach SG_RETRY_MS, dann verdoppelt bis SG_RETRY_MAX_MS.
// Ein Versuch an einem weiterhin fehlenden Sensor kostet Bus-Timeout -> Versuche koennen per
// SensorGuardHub::setProbesAllowed(false) (Teensy: setSensorProbes(false)) waehrend des Spiels gesperrt werden.
#ifndef SG_RETRY_MS
#define SG_RETRY_MS 2000
#endif
#ifndef SG_RETRY_MAX_MS
#define SG_RETRY_MAX_MS 30000
#endif
