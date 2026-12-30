#include <Arduino.h>
#include <PDS.h>

#include "systemlib.h"

// ============================================================
//  test.cpp — Grundtest des Roboters ueber das SwitchBoard
//  (Belegung: docs/Tastenbelegung.md)
//
//    START  Freigabe. Ohne START stehen alle Motoren.
//    SW2    Motor-Enable (System-Kill in systemlib::updateMotors,
//           swByte-Bit 3): muss AN sein, sonst schalten die ESCONs ab.
//           Gehoert zum Sketch nicht frei.
//    SW1    PID-Test: Roboter haelt Heading 0 Grad. Von Hand drehen
//           oder schieben -- der Regler muss zurueckregeln.
//           PID_P / PID_D dazu in der GUI (Gruppe "Regler");
//           abgestimmt: PID_P=0.6, PID_D=0.0 (= GUI-Defaults).
//    SW3    Gerade ausfahren (mit Heading-PID), Speed = GERADE_SPEED.
//    SW4    Linien-LEDs an/aus (LINE_EN). Wirkt immer, auch ohne START.
//    SW5    Motor-Test: Taster 1/2/3/5 am SwitchBoard treiben einzeln
//           HR / HL / VL / VR (Taster halten, Speed MOTOR_TEST_SPEED).
//
//  Der Sketch regelt mit dem Heading-PID statt ADRC
//  (setupHeadingController(false)). Die Systemwerte laufen fix ueber
//  systemlib::setupPDS() mit (docs/PDS_Belegung.md), die Radar-Messwerte
//  vom ESP32 stehen einzeln auf den Kanaelen 140..155.
// ============================================================

// ── Fahrdaten ────────────────────────────────────────────────────────────
static constexpr int16_t  PID_SOLL_WINKEL = 0;   // Sollwinkel des PID-Tests [Grad]
static constexpr uint8_t  GERADE_SPEED    = 40;  // Speed fuer SW2 [%]
static constexpr uint8_t  MOTOR_TEST_SPEED = 30; // Speed je Motor im Motor-Test [%]

systemlib sys;

enum TestModus : uint8_t
{
    MODUS_AUS = 0,       // nichts selektiert oder START aus
    MODUS_PID = 1,       // SW1: Heading halten
    MODUS_GERADE = 2,    // SW2: gerade ausfahren
    MODUS_MOTOR_TEST = 4, // SW5: Einzelmotor-Test ueber die Taster
};

static uint8_t modus = MODUS_AUS;
static bool guiKpNullGemeldet = false; // einmalige Warnung, wenn die GUI PID_P=0 schickt

static const char *modusName(uint8_t m)
{
    switch (m)
    {
    case MODUS_PID: return "PID (Heading halten)";
    case MODUS_GERADE: return "gerade ausfahren";
    case MODUS_MOTOR_TEST: return "Motor-Test (Taster 1/2/3/5 = HR/HL/VL/VR)";
    default: return "aus";
    }
}

// SW4 schaltet die Linien-LEDs. Geschrieben wird nur bei einer Aenderung (I2C).
// Ohne gueltiges SwitchBoard (ESP-Link weg) bleibt der letzte Zustand stehen.
static void lineLedsSchalten()
{
    static bool ledsAn = true; // sys.initialize() schaltet sie ein
    if (!sys.giveSwitchBoardValid())
        return;

    const bool soll = sys.giveExpSwitch(3); // SWI[3] = Schiebeschalter SW4
    if (soll == ledsAn)
        return;

    ledsAn = soll;
    sys.enableLINE(ledsAn);
    // Boden neu einmessen: sonst gilt der Helligkeitssprung beim Einschalten
    // als Linie. Dabei darf keine Linie unter dem Roboter liegen.
    sys.resetLineCalibration();
    PDS.logf("Linien-LEDs: %s", ledsAn ? "an" : "aus");
}

static void motorenStopp()
{
    sys.setMotorData(MotorVL_ID, 0, false, false);
    sys.setMotorData(MotorVR_ID, 0, false, false);
    sys.setMotorData(MotorHL_ID, 0, false, false);
    sys.setMotorData(MotorHR_ID, 0, false, false);
}

void setup()
{
    sys.initialize();

    // PID statt ADRC: der Test soll den Heading-PID pruefen und tunen.
    sys.setupHeadingController(false);

    PDS.track("Test_Modus", &modus);
    PDS.log("Grundtest: START=Freigabe, SW2=Mot-Enable, SW1=PID, SW3=gerade, SW4=Linien-LEDs, SW5=Motortest");
}

void loop()
{
    sys.readSensors(); // enthaelt PDS.update() im Test-Modus

    lineLedsSchalten();

    const bool freigabe = sys.giveExpStartSwitch();
    const bool sw1 = sys.giveExpSwitch(0); // SWI[0] = Schiebeschalter SW1
    const bool sw3 = sys.giveExpSwitch(2); // SW2 = Motor-Enable, s. updateMotors()
    const bool sw5 = sys.giveExpSwitch(4);

    uint8_t soll = MODUS_AUS;
    if (freigabe)
    {
        if (sw1)
            soll = MODUS_PID;
        else if (sw3)
            soll = MODUS_GERADE;
        else if (sw5)
            soll = MODUS_MOTOR_TEST;
    }

    if (soll != modus)
    {
        motorenStopp();
        sys.resetMoveProfile();
        sys.resetPathPlan();
        sys.resetHeadingController();
        modus = soll;
        PDS.logf("Modus: %s", modusName(modus));
    }

    switch (modus)
    {
    case MODUS_PID:
        // Drehen auf der Stelle: setOmniWheelDir(0, 0, omega) wie im
        // Punkt-Array im Pause-Zustand; omega = Heading-PID-Ausgang.
        sys.setHeading(PID_SOLL_WINKEL * DEG_TO_RAD);
        sys.setOmniWheelDir(0, 0, sys.giveHeadingController() * 100.0f);
        break;

    case MODUS_GERADE:
        sys.moveDir(0, GERADE_SPEED, 0);
        break;

    case MODUS_MOTOR_TEST:
    {
        // Motor-Belegung pruefen: gehaltener Taster treibt genau EINEN Motor.
        // Erwartung: BTN1 = HR, BTN2 = HL, BTN3 = VL, BTN5 = VR (BTN4 ohne Funktion).
        // Die Taster am Button-Expander sind aktiv-LOW (wie pds.mainBtn1:
        // gedrueckt = 0), also invertiert auswerten.
        sys.setMotorData(MotorHR_ID, !sys.giveExpander(1, 0) ? MOTOR_TEST_SPEED : 0, true, false);
        sys.setMotorData(MotorHL_ID, !sys.giveExpander(1, 1) ? MOTOR_TEST_SPEED : 0, true, false);
        sys.setMotorData(MotorVL_ID, !sys.giveExpander(1, 2) ? MOTOR_TEST_SPEED : 0, true, false);
        sys.setMotorData(MotorVR_ID, !sys.giveExpander(1, 4) ? MOTOR_TEST_SPEED : 0, true, false);
        break;
    }

    default:
        motorenStopp();
        break;
    }

    // PID_P / PID_D aus der GUI uebernehmen (Gruppe "Regler"), sobald frische
    // Parameter ankommen. Ohne GUI bleiben die Werte aus setupHeadingController().
    // Abgestimmt: PID_P=0.6, PID_D=0.0 (GUI-Defaults).
    // Kp = 0 wird NICHT uebernommen: ohne P-Anteil regelt der PID nur noch die
    // Drehgeschwindigkeit auf 0 (D-Regler) statt den Winkel auf PID_SOLL_WINKEL.
    if (PDS.paramsAreFresh())
    {
        const float p = PDS.param("PID_P");
        const float d = PDS.param("PID_D");
        if (p > 0.0f)
        {
            sys.cfgP.Kp = p;
            guiKpNullGemeldet = false;
        }
        else if (!guiKpNullGemeldet)
        {
            guiKpNullGemeldet = true;
            PDS.warn("GUI sendet PID_P=0 -- Kp bleibt %.2f (sonst regelt nur noch D)", sys.cfgP.Kp);
        }
        sys.cfgP.Kd = d;
        sys.setHeadingControllerConfig();
    }

    PDS.plot("PID_Soll", modus == MODUS_PID ? (float)PID_SOLL_WINKEL : 0.0f, "°");
    PDS.plot("PID_Fehler", modus == MODUS_PID ? (float)(PID_SOLL_WINKEL - sys.giveOrbitDir()) : 0.0f, "°");
    PDS.plot("PID_Out", sys.giveHeadingController());
    PDS.plot("Omega_Raeder", sys.giveHeadingController() * 100.0f);
    PDS.plot("PID_P_GUI", PDS.param("PID_P")); // Rohwerte von der GUI: weichen sie
    PDS.plot("PID_D_GUI", PDS.param("PID_D")); // von _aktiv ab, greift der Kp-Guard
    PDS.plot("Kp_aktiv", sys.cfgP.Kp);
    PDS.plot("Kd_aktiv", sys.cfgP.Kd);
}
