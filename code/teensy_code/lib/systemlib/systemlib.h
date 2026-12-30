#pragma once
#include <Arduino.h>

#include <Move.h>

#include "enum.h"
#include "params.h"
#include <Utils.h>

#include <INA219.h>
#include <ADC108S102.h>
#include <TCA9534DW.h>
#include <ir_ring.h>
#include "SPI.h"
#include <fancyBTN.h>
#include <PDS.h>
#include <pds_channels.h>
#include <comProtokoll.h>
#include <SensorGuard.h>
#include <LineDetector.h>
#include <Cam.h>
#include "DiagMeldung.h"
#include <PID/PID.h>
#include <ADRC/ADRC.h>

struct MotorData
{
    uint8_t ID;

    // Param 
    float Speed;
    bool Dir;
    bool Enable;
    bool Break;

    // Meassurements (gesetzt in systemlib::updateMotors())
    uint16_t Current;
    float Speed_real;   ///< ESCON-Drehzahl, +-MOTOR_RPM_FULLSCALE (Vorzeichen = Richtung)
    bool Dir_real;      ///< true = dreht wie Dir true (Speed_real > 0); bleibt beim Stillstand stehen

    float Speed_diff;   ///< Soll - Ist in % (mit Vorzeichen)
    bool is_running;    ///< |Speed_real| > MOTOR_RUN_THRESHOLD

    int16_t AO_rpm_mV;  ///< Rohspannung am ESCON-Ausgang Drehzahl (AO2) [mV], 0..3300
    int16_t AO_cur_mV;  ///< Rohspannung am ESCON-Ausgang Strom (AO1) [mV], 0..3300
    bool fb_ok;         ///< Drehzahl-Rueckmeldung plausibel (AO nicht am Anschlag), sonst Speed_real = 0
};

/// Ergebnis von systemlib::calculatePosition() — Feldposition mit Guetemass.
struct PositionData {
    float X;
    float Y;
    float Certainty;
    bool  XValid;
    bool  YValid;
    bool  AtGoal;
};

struct RobotVelocity {
    float vx_field; // cm/s
    float vy_field; // cm/s
};

class systemlib
{
private:

    /* -------------- Sensor Var -------------- */
    float Akku_V = 0.0f;
    float Akku_I = 0.0f;
    float Motor_V = 0.0f;
    float Motor_I = 0.0f;
    float IR_Angle = 0.0f;
    float IR_Distance = 0.0f;
    float IR_rawAngle = 0.0f;
    float IR_rawDistance = 0.0f;
    uint16_t IR_rawSensorData[16] = {0};
    bool IR_TSSP[8] = {false};
    uint16_t IR_Gains[16] = {0};
    int16_t IR_Offsets[16] = {9999};
    float INA_filter[6] = {0, 0, 0, 0, 0, 0};

    // Esp Data 
    
    
    float BNO_OrbitDir = 0.0f; // Grad, +-180, Aufloesung wie vom ESP gesendet (kein int16 mehr)

    struct CycleStats
    {
        uint32_t lastUs = 0;
        uint32_t minUs = 0xFFFFFFFFu;
        uint32_t maxUs = 0;
        uint64_t sumUs = 0;
        uint32_t n = 0;
        uint32_t lastPrintMs = 0;
        uint32_t overWin = 0;      // zu lange Zyklen im aktuellen Ausgabefenster
    } cycStat;

    int16_t LineWinkel = 0;      // +-180 Grad (int8_t reichte nur bis +-127)
    float LineDepth = 0.0f;
    bool LinePresent = 0;

    bool SWI[5] = {false};
    bool RCJ = false;
    bool RCJ_Disable = false;
    bool RCJ_present = false;
    bool startSwitch = false;

    bool _useADRC = false;
    bool _headingSlow = false;   ///< true: Heading-Regler auf dem langsamen Dreh-Profil (Ecke -> Tor)
    float _OrbitHeading = 0;
    float ADRC_Out = 0;
    float PID_Out = 0;
    float ADRC_Slow_Out = 0;
    float PID_Slow_Out = 0;

    uint32_t millisKick = 0;

    

    uint8_t fancyBTNstates[5] = {0};
    /* -------------- System -------------- */
    uint16_t cycleTime = 0;       // letzter VOLLSTAENDIGER Zyklus (readSensors -> readSensors) in ms, gerundet
    uint16_t cycleTime_us = 0;    // dasselbe in us, bei > 65535 us auf 65535 begrenzt
    uint32_t cycleOverCount = 0;  // Anzahl Zyklen laenger als CYCLE_WARN_US seit Start
    uint32_t cycleOverLast_us = 0;// Dauer des zuletzt zu langen Zyklus [us]

    /* -------------- SensorGuard: bei langem Zyklus den Verursacher abschalten (nur Sensoren, nie Motoren) -------------- */
    SensorGuardHub guards{CYCLE_WARN_US};
    SensorGuard gIR{"IR", SG_BUDGET_IR_US, 3, SG_RETRY_MS, SG_RETRY_MAX_MS};
    SensorGuard gLine{"Linie", SG_BUDGET_LINE_US, 3, SG_RETRY_MS, SG_RETRY_MAX_MS};
    SensorGuard gExp{"Expander", SG_BUDGET_EXP_US, 3, SG_RETRY_MS, SG_RETRY_MAX_MS};
    SensorGuard gIna{"INA219", SG_BUDGET_INA_US, 3, SG_RETRY_MS, SG_RETRY_MAX_MS};
    uint32_t sensorMask = 0;      // Teensy-Sensoren, Bit gesetzt = abgeschaltet (SensorBitTeensy), PDS-Kanal 27
    uint32_t sensorMaskEsp = 0;   // dasselbe vom ESP (SensorBitEsp), PDS-Kanal 28
    bool BNO_Valid = true;        // false: BNO055 am ESP nicht verfuegbar -> Heading-Regler gibt 0 aus
    bool _headingWasInvalid = false;
    uint16_t debugTimeout = 0;
    float uptime_s = 0.0f; ///< Laufzeit seit dem Start [s], PDS-Kanal 0

    /* -------------- Sensor Funktion -------------- */
    void readIR(void);
    void readExpanders(void);
    Move move;                 ///< Bewegungs-Library (lib/Move), Hooks in initialize()
    void updateBallPath(void); ///< A*-Pfadlaenge zum Ball -> ballPathCm
    float ballPathCm = -1.0f;  ///< Pfadlaenge Roboter -> Ball [cm], -1 = unbekannt
    void updateTeamBall(void); ///< eigener Ball, sonst Partnerball -> TeamBall_Position
    PositionData TeamBall_Position = {-1.0f, -1.0f, 0.0f, false, false, false};
    bool teamBallFromPartner = false;
    float teamBallDir = 0.0f;  ///< Richtung Roboter -> Teamball, Feldwinkel [Grad]

    /* -------------- Debug -------------- */
    /// Bindet die Systemwerte an die festen PDS-Kanaele (lib/PDS/pds_channels.h).
    /// Wird von initialize() aufgerufen, siehe docs/PDS_Belegung.md.
    void setupPDS(void);
    /// Fuehrt die Werte nach, die es nur fuer die PDS-Anzeige gibt (pds.*).
    /// Laeuft in readSensors() direkt vor PDS.update(), nur im Test-Modus.
    void updatePDS(void);
    /// Fehler, Warnungen und Infos fuer das Logbuch der GUI. Nur Test-Modus.
    void updateDiagnose(void);
    bool lineLedsAn = false; ///< Zustand von enableLINE()

    /// Werte, die nur fuer die Anzeige in der GUI gebraucht werden: entweder
    /// gibt es sie sonst nirgends als Variable (Chiptemperatur, Pin ROBO_ID)
    /// oder sie muessen erst umgerechnet werden (Sollwert mit Vorzeichen,
    /// Feldkoordinaten im Querformat).
    struct PdsMirror
    {
        float sollVL = 0, sollVR = 0, sollHL = 0, sollHR = 0, sollDR = 0; // % mit Vorzeichen
        float istVL = 0, istVR = 0, istHL = 0, istHR = 0;                 // % mit Vorzeichen (Speed_real / Vollausschlag)
        int8_t richtung[4] = {0, 0, 0, 0};                                // VL, VR, HL, HR: +1 / -1 / 0 = steht
        float cpuTemp = 0;        // °C
        float cam1 = 0, cam2 = 0; // °
        float feldRoboX = 0, feldRoboY = 0, feldBallX = 0, feldBallY = 0; // cm, Querformat
        uint16_t lichtschranke = 0;
        bool roboId = false;
        bool espLink = false;
        bool gesperrt = false;
        bool swGueltig = false;
        bool hatBall = false;
        bool mainSw1 = false, mainBtn1 = false;
    } pds;

    /* -------------- Motor ----------------- */
    void updateMotors(void);

    float feld_x = POS_FIELD_X_CM; ///< Feldbreite [cm], siehe params.h
    float feld_y = POS_FIELD_Y_CM; ///< Feldlaenge [cm], siehe params.h

public:

    PositionData Position;
    PositionData Ball_Position; 
    DataSync datasync;

    MotorData MoDataVL;
    MotorData MoDataVR;
    MotorData MoDataHL;
    MotorData MoDataHR;
    MotorData MoDataDR;

    ADRCConfig cfgA;
    PIDConfig cfgP;
    ADRCConfig cfgASlow; ///< Dreh-Profil "Slow", in setupHeadingController() aus cfgA abgeleitet
    PIDConfig cfgPSlow;  ///< Dreh-Profil "Slow", in setupHeadingController() aus cfgP abgeleitet

    float Energy = 0.0f; // energie verbrauch in Wh seit letztem reset
    bool Energy_reset=false;
    elapsedMillis Energy_reset_t ; // zeit seit letztem Energy_reset in ms

    uint16_t line_array[48];
    bool line_bool_array[48];   // entprellter Zustand je Sensor (dynamische Schwelle, LineDetector)
    LineDetector lineDet;       // Winkel/Tiefe/Schwellen, siehe lib/LineDetector/LineDetector.md

    /* -------------- Ssytem Worker -------------- */
    void initialize();
    void readSensors(void);

    void schuss();
    void kickUpdate(uint32_t delay);

    /* -------------- Calibrate -------------- */
    void writeIRCalibration(uint8_t sensorNumber, int16_t offset, int16_t gain);
    void writeIRCalibration(const int16_t (&offsets)[16], const uint16_t (&gains)[16]);
    void calibIR(void);
    void calibBNO(void);

    /* -------------- enable -------------- */
    void enableVMOT(bool enable = true);
    void disableVMOT() {enableVMOT(false);};
    void enableVDRIB(bool enable = true);
    void disableVDRIB() {enableVDRIB(false);};
    void enableLIGHTBARRIER(bool enable = true);
    void disableLIGHTBARRIER() {enableLIGHTBARRIER(false);};
    void enableLINE(bool enable = true);
    void disableLINE() {enableLINE(false);};
    void enableI2C(bool enable = true);
    void disableI2C() {enableI2C(false);};

    /* -------------- Aktors -------------- */
    void setMotorData(MotorData Data);
    MotorData giveMotorData(uint8_t ID);
    void setupHeadingController(bool useADRC = true); ///< ADRC ist Default (PID: setupHeadingController(false))
    void resetHeadingController(void);
    void moveToPoint(uint16_t X, uint16_t Y, uint8_t Speed,int16_t Andrehwinkel, bool Slow = false);
    void moveToPoint(uint16_t X, uint16_t Y, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, int16_t Andrehwinkel, bool Slow = false);
    void resetMoveProfile(void);             ///< naechster moveToPoint()-Aufruf startet das Speed-Pattern von vorn
    bool giveMoveArrived(void) const;        ///< true = Ziel von moveToPoint() erreicht (Zielkreis)
    float giveMoveProgress(void) const;      ///< Fortschritt 0..1 des aktuellen Speed-Patterns

    /* -------------- Punkt-Array -------------- */
    bool setPointArray(const ArrayPoint *points, uint8_t count, bool loop = false); ///< Liste ersetzen (unveraendert = kein Neustart)
    template <size_t N>
    bool setPointArray(const ArrayPoint (&points)[N], bool loop = false) { return setPointArray(points, (uint8_t)N, loop); } ///< Anzahl automatisch
    bool addPointToArray(uint16_t X, uint16_t Y, int16_t Andrehwinkel, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, uint16_t HoldMs = 0);
    bool addPointToArray(const ArrayPoint &point);                                  ///< Punkt hinten anhaengen
    void resetArray(void);                                                          ///< Liste leeren, Zustand Idle
    void startArray(bool restart = false);                                          ///< beim ersten Punkt starten (laeuft sie schon: nichts)
    void pauseArray(void);                                                          ///< anhalten
    void resumeArray(void);                                                         ///< nach pauseArray() fortsetzen
    void updateArray(void);                                                         ///< jeden Zyklus aufrufen
    ArrayState giveArrayState(void) const;
    uint8_t giveArrayIndex(void) const;                                             ///< aktueller Zielpunkt (0-basiert)
    uint8_t giveArrayCount(void) const;                                             ///< Anzahl Punkte

    /* -------------- Pfadplanung (A*) -------------- */
    void setPathObstacles(int16_t ballX, int16_t ballY, int16_t robotX, int16_t robotY); ///< Hindernisse [cm], -1 = keins
    void movePath(uint16_t X, uint16_t Y, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, int16_t Andrehwinkel, bool Slow = false); ///< wie moveToPoint(), aber um Ball/Partner herum
    void resetPathPlan(void);                                                       ///< Planung, Punkt-Array und Fahrprofil verwerfen
    bool givePathFound(void) const;                                                 ///< A* hat einen Weg gefunden
    uint8_t givePathWaypoints(void) const;                                          ///< Anzahl Wegpunkte der Route
    uint32_t givePathTimeUs(void) const;                                            ///< Rechenzeit der letzten Planung [us]
    void moveDir(int16_t Dir,uint8_t Speed,float Andrehwinkel, bool Slow = false);
    void setMotorData(uint8_t ID, uint8_t Speed, bool Dir, bool Enable, bool Break);
    void setMotorData(uint8_t ID, int8_t Speed, bool Enable, bool Break);
    void setOmniWheelVek(float vx, float vy, float omega);
    void setOmniWheelDir(float directionDeg, uint8_t speedPercent, float omega);

    /* -------------- Calculate -------------- */
    void updateLine();
    void updateHeadingController(void);

    /* -------------- give -------------- */
    float giveOrbitDir();

    /// Min/Mittel/Max der Zykluszeit von Teensy und ESP einmal je intervalMs ausgeben (siehe systemlib.cpp)
    void printCycleStats(Print &out, uint32_t intervalMs = 1000);
    uint32_t giveSensorMask(void) const { return sensorMask; };         // abgeschaltete Teensy-Sensoren (Bits SensorBitTeensy)
    uint32_t giveSensorMaskEsp(void) const { return sensorMaskEsp; };   // abgeschaltete ESP-Sensoren (Bits SensorBitEsp)
    bool giveBNOValid(void) const { return BNO_Valid; };
    void setSensorProbes(bool on) { SensorGuardHub::setProbesAllowed(on); } // false: kein Wiederanlauf-Versuch (z.B. waehrend des Spiels)
    uint32_t giveCycleOverCount(void) const { return cycleOverCount; }; // Zyklen > CYCLE_WARN_US seit Start
    uint32_t giveCycleOverLast_us(void) const { return cycleOverLast_us; }; // Dauer des letzten zu langen Zyklus
    uint16_t giveCycleTime(void) const { return cycleTime; };           // Zyklische Messung der Laufzeit in ms
    uint16_t giveCycleTime_us(void) const { return cycleTime_us; };     // Zyklische Messung der Laufzeit in us
    float giveMainVoltage(void);
    float giveMotorVoltage(void);
    float giveMainCurrent(void);
    float giveMotorCurrent(void);
    float giveBallAngle(void) const { return IR_Angle; };                                              // TODO: Implementieren
    float giveBallDistance(void) const { return IR_Distance; };                                        // TODO: Implementieren
    float giveRawBallAngle(void) const { return IR_rawAngle; };                                        // TODO: Implementieren
    float giveRawBallDistance(void) const { return IR_rawDistance; };                                  // TODO: Implementieren
    float giveBallX(void) const { return Ball_Position.X; };              // Ball im Feld [cm], wie Position.X; nur gueltig wenn giveBallPosValid()
    float giveBallY(void) const { return Ball_Position.Y; };              // Ball im Feld [cm], wie Position.Y (Spielrichtung)
    bool giveBallPosValid(void) const { return Ball_Position.XValid && Ball_Position.YValid; }; // Ball gesehen UND Roboterposition gueltig
    float giveBallPathCm(void) const { return ballPathCm; };              // A*-Pfadlaenge zum Ball [cm] (Partner = Hindernis), -1 = unbekannt; Aktualisierung alle >= 100 ms
    uint16_t giveRawSensorData(uint8_t sensorNumber) const { return IR_rawSensorData[sensorNumber]; }; // currently disabled -> change in readIR() to enable it
    void giveRawSensorData(uint16_t (&rawSensorData)[16]) const {for (uint8_t i = 0; i < 16; i++){rawSensorData[i] = IR_rawSensorData[i];}}; // currently disabled -> change in readIR() to enable it
    void giveTSSPData(bool (&TSSPData)[8]) const {for (uint8_t i = 0; i < 8; i++){TSSPData[i] = IR_TSSP[i];}};                                                                               // currently disabled -> change in readIR() to enable it
    bool giveTSSPData(uint8_t sensorNumber) const { return IR_TSSP[sensorNumber]; }; // currently disabled -> change in readIR() to enable it
    float giveHeadingController(void); // BNO has to be setup allready
    void giveButtonStates(uint8_t (&buttonStates)[5]) const {for (uint8_t i = 0; i < 5; i++){buttonStates[i] = fancyBTNstates[i];}}; // BTN1..BTN5 vom SwitchBoard, fancyBTN-Statuscodes
    bool giveExpander(uint8_t expnum, uint8_t portnum);
    bool giveExpSwitch(uint8_t switchNumber) const { return SWI[switchNumber]; };
    bool giveSwitchBoardValid(void) const; // false: ESP-Link weg / SwitchBoard nicht lesbar, Schalterwerte sind dann alt
    bool giveExpStartSwitch(void) const { return startSwitch; };
    bool giveRCJ(void) const { return RCJ; };
    bool giveRCJpresent(void) const { return RCJ_present; };
    bool giveRCJDisable(void) const { return RCJ_Disable; }; // Schiebeschalter "Disable" am SwitchBoard
    bool giveStart(void);
    uint16_t giveADC(uint8_t Port, uint8_t Pin);
    int16_t giveLineAngle() { return LineWinkel; }   // +-180, 0 = vorne, CW; zeigt zur Linie (LINE_ANGLE_TO_LINE)
    float giveLineDepth() const { return LineDepth; }
    bool giveLinePresent() { return LinePresent; }
    bool giveLineCalibrated() const { return lineDet.calibrated(); }   // false in den ersten LINE_INIT_MS nach Start/Reset
    /// Boden/Rauschen neu messen (Annahme: keine Linie unter dem Roboter). Vor dem Spielstart aufrufen.
    void resetLineCalibration(bool keepPeak = true) { lineDet.reset(keepPeak); }
    float giveCam1Angle();
    float giveCam2Angle();

    /* -------------- Logik -------------- */

    /// Ball direkt vor dem Kicker: gesehen, Winkel RELATIV zum Roboter < HAS_BALL_ANGLE, nah genug.
    /// Relativ (IR_rawAngle), weil IR_Angle schon mit dem Heading verrechnet ist (Feldwinkel).
    /// "Gesehen" ueber den Rohwert: IR_Distance ist auch 0, wenn kein Ball da ist.
    bool giveHasBall() { return IR_rawDistance > IR_BALL_SEEN_RAW && fabsf(Util.AMap(IR_rawAngle)) < HAS_BALL_ANGLE && IR_Distance < IR_DISTANCE_SCHWELLE; }

    /// Partnerdaten (datasync.*2) frisch: eigener ESP antwortet UND der ESP hat den Partner.
    /// Ohne Teensy-ESP-Link bleiben alle *2-Werte, auch espCon, auf dem letzten Stand stehen.
    bool givePartnerLinked() { return datasync.isConnected() && datasync.espCon; }

    /// Ballposition fuer die Taktik [cm, Feld-KS wie Position]: die eigene, und wenn der eigene
    /// Roboter den Ball nicht sieht, die des Partners. Siehe updateTeamBall().
    bool giveTeamBallValid(void) const { return TeamBall_Position.XValid && TeamBall_Position.YValid; };
    float giveTeamBallX(void) const { return TeamBall_Position.X; };
    float giveTeamBallY(void) const { return TeamBall_Position.Y; };
    bool giveTeamBallFromPartner(void) const { return teamBallFromPartner; }; // true = Position kommt vom Partner
    float giveTeamBallDir(void) const { return teamBallDir; };                // Richtung Roboter -> Ball, Feldwinkel [Grad] wie giveBallAngle()

    /* -------------- set -------------- */
    void setDebugTimeout(uint16_t timeout_ms) { debugTimeout = timeout_ms; }
    void setHeading(float Heading, bool Slow = false);
    void setHeadingControllerConfig(void);
};
