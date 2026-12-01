#pragma once
#include <Arduino.h>

#include "enum.h"
#include "params.h"
#include <Utils.h>
#include "elapsedMillis.h"
#include "comProtokoll.h"
#include <BNO055.h>
#include <RadarArray.h>
#include <SensorGuard.h>

extern BNO055 BNO;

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
    float BNO_calibration = 0.0f;
    float BNO_eulerZ = 0.0f;
    float BNO_OrbitDir = 0.0f;
    bool _bnoReady = false; ///< BNO055 hat geantwortet und ist initialisiert (false -> Heading am Teensy ungueltig)

    float feld_x = POS_FIELD_X_CM; ///< Feldbreite [cm], siehe params.h
    float feld_y = POS_FIELD_Y_CM; ///< Feldlaenge [cm], siehe params.h

    /* -------------- Sensor Funktion -------------- */
    void readBNO(void);
    void readSwitchboard(void);

    /* -------------- Debug -------------- */
    /// Bindet die Systemwerte an die festen PDS-Kanaele 0..25.
    /// Wird von initialize() aufgerufen, siehe docs/PDS_Belegung.md.
    void setupPDS(void);

    /* -------------- Motor ----------------- */
    void updateMotors(void);

    /* -------------- Position -------------- */
    float calcAxisPosition(uint8_t posLow, uint8_t posHigh, float feldSize,
                           float offsetLow, float offsetHigh,
                           float lastPos, float &certainty);
    float goalOffset(float x_cm, float &sureness) const;

public:

    /// Alle Radarsensoren. Zugriff ueber die Einbauposition: Radar[RadarVo].Dist
    RadarArray Radar;
    DataSync datasync;

    /// SensorGuard: sucht bei zu langem Zyklus den Verursacher und schaltet NUR diesen Sensor ab.
    /// Radar.registerGuards(), gBNO, gSW werden in initialize() angemeldet; Main haengt gLink an und
    /// ruft guards.endCycle(Zykluszeit_us) am Ende von loop() auf. Motoren sind nicht betroffen.
    SensorGuardHub guards{CYCLE_WARN_US};
    SensorGuard gBNO{"BNO", SG_BUDGET_BNO_US, 3, SG_RETRY_MS, SG_RETRY_MAX_MS};
    SensorGuard gSW{"SwitchBoard", SG_BUDGET_SWITCH_US, 3, SG_RETRY_MS, SG_RETRY_MAX_MS};

    /// Letztes Ergebnis von calculatePosition(), wird in readSensors() aktualisiert.
    PositionData Position;
    PositionData BallPosition;

    /* -------------- Ssytem Worker -------------- */
    void initialize();
    void readSensors(void);

    /* -------------- Calibrate -------------- */
    void calibBNO(void);
    void calibRadar(void); ///< alle Radarsensoren neu konfigurieren + kalibrieren (blockiert)

    /* -------------- Calculate -------------- */
    PositionData calculatePosition(uint32_t current_time_ms, 
                                           float vx_field, 
                                           float vy_field, 
                                           bool use_radar = true, 
                                           bool use_odometry = true);
    void getOmniWheelVek(float wVL, float wVR, float wHL, float wHR, float &vx, float &vy, float &omega);
    float convertMotorRpmToWheelSpeedCmS(float motor_rpm);
    RobotVelocity calculateFieldVelocityFromMotorRpm(const float motor_rpm[4], float heading_deg);

    /* -------------- give -------------- */
    float giveOrbitDir(void) const { return BNO_OrbitDir; };            // Orbital Ausrichtung
    RadarData giveRadar(uint8_t pos) const { return Radar[pos]; };       // Radar-Messwerte, pos = RadarVo/Li/Hi/Re
    bool giveRadarCon(uint8_t pos) const { return Radar.giveCon(pos); }; // antwortet der Radarsensor?
    uint32_t giveRadarAge(uint8_t pos) const { return Radar.giveAge(pos); }; // Alter des Radarwerts in ms
    PositionData givePosition(void) const { return Position; };          // zuletzt berechnete Feldposition + Certainty
    float givePositionCertainty(void) const { return Position.Certainty; }; // 0 = unbrauchbar ... 1 = sicher
    PositionData giveBallPosition() {return BallPosition; };
};
