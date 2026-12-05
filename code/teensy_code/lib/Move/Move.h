#pragma once
#include <Arduino.h>

#include <functional>

#include "params.h"

/// Ein Zielpunkt der Punkt-Liste, siehe Move::setPointArray().
struct ArrayPoint {
    uint16_t X;            ///< Ziel X [cm]
    uint16_t Y;            ///< Ziel Y [cm]
    int16_t  Andrehwinkel; ///< Soll-Heading [Grad]
    uint8_t  SpeedPattern; ///< SPattern_* aus params.h
    uint8_t  MaxSpeed;     ///< Speed [%] bei Pattern-Wert 1
    uint8_t  MinSpeed;     ///< Speed [%] bei Pattern-Wert 0
    uint16_t HoldMs;       ///< Wartezeit nach Erreichen des Punkts [ms]
    uint8_t  PassCm;       ///< >0: Durchfahrpunkt, gilt ab diesem Abstand [cm] als erreicht (kein Halt); 0 = anhalten
    bool     Slow;         ///< true = Drehung mit dem langsamen Heading-Profil, false = Instant (wie bisher)
};

/// Zustand der Punkt-Liste, siehe Move::updateArray().
enum ArrayState : uint8_t {
    ArrayIdle = 0,  ///< nicht gestartet / leer
    ArrayRunning,   ///< faehrt die Punkte ab
    ArrayPaused,    ///< angehalten, Fortschritt bleibt
    ArrayFinished   ///< letzter Punkt erreicht
};

/**
 * Schnittstelle zur Hardware (Position, Heading, Radbefehle). systemlib::initialize()
 * verdrahtet sie einmal beim Start. So bleibt die Fahrlogik unabhaengig von
 * Sensoren, Platine und_heading-Regler-Implementierung.
 */
struct MoveHooks
{
    /// Feldposition [cm]. Liefert X/Y (auch -1 = verloren) und true, wenn beide gueltig sind.
    std::function<bool(float &, float &)> position;
    std::function<float()> heading;            ///< aktueller Heading [Grad], +-180 (BNO)
    std::function<void(float, bool)> setHeadingRad; ///< Soll-Heading [rad] an den Heading-Regler; true = langsames Dreh-Profil
    std::function<float()> headingOutput;      ///< Heading-Reglerausgang, -1 .. 1
    /// Radbefehl: wheel 0..3 = VL, VR, HL, HR; Speed -100..100 [%], Vorzeichen = Richtung.
    std::function<void(uint8_t wheel, int8_t Speed, bool Enable, bool Break)> setWheel;
};

/**
 * Bewegungs-Library des Roboters: alle Funktionen, mit denen der Roboter zu
 * Punkten, ueber Routen (Punkt-Array) und um Hindernisse herum (movePath, A*)
 * faehrt.
 *
 * Doku: lib/Move/Bewegungsfunktionen.md
 */
class Move
{
public:
    MoveHooks hooks; ///< von systemlib::initialize() verdrahten, vor dem ersten loop()

    /* -------------- Grundfunktionen -------------- */
    void setOmniWheelVek(float vx, float vy, float omega);                        ///< Geschwindigkeitsvektor im Roboter-Frame
    void setOmniWheelDir(float directionDeg, uint8_t speedPercent, float omega);  ///< Feldrichtung + Speed + Drehung
    void moveDir(int16_t Dir, uint8_t Speed, float Andrehwinkel, bool Slow = false); ///< Richtung fahren, Wandnaehe bremst auf 5 %; Slow = langsames Dreh-Profil

    /* -------------- moveToPoint mit Speed-Pattern -------------- */
    void moveToPoint(uint16_t X, uint16_t Y, uint8_t Speed, int16_t Andrehwinkel, bool Slow = false); ///< alte Variante: Speed nimmt mit dem Abstand ab
    void moveToPoint(uint16_t X, uint16_t Y, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, int16_t Andrehwinkel, bool Slow = false);
    void resetMoveProfile(void);         ///< naechster moveToPoint()-Aufruf startet das Speed-Pattern von vorn
    bool giveMoveArrived(void) const;    ///< true = Ziel von moveToPoint() erreicht (Zielkreis)
    float giveMoveProgress(void) const;  ///< Fortschritt 0..1 des aktuellen Speed-Patterns

    /* -------------- Punkt-Array (Routen) -------------- */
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

    /**
     * A*-Pfadlaenge Roboter -> Ball [cm], Partner als Hindernis. Jeden Zyklus
     * aufrufen (systemlib::readSensors() macht das); reicht Ball oder Position
     * nicht, liefert die Funktion -1. Rechnet hoechstens PF_SLICE_US je Zyklus
     * und nur, wenn movePath() den Pathfinder gerade nicht braucht.
     */
    float updateBallPath(bool ballValid, float ballX, float ballY, bool partnerLinked, float partnerX, float partnerY);
};
