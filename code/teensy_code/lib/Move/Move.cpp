#include <Move.h>

#include <Utils.h>

// A*-Pathfinder (lib/pathfinder). Fehlt die Bibliothek, faehrt movePath() geradeaus.
#ifndef PF_AVAILABLE // kann auch per build_flags gesetzt werden: -DPF_AVAILABLE=1 / 0
#if __has_include(<pathfinder.h>)
#define PF_AVAILABLE 1
#else
#define PF_AVAILABLE 0
#endif
#endif
#if PF_AVAILABLE
#include <pathfinder.h>
#endif

/* ============================================================
 *  Bewegungs-Library: moveToPoint / Speed-Pattern / Punkt-Array /
 *  Pfadplanung (movePath). Position, Heading und die Radbefehle
 *  kommen ueber Move.hooks, verdrahtet von systemlib::initialize().
 * ============================================================ */

namespace
{
    constexpr float feld_x = POS_FIELD_X_CM; // Feldbreite [cm], siehe params.h
    constexpr float feld_y = POS_FIELD_Y_CM; // Feldlaenge [cm], siehe params.h
}

/* -------------- Grundfunktion: ein Ziel, Speed nimmt mit dem Abstand ab -------------- */

void Move::moveToPoint(uint16_t X, uint16_t Y, uint8_t Speed, int16_t Andrehwinkel, bool Slow)
{
    float posX = -1.0f, posY = -1.0f;
    hooks.position(posX, posY);

    float dx = X - posX;
    float dy = Y - posY;

    float distanzCm = sqrtf(dy * dy + dx * dx);
    Speed = Speed * constrain(distanzCm / 40.0f, 0.0f, 1.0f); // 0 = am Ziel, 1 = 40cm oder mehr entfernt

    if (abs(distanzCm) < 5)
    {
        Speed = 0;
    }

    hooks.setHeadingRad(Andrehwinkel * DEG_TO_RAD, Slow);
    setOmniWheelDir(Util.AMap(atan2f(-dx, dy) * (180.0f / PI)), Speed, hooks.headingOutput() * 100);
}

namespace
{
    struct MoveState
    {
        bool active = false;
        bool arrived = false;
        bool correcting = false; // nach dem Wegschieben: Feinkorrektur mit MinSpeed
        float tx = 0.0f, ty = 0.0f;
        uint8_t pattern = 0, maxS = 0, minS = 0;
        float dist0 = 0.0f; // Abstand beim Start des Patterns
        float progress = 0.0f;
        float lastSpeed = 0.0f;
        uint32_t lastCallMs = 0;
        uint32_t lastUs = 0;
    };
    MoveState mv;

    inline float smoothstep01(float x)
    {
        x = constrain(x, 0.0f, 1.0f);
        return x * x * (3.0f - 2.0f * x);
    }

    /// Verlauf f(p) in 0..1 (p = Fortschritt 0..1)
    float speedPatternValue(uint8_t pattern, float p)
    {
        p = constrain(p, 0.0f, 1.0f);
        float f;
        switch (pattern)
        {
        case SPattern_Linear:
            f = 1.0f - p;
            break;
        case SPattern_LinearUp:
            f = p;
            break;
        case SPattern_Constant:
            f = 1.0f;
            break;
        case SPattern_Trapezoid:
            f = min(min(p / 0.2f, 1.0f), (1.0f - p) / 0.4f);
            break;
        case SPattern_Triangle:
            f = 1.0f - fabsf(1.0f - 2.0f * p);
            break;
        case SPattern_QuadDecel:
            f = (1.0f - p) * (1.0f - p);
            break;
        case SPattern_ConstDecel:
            f = sqrtf(1.0f - p);
            break;
        case SPattern_SmoothStep:
            f = 1.0f - smoothstep01(p);
            break;
        case SPattern_Cosine:
            f = 0.5f * (1.0f + cosf(PI * p));
            break;
        case SPattern_Sine:
            f = sinf(PI * p);
            break;
        case SPattern_SCurve:
            f = min(smoothstep01(p / 0.25f), 1.0f - smoothstep01((p - 0.6f) / 0.4f));
            break;
        case SPattern_LateBrake:
            f = (p < 0.7f) ? 1.0f : 0.5f * (1.0f + cosf(PI * (p - 0.7f) / 0.3f));
            break;
        case SPattern_FastThenCrawl:
            f = (p < 0.5f) ? 1.0f : ((p < 0.7f) ? 1.0f - (p - 0.5f) / 0.2f : 0.0f);
            break;
        case SPattern_QuadUp:
            f = p * p;
            break;
        case SPattern_CubicUp:
            f = p * p * p;
            break;
        case SPattern_Expo:
            f = (expf(-3.0f * p) - expf(-3.0f)) / (1.0f - expf(-3.0f));
            break;
        case SPattern_Stairs:
            f = 1.0f - min(floorf(p * 4.0f), 3.0f) / 3.0f;
            break;
        case SPattern_Wave:
            f = (1.0f - p) * (0.6f + 0.4f * sinf(2.0f * PI * 3.0f * p));
            break;
        case SPattern_Pulse:
            f = (fmodf(p * 5.0f, 1.0f) < 0.6f) ? 1.0f : 0.0f;
            break;
        default:
            f = 1.0f;
            break; // unbekanntes Pattern: konstant
        }
        return constrain(f, 0.0f, 1.0f);
    }
}

void Move::resetMoveProfile(void)
{
    mv.active = false; // lastSpeed bleibt: rollt der Roboter weiter, steigt der Speed stetig statt von 0
}

bool Move::giveMoveArrived(void) const { return mv.active && mv.arrived; }

float Move::giveMoveProgress(void) const { return mv.progress; }

/**
 * Faehrt zum Punkt (X, Y) [cm, Feldkoordinaten] und dreht dabei auf Andrehwinkel [Grad].
 *
 * @param SpeedPattern SPattern_* aus params.h (Verlauf ueber den Fahrweg)
 * @param MaxSpeed     Speed [%] bei f = 1
 * @param MinSpeed     Speed [%] bei f = 0 (Mindestfahrt, damit der Roboter nicht stehen bleibt)
 * @param Andrehwinkel Soll-Heading [Grad], wird waehrend der ganzen Fahrt geregelt
 *
 * Zyklisch aufrufen. Position ungueltig (-1) -> Roboter haelt an, Heading wird weiter geregelt.
 * Zielkreis MOVE_ARRIVE_CM: darin Speed 0; wird der Roboter weggeschoben, faehrt er
 * nach MOVE_ARRIVE_HYST_CM mit MinSpeed zurueck. Status: giveMoveArrived().
 * Der Speed darf hoechstens mit MOVE_MAX_ACCEL_PCT_S ansteigen (weicher Anlauf, Bremsen nie begrenzt).
 */
void Move::moveToPoint(uint16_t X, uint16_t Y, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, int16_t Andrehwinkel, bool Slow)
{
    float posX = -1.0f, posY = -1.0f;
    hooks.position(posX, posY);

    // Heading wird immer geregelt, auch wenn der Roboter steht
    hooks.setHeadingRad(Andrehwinkel * DEG_TO_RAD, Slow);
    const float omega = hooks.headingOutput() * 100;

    if (MaxSpeed > 100)
        MaxSpeed = 100;
    if (MinSpeed > MaxSpeed)
        MinSpeed = MaxSpeed;

    const uint32_t nowMs = millis();
    const uint32_t nowUs = micros();
    float dt = (mv.lastUs != 0) ? (nowUs - mv.lastUs) * 1e-6f : 0.0f;
    if (dt > 0.1f)
        dt = 0.0f; // lange Aufrufpause: Anlaufbegrenzung beginnt von vorn statt sofort 60 % freizugeben
    mv.lastUs = nowUs;

    // Position verloren: anhalten, Profil verwerfen
    if (posX < 0.0f || posY < 0.0f)
    {
        resetMoveProfile();
        mv.lastSpeed = 0.0f;
        mv.lastCallMs = nowMs;
        setOmniWheelDir(0, 0, omega);
        return;
    }

    const float tx = constrain((float)X, 0.0f, feld_x);
    const float ty = constrain((float)Y, 0.0f, feld_y);
    const float dx = tx - posX;
    const float dy = ty - posY;
    const float dist = sqrtf(dx * dx + dy * dy);

    // ---- Neustart des Patterns? -----------------------------------------
    const bool sameTarget = (fabsf(tx - mv.tx) <= MOVE_TARGET_TOL_CM) && (fabsf(ty - mv.ty) <= MOVE_TARGET_TOL_CM);
    const bool restart = !mv.active || !sameTarget || (SpeedPattern != mv.pattern) || (MaxSpeed != mv.maxS) || (MinSpeed != mv.minS) || ((nowMs - mv.lastCallMs) > (uint32_t)MOVE_RESTART_GAP_MS);
    mv.lastCallMs = nowMs;

    if (restart)
    {
        mv.active = true;
        mv.tx = tx;
        mv.ty = ty;
        mv.pattern = SpeedPattern;
        mv.maxS = MaxSpeed;
        mv.minS = MinSpeed;
        mv.dist0 = dist;
        mv.progress = 0.0f;
        mv.arrived = (dist <= MOVE_ARRIVE_CM);
        mv.correcting = false;
        // lastSpeed bleibt: rollt der Roboter noch, wird der Speed nicht ruckartig umgesetzt
    }

    // ---- Zielkreis mit Hysterese -----------------------------------------
    if (mv.arrived)
    {
        if (dist > MOVE_ARRIVE_CM + MOVE_ARRIVE_HYST_CM) // weggeschoben -> Feinkorrektur
        {
            mv.arrived = false;
            mv.correcting = true;
            mv.dist0 = dist;
            mv.progress = 0.0f;
        }
    }
    else if (dist <= MOVE_ARRIVE_CM)
    {
        mv.arrived = true;
    }

    // ---- Geschwindigkeit ----------------------------------------------------
    float speed = 0.0f;
    if (!mv.arrived)
    {
        mv.progress = (mv.dist0 > MOVE_ARRIVE_CM) ? constrain(1.0f - dist / mv.dist0, 0.0f, 1.0f) : 1.0f;

        const float f = mv.correcting ? 0.0f : speedPatternValue(mv.pattern, mv.progress);
        speed = MinSpeed + (MaxSpeed - MinSpeed) * f;

        // weicher Anlauf: Zunahme begrenzen, Abnahme (Bremsen) nie
        if (MOVE_MAX_ACCEL_PCT_S > 0.0f && speed > mv.lastSpeed + MOVE_MAX_ACCEL_PCT_S * dt)
            speed = mv.lastSpeed + MOVE_MAX_ACCEL_PCT_S * dt;
    }
    else
    {
        mv.progress = 1.0f;
    }
    mv.lastSpeed = speed;

    setOmniWheelDir(Util.AMap(atan2f(-dx, dy) * (180.0f / PI)),
                    (uint8_t)constrain(speed + 0.5f, 0.0f, 100.0f), omega);
}

/* ========================================================================
 * Punkt-Array: Liste von Zielpunkten, die nacheinander angefahren werden
 *
 * Jeder Punkt hat Ziel (X, Y), Andrehwinkel, Speed-Pattern, Max-/MinSpeed und
 * optional eine Wartezeit. Gefahren wird mit moveToPoint(), der Verlauf des
 * Speed-Patterns startet also an jedem Punkt neu.
 *
 *   ArrayPoint route[] = {
 *       // X    Y    Winkel  Pattern             Max  Min  Wartezeit
 *       {  60,  80,    0,    SPattern_Linear,     80,  25,    0 },
 *       { 120, 160,   90,    SPattern_Trapezoid,  70,  25,  500 },
 *   };
 *   Robot.setPointArray(route, 2);   // zyklisch aufrufbar: unveraendert = kein Neustart
 *   Robot.startArray();              // zyklisch aufrufbar: laeuft schon = kein Neustart
 *   Robot.updateArray();             // JEDEN Zyklus: faehrt, schaltet beim Erreichen weiter
 *
 * Ein Punkt gilt als erreicht, wenn der Zielkreis (MOVE_ARRIVE_CM) erreicht ist,
 * der Roboter auf Andrehwinkel +-ARRAY_HEADING_TOL_DEG steht und die Wartezeit
 * abgelaufen ist.
 * ===================================================================== */
#ifndef ARRAY_MAX_POINTS
#define ARRAY_MAX_POINTS 16
#endif
#ifndef ARRAY_HEADING_TOL_DEG
#define ARRAY_HEADING_TOL_DEG 5.0f // 0 = Winkel wird beim Weiterschalten nicht geprueft
#endif

namespace
{
    struct ArrayData
    {
        ArrayPoint pts[ARRAY_MAX_POINTS];
        uint8_t count = 0;
        uint8_t index = 0; // aktueller Zielpunkt
        bool loop = false;
        ArrayState state = ArrayIdle;
        bool holding = false; // Punkt erreicht, Wartezeit laeuft
        uint32_t holdStartMs = 0;
    };
    ArrayData pa;

    bool samePoint(const ArrayPoint &a, const ArrayPoint &b)
    {
        return a.X == b.X && a.Y == b.Y && a.Andrehwinkel == b.Andrehwinkel && a.SpeedPattern == b.SpeedPattern && a.MaxSpeed == b.MaxSpeed && a.MinSpeed == b.MinSpeed && a.HoldMs == b.HoldMs && a.PassCm == b.PassCm && a.Slow == b.Slow;
    }
}

/**
 * Ersetzt die komplette Liste. Zyklisch aufrufbar: sind Punkte und loop unveraendert,
 * passiert nichts (Fortschritt bleibt). Bei jeder Aenderung beginnt die Liste wieder
 * beim ersten Punkt (ein laufender oder pausierter Zustand bleibt erhalten,
 * ein beendeter/ruhender wird zu Idle -> startArray()).
 *
 * @param loop true = nach dem letzten Punkt wieder beim ersten weitermachen
 * @return false, wenn die Liste laenger als ARRAY_MAX_POINTS ist (dann unveraendert)
 */
bool Move::setPointArray(const ArrayPoint *points, uint8_t count, bool loop)
{
    if (count > ARRAY_MAX_POINTS || (points == nullptr && count > 0))
    {
        return false;
    }

    bool same = (count == pa.count) && (loop == pa.loop);
    for (uint8_t i = 0; same && i < count; i++)
    {
        same = samePoint(points[i], pa.pts[i]);
    }
    if (same)
    {
        return true;
    }

    for (uint8_t i = 0; i < count; i++)
    {
        pa.pts[i] = points[i];
    }
    pa.count = count;
    pa.loop = loop;
    pa.index = 0;
    pa.holding = false;
    resetMoveProfile();

    if (count == 0 || pa.state == ArrayFinished)
    {
        pa.state = ArrayIdle;
    }
    return true;
}

/**
 * Haengt einen Punkt hinten an. Eine laufende Fahrt wird dadurch nicht unterbrochen;
 * war die Liste schon beendet, faehrt der Roboter zum neuen Punkt weiter.
 *
 * @param HoldMs Wartezeit nach Erreichen des Punkts [ms], bevor der naechste folgt
 * @return false, wenn die Liste voll ist (ARRAY_MAX_POINTS)
 */
bool Move::addPointToArray(uint16_t X, uint16_t Y, int16_t Andrehwinkel, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, uint16_t HoldMs)
{
    ArrayPoint p;
    p.X = X;
    p.Y = Y;
    p.Andrehwinkel = Andrehwinkel;
    p.SpeedPattern = SpeedPattern;
    p.MaxSpeed = MaxSpeed;
    p.MinSpeed = MinSpeed;
    p.HoldMs = HoldMs;
    p.PassCm = 0;
    p.Slow = false;
    return addPointToArray(p);
}

bool Move::addPointToArray(const ArrayPoint &point)
{
    if (pa.count >= ARRAY_MAX_POINTS)
    {
        return false;
    }

    pa.pts[pa.count] = point;
    pa.count++;

    if (pa.state == ArrayFinished) // Liste war fertig -> zum neuen Punkt weiterfahren
    {
        pa.index = pa.count - 1;
        pa.state = ArrayRunning;
        pa.holding = false;
        resetMoveProfile();
    }
    return true;
}

/** Loescht alle Punkte und setzt den Zustand auf Idle. updateArray() sendet dann keine Motorbefehle mehr. */
void Move::resetArray(void)
{
    pa.count = 0;
    pa.index = 0;
    pa.loop = false;
    pa.state = ArrayIdle;
    pa.holding = false;
    resetMoveProfile();
}

/**
 * Startet die Liste beim ersten Punkt. Zyklisch aufrufbar: laeuft sie schon, ist sie
 * pausiert (-> resumeArray()) oder beendet, passiert nichts.
 *
 * @param restart true = in jedem Zustand von vorn beginnen
 */
void Move::startArray(bool restart)
{
    if (pa.count == 0)
    {
        return;
    }
    if (pa.state != ArrayIdle && !restart)
    {
        return;
    }

    pa.index = 0;
    pa.holding = false;
    pa.state = ArrayRunning;
    resetMoveProfile();
}

/** Haelt den Roboter an (Heading wird weiter geregelt). Der Fortschritt bleibt erhalten. */
void Move::pauseArray(void)
{
    if (pa.state == ArrayRunning)
    {
        pa.state = ArrayPaused;
        pa.holding = false;
        resetMoveProfile();
        mv.lastSpeed = 0.0f; // Roboter steht -> Anlauf nach resumeArray() wieder begrenzt
    }
}

/** Setzt eine pausierte Liste am aktuellen Punkt fort (das Speed-Pattern startet fuer diesen Punkt neu). */
void Move::resumeArray(void)
{
    if (pa.state == ArrayPaused)
    {
        pa.state = ArrayRunning;
        pa.holding = false;
        resetMoveProfile();
    }
}

/**
 * Jeden Zyklus aufrufen (wie moveToPoint). Faehrt den aktuellen Punkt an und schaltet
 * weiter, sobald er erreicht ist.
 *
 *  Idle      -> keine Motorbefehle
 *  Running   -> faehrt / wartet am Punkt
 *  Paused    -> steht, haelt Andrehwinkel des aktuellen Punkts
 *  Finished  -> haelt Position und Winkel des letzten Punkts
 */
void Move::updateArray(void)
{
    if (pa.count == 0)
    {
        return;
    }

    const ArrayPoint &p = pa.pts[pa.index];

    switch (pa.state)
    {
    case ArrayRunning:
        break;

    case ArrayFinished:
        moveToPoint(p.X, p.Y, p.SpeedPattern, p.MaxSpeed, p.MinSpeed, p.Andrehwinkel, p.Slow);
        return;

    case ArrayPaused:
        hooks.setHeadingRad(p.Andrehwinkel * DEG_TO_RAD, p.Slow);
        setOmniWheelDir(0, 0, hooks.headingOutput() * 100);
        return;

    default: // ArrayIdle
        return;
    }

    moveToPoint(p.X, p.Y, p.SpeedPattern, p.MaxSpeed, p.MinSpeed, p.Andrehwinkel, p.Slow);

    // ---- Durchfahrpunkt: weiterschalten, ohne anzuhalten ------------------------
    // Zielkreis, Winkel und Wartezeit gelten nur fuer Haltepunkte (PassCm = 0) und den letzten Punkt.
    if (p.PassCm > 0 && !(pa.index + 1 >= pa.count && !pa.loop))
    {
        pa.holding = false;
        float posX = -1.0f, posY = -1.0f;
        hooks.position(posX, posY);
        const float dx = p.X - posX;
        const float dy = p.Y - posY;
        if (posX >= 0.0f && posY >= 0.0f && sqrtf(dx * dx + dy * dy) <= p.PassCm)
        {
            pa.index = (pa.index + 1 < pa.count) ? (pa.index + 1) : 0;
            resetMoveProfile(); // Pattern fuer den naechsten Punkt von vorn, Speed laeuft stetig weiter
        }
        return;
    }

    // ---- Punkt erreicht? ----------------------------------------------------
    const float headingErr = fabsf(Util.AMap(p.Andrehwinkel - hooks.heading()));
    const bool reached = giveMoveArrived() && (ARRAY_HEADING_TOL_DEG <= 0.0f || headingErr <= ARRAY_HEADING_TOL_DEG);

    if (!reached)
    {
        pa.holding = false;
        return;
    }

    const uint32_t nowMs = millis();
    if (!pa.holding)
    {
        pa.holding = true;
        pa.holdStartMs = nowMs;
    }
    if ((uint32_t)(nowMs - pa.holdStartMs) < p.HoldMs)
    {
        return; // Wartezeit laeuft
    }

    // ---- weiterschalten ---------------------------------------------------------
    pa.holding = false;
    if (pa.index + 1 < pa.count)
    {
        pa.index++;
        resetMoveProfile(); // Pattern fuer den neuen Punkt von vorn, auch bei gleichem Ziel
    }
    else if (pa.loop)
    {
        pa.index = 0;
        resetMoveProfile();
    }
    else
    {
        pa.state = ArrayFinished;
    }
}

ArrayState Move::giveArrayState(void) const { return pa.state; }
uint8_t Move::giveArrayIndex(void) const { return pa.index; }
uint8_t Move::giveArrayCount(void) const { return pa.count; }

/* ========================================================================
 * Pfadplanung: movePath()
 *
 * Verknuepft den A*-Pathfinder (lib/pathfinder) mit dem Punkt-Array:
 *
 *   Position, Ziel, Ball, Partner  ->  pathfinder::findPath()  (Raster 90 x 120)
 *     ->  Zellpfad  ->  Linie-fuer-Linie vereinfachen (wenige Wegpunkte, in cm)
 *     ->  Wegpunkte als ArrayPoints  ->  setPointArray() / updateArray()
 *
 * Das Speed-Pattern gilt fuer die GANZE Strecke: Zwischenpunkte bekommen je
 * ein konstantes Tempo, das aus dem Pattern an der Stelle des Teilstuecks
 * berechnet wird; sie werden ohne Halt durchfahren (PassCm). Das letzte
 * Teilstueck faehrt das Pattern selbst, inkl. Zielkreis und Andrehwinkel.
 *
 * Neu geplant wird bei: neuem Ziel / Pattern / Speed, bewegtem Hindernis
 * (> PF_OBST_MOVE_CM) und zyklisch alle PF_REPLAN_MS (nur wenn noch unterwegs).
 *
 * Ohne die Bibliothek (kein <pathfinder.h>) faehrt movePath() einfach
 * geradeaus per moveToPoint().
 *
 * ACHTUNG: Waehrend movePath() benutzt wird, gehoert ihm das Punkt-Array.
 * ===================================================================== */
#ifndef PF_REPLAN_MS
#define PF_REPLAN_MS 300 // Neuplanung alle ... ms, solange der Roboter unterwegs ist
#endif
#ifndef PF_REPLAN_FAIL_MS
#define PF_REPLAN_FAIL_MS 1000 // nach einer gescheiterten Planung seltener erneut versuchen
#endif
#ifndef PF_OBST_MOVE_CM
#define PF_OBST_MOVE_CM 8.0f // Hindernis hat sich so weit bewegt -> sofort neu planen
#endif
#ifndef PF_PASS_CM
#define PF_PASS_CM 12 // Zwischenpunkte gelten ab diesem Abstand als durchfahren
#endif
#ifndef PF_LOS_MAX_CELLS
#define PF_LOS_MAX_CELLS 80 // so weit (in Zellen) wird beim Vereinfachen vorausgeschaut
#endif
#ifndef PF_SLICE_US
#define PF_SLICE_US 150 // Rechenzeit der Pfadsuche je Zyklus [us]. Die Suche laeuft ueber mehrere Zyklen, der Roboter faehrt dabei den alten Weg weiter
#endif
#ifndef PF_REPLAN_MIN_MS
#define PF_REPLAN_MIN_MS 50 // frueheste Neuplanung nach einem bewegten Hindernis (Ball rollt -> sonst Dauerplanung)
#endif
#ifndef PF_SNAP_RADIUS
#define PF_SNAP_RADIUS 6 // Ziel in gesperrter Zone (Ball an der Wand): naechste freie Zelle in dieser Naehe ansteuern, 0 = aus
#endif
#ifndef PF_FALLBACK_DIRECT
#define PF_FALLBACK_DIRECT 1 // 1 = ohne Weg geradeaus fahren, 0 = stehen bleiben
#endif

#if PF_AVAILABLE

// Gewichtskarte (weights.cpp): enthaelt nach findPath() auch die Masken von Ball und Partner
extern uint8_t field[pathfinder::kFieldWidth][pathfinder::kFieldHeight];

namespace
{
    constexpr uint8_t PF_NO_OBSTACLE = 255; // Zelle ausserhalb des Rasters: Maske wird nicht gesetzt

    struct PathPlan
    {
        bool valid = false; // es gibt eine Planung fuer das aktuelle Ziel
        bool found = false; // A* hat einen Weg gefunden
        uint16_t tx = 0, ty = 0;
        uint8_t pattern = 0, maxS = 0, minS = 0;
        int16_t ballIn[2] = {-1, -1}; // aktuelle Eingabe [cm], -1 = kein Hindernis
        int16_t robIn[2] = {-1, -1};
        int16_t ballUsed[2] = {-1, -1}; // beim letzten Planen verwendet
        int16_t robUsed[2] = {-1, -1};
        uint32_t lastPlanMs = 0;
        uint32_t planUs = 0; // Rechenzeit der letzten Planung, ueber alle Zeitscheiben summiert
        uint16_t slices = 0; // so viele Zyklen hat die letzte Planung gebraucht

        // ---- laufender Planungsauftrag (Suche ueber mehrere Zyklen) ----
        bool searching = false;
        uint8_t attempt = 0;
        bool jRestart = false;
        bool jHasBall = false, jHasRob = false;
        uint8_t jSc[2] = {0, 0}, jTc[2] = {0, 0}, jBc[2] = {0, 0}, jRc[2] = {0, 0};
        float jSx = 0.0f, jSy = 0.0f, jFieldX = 0.0f, jFieldY = 0.0f;
        uint16_t jTx = 0, jTy = 0;
        uint8_t jPattern = 0, jMaxS = 0, jMinS = 0;
        int16_t jAngle = 0;
        bool jSlow = false;
        uint8_t wpCount = 0;
        float total0 = 1.0f; // Streckenlaenge [cm], auf die sich der Pattern-Fortschritt bezieht
        uint8_t path[pathfinder::kPathMaxLength][2];
    };
    PathPlan pf;

    /// Zweite Suche: Pfadlaenge Roboter -> Ball (updateBallPath()). Teilt sich den
    /// Pathfinder mit movePath(); die Fahrplanung hat Vorrang und bricht sie ab.
    struct BallProbe
    {
        bool searching = false; // diese Suche belegt gerade den Pathfinder
        uint8_t attempt = 0;    // 0 = mit Partner als Hindernis, 1 = ohne
        bool hasRob = false;
        uint8_t sc[2] = {0, 0}, tc[2] = {0, 0}, rc[2] = {0, 0};
        float sx = 0.0f, sy = 0.0f, bx = 0.0f, by = 0.0f; // Start / Ball [cm], fuer den Rueckfall auf Luftlinie
        uint32_t lastMs = 0;
        uint8_t path[pathfinder::kPathMaxLength][2];
    };
    BallProbe bp;

    float ballPathLast = -1.0f; // letztes Ergebnis von updateBallPath()

    uint8_t cmToCell(float cm, float fieldCm, uint8_t cells)
    {
        const int c = (int)(cm / fieldCm * cells);
        return (uint8_t)constrain(c, 0, (int)cells - 1);
    }

    float cellToCm(uint8_t cell, float fieldCm, uint8_t cells)
    {
        return (cell + 0.5f) * fieldCm / cells;
    }

    /// true, wenn auf der Linie (Bresenham) nichts blockiert ist und keine Zelle teurer als costLimit ist
    bool lineClear(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, uint8_t costLimit)
    {
        int x = x0;
        int y = y0;
        const int dx = abs((int)x1 - (int)x0);
        const int dy = abs((int)y1 - (int)y0);
        const int sx = (x0 < x1) ? 1 : -1;
        const int sy = (y0 < y1) ? 1 : -1;
        int err = dx - dy;

        while (true)
        {
            const uint8_t w = field[x][y];
            if (w >= 255 || w > costLimit)
            {
                return false;
            }
            if (x == x1 && y == y1)
            {
                return true;
            }
            const int e2 = 2 * err;
            if (e2 > -dy)
            {
                err -= dy;
                x += sx;
            }
            if (e2 < dx)
            {
                err += dx;
                y += sy;
            }
        }
    }

    /**
     * Zellpfad auf wenige Wegpunkte reduzieren: von jedem Ankerpunkt so weit voraus,
     * wie eine freie Gerade moeglich ist. Die Gerade darf nie durch teurere Zellen laufen
     * als der A*-Weg selbst (die Gewichte der Karte bleiben also wirksam).
     *
     * @return Anzahl der Wegpunkte in wp (ohne Startzelle, der letzte ist die Zielzelle)
     */
    uint8_t simplifyPath(uint16_t len, uint8_t (&wp)[ARRAY_MAX_POINTS][2])
    {
        uint8_t runMax[PF_LOS_MAX_CELLS + 1];
        uint8_t n = 0;
        uint16_t i = 0;

        while (i + 1 < len && n < ARRAY_MAX_POINTS)
        {
            const uint16_t jMax = (i + PF_LOS_MAX_CELLS < len - 1) ? (i + PF_LOS_MAX_CELLS) : (len - 1);

            uint8_t m = 0;
            for (uint16_t j = i + 1; j <= jMax; j++)
            {
                const uint8_t w = field[pf.path[j][0]][pf.path[j][1]];
                if (w > m)
                    m = w;
                runMax[j - i] = m;
            }

            uint16_t best = i + 1; // mindestens ein Schritt: der A*-Weg ist begehbar
            for (uint16_t j = jMax; j > i + 1; j--)
            {
                if (lineClear(pf.path[i][0], pf.path[i][1], pf.path[j][0], pf.path[j][1], runMax[j - i]))
                {
                    best = j;
                    break;
                }
            }

            wp[n][0] = pf.path[best][0];
            wp[n][1] = pf.path[best][1];
            n++;
            i = best;
        }
        return n;
    }

    /// true, wenn sich ein Hindernis gegenueber der letzten Planung bewegt hat (oder neu/weg ist)
    bool obstacleMoved(const int16_t (&now)[2], const int16_t (&used)[2])
    {
        const bool a = (now[0] >= 0 && now[1] >= 0);
        const bool b = (used[0] >= 0 && used[1] >= 0);
        if (a != b)
            return true;
        if (!a)
            return false;
        const float dx = now[0] - used[0];
        const float dy = now[1] - used[1];
        return sqrtf(dx * dx + dy * dy) > PF_OBST_MOVE_CM;
    }

    /**
     * Zeitscheibenplanung: A* + Vereinfachung + Tempo je Teilstueck -> ArrayPoints.
     *
     * startPlan() merkt sich den Auftrag, nextAttempt() startet die naechste Suche:
     *   1) mit Ball und Partner, 2) ohne Ball (Ziel liegt oft im Ballbereich),
     *   3) ohne Hindernisse (Startzelle im Sperrbereich).
     * servicePlan() rechnet je Zyklus hoechstens PF_SLICE_US weiter; blockiert wird nie laenger.
     * Ist ein Weg da, macht finishRoute() daraus die ArrayPoints.
     */
    bool nextAttempt()
    {
        while (pf.attempt < 3)
        {
            const uint8_t attempt = pf.attempt++;
            if (attempt == 1 && !pf.jHasBall)
                continue;
            if (attempt == 2 && !pf.jHasRob)
                continue;

            const bool useBall = (attempt == 0);
            const bool useRob = (attempt <= 1);
            if (pathfinder::beginSearch(pf.jSc[0], pf.jSc[1], pf.jTc[0], pf.jTc[1],
                                        useBall ? pf.jBc[0] : PF_NO_OBSTACLE, useBall ? pf.jBc[1] : PF_NO_OBSTACLE,
                                        useRob ? pf.jRc[0] : PF_NO_OBSTACLE, useRob ? pf.jRc[1] : PF_NO_OBSTACLE,
                                        PF_SNAP_RADIUS))
            {
                pf.searching = true;
                return true;
            }
            // sofort aussichtslos (Ziel/Start eingemauert) -> naechster Versuch ohne Rechenzeit
        }
        pf.searching = false;
        return false;
    }

    bool startPlan(float sx, float sy, float fieldX, float fieldY, uint16_t tx, uint16_t ty,
                   uint8_t pattern, uint8_t maxS, uint8_t minS, int16_t angle, bool slow, bool restartPattern)
    {
        const uint8_t W = pathfinder::kFieldWidth;
        const uint8_t H = pathfinder::kFieldHeight;

        pathfinder::abortSearch();
        bp.searching = false; // Fahrplanung hat Vorrang, Ball-Pfadsuche startet spaeter neu
        pf.jSx = sx;
        pf.jSy = sy;
        pf.jFieldX = fieldX;
        pf.jFieldY = fieldY;
        pf.jTx = tx;
        pf.jTy = ty;
        pf.jPattern = pattern;
        pf.jMaxS = maxS;
        pf.jMinS = minS;
        pf.jAngle = angle;
        pf.jSlow = slow;
        pf.jRestart = restartPattern;

        pf.jSc[0] = cmToCell(sx, fieldX, W);
        pf.jSc[1] = cmToCell(sy, fieldY, H);
        pf.jTc[0] = cmToCell(tx, fieldX, W);
        pf.jTc[1] = cmToCell(ty, fieldY, H);

        pf.jHasBall = (pf.ballIn[0] >= 0 && pf.ballIn[1] >= 0);
        pf.jHasRob = (pf.robIn[0] >= 0 && pf.robIn[1] >= 0);
        pf.jBc[0] = pf.jHasBall ? cmToCell(pf.ballIn[0], fieldX, W) : PF_NO_OBSTACLE;
        pf.jBc[1] = pf.jHasBall ? cmToCell(pf.ballIn[1], fieldY, H) : PF_NO_OBSTACLE;
        pf.jRc[0] = pf.jHasRob ? cmToCell(pf.robIn[0], fieldX, W) : PF_NO_OBSTACLE;
        pf.jRc[1] = pf.jHasRob ? cmToCell(pf.robIn[1], fieldY, H) : PF_NO_OBSTACLE;

        pf.attempt = 0;
        pf.planUs = 0;
        pf.slices = 0;
        return nextAttempt();
    }

    /// Zellpfad der fertigen Suche -> Wegpunkte, Tempo je Teilstueck
    bool finishRoute(ArrayPoint (&route)[ARRAY_MAX_POINTS], uint8_t &count)
    {
        const float sx = pf.jSx, sy = pf.jSy, fieldX = pf.jFieldX, fieldY = pf.jFieldY;
        const uint16_t tx = pf.jTx, ty = pf.jTy;
        const uint8_t pattern = pf.jPattern, maxS = pf.jMaxS, minS = pf.jMinS;
        const int16_t angle = pf.jAngle;
        const bool slow = pf.jSlow;
        const uint8_t W = pathfinder::kFieldWidth;
        const uint8_t H = pathfinder::kFieldHeight;

        uint16_t len = 0;
        if (!pathfinder::takePath(pf.path, len))
        {
            return false;
        }

        // ---- Wegpunkte (cm) -------------------------------------------------
        uint8_t wp[ARRAY_MAX_POINTS][2];
        uint8_t n = (len >= 2) ? simplifyPath(len, wp) : 0;

        float px[ARRAY_MAX_POINTS + 1];
        float py[ARRAY_MAX_POINTS + 1];
        px[0] = sx;
        py[0] = sy;
        for (uint8_t i = 0; i < n; i++)
        {
            px[i + 1] = cellToCm(wp[i][0], fieldX, W);
            py[i + 1] = cellToCm(wp[i][1], fieldY, H);
        }
        if (n == 0)
            n = 1;  // Start und Ziel in derselben Zelle: nur das Ziel
        px[n] = tx; // letzter Punkt = exaktes Ziel, nicht Zellmitte
        py[n] = ty;

        // ---- Tempo: Pattern ueber die ganze Strecke --------------------------------
        float total = 0.0f;
        float seg[ARRAY_MAX_POINTS];
        for (uint8_t i = 0; i < n; i++)
        {
            const float dx = px[i + 1] - px[i];
            const float dy = py[i + 1] - py[i];
            seg[i] = sqrtf(dx * dx + dy * dy);
            total += seg[i];
        }
        if (total < 1.0f)
            total = 1.0f;

        // Der Pattern-Fortschritt bezieht sich auf die Strecke bei Fahrtbeginn (neues Ziel / Pattern / Speed).
        // Periodische Neuplanungen aendern das nicht, sonst wuerde das Tempo bei jeder Neuplanung neu anlaufen.
        if (pf.jRestart || total > pf.total0)
            pf.total0 = total;

        float cum = 0.0f;
        for (uint8_t i = 0; i < n; i++)
        {
            const float pStart = constrain(1.0f - (total - cum) / pf.total0, 0.0f, 1.0f);
            const float pMid = constrain(1.0f - (total - cum - 0.5f * seg[i]) / pf.total0, 0.0f, 1.0f);
            cum += seg[i];

            ArrayPoint &a = route[i];
            a.X = (uint16_t)constrain(px[i + 1] + 0.5f, 0.0f, fieldX);
            a.Y = (uint16_t)constrain(py[i + 1] + 0.5f, 0.0f, fieldY);
            a.Andrehwinkel = angle;
            a.Slow = slow;
            a.HoldMs = 0;

            if (i + 1 < n) // Zwischenpunkt: konstantes Tempo, ohne Halt durchfahren
            {
                const float v = minS + (maxS - minS) * speedPatternValue(pattern, pMid);
                a.SpeedPattern = SPattern_Constant;
                a.MaxSpeed = (uint8_t)(v + 0.5f);
                a.MinSpeed = a.MaxSpeed;
                a.PassCm = PF_PASS_CM;
            }
            else // letztes Teilstueck: Pattern bis zum Ziel
            {
                const float v0 = minS + (maxS - minS) * speedPatternValue(pattern, pStart);
                a.SpeedPattern = pattern;
                a.MaxSpeed = (uint8_t)(v0 + 0.5f);
                a.MinSpeed = minS;
                a.PassCm = 0;
            }
        }
        count = n;
        return true;
    }

    enum PlanResult : uint8_t
    {
        PlanIdle,    // keine Suche aktiv
        PlanRunning, // Suche laeuft, naechster Zyklus rechnet weiter
        PlanDone,    // Weg da, route/count gueltig
        PlanFailed   // alle Versuche ohne Weg
    };

    /// Pro Zyklus aufrufen: rechnet hoechstens PF_SLICE_US weiter
    PlanResult servicePlan(ArrayPoint (&route)[ARRAY_MAX_POINTS], uint8_t &count)
    {
        if (!pf.searching)
            return PlanIdle;

        const uint32_t t0 = micros();
        const pathfinder::Status st = pathfinder::stepSearch(PF_SLICE_US);
        pf.slices++;

        PlanResult r;
        if (st == pathfinder::Status::Running)
        {
            r = PlanRunning;
        }
        else if (st == pathfinder::Status::Found)
        {
            pf.searching = false;
            r = finishRoute(route, count) ? PlanDone : PlanFailed;
        }
        else if (nextAttempt()) // ohne Ergebnis -> naechster Versuch (beginSearch kostet ~30 us)
        {
            r = PlanRunning;
        }
        else
        {
            pf.searching = false;
            r = PlanFailed;
        }

        pf.planUs += micros() - t0;
        return r;
    }

    /// Naechster Versuch der Ball-Pfadsuche: 1) mit Partner, 2) ohne (Ball liegt im Partner-Bereich)
    bool bpNextAttempt()
    {
        while (bp.attempt < 2)
        {
            const uint8_t attempt = bp.attempt++;
            if (attempt == 1 && !bp.hasRob)
                continue;
            const bool useRob = (attempt == 0) && bp.hasRob;
            if (pathfinder::beginSearch(bp.sc[0], bp.sc[1], bp.tc[0], bp.tc[1],
                                        PF_NO_OBSTACLE, PF_NO_OBSTACLE, // Ball ist das Ziel, kein Hindernis
                                        useRob ? bp.rc[0] : PF_NO_OBSTACLE, useRob ? bp.rc[1] : PF_NO_OBSTACLE,
                                        PF_SNAP_RADIUS))
            {
                bp.searching = true;
                return true;
            }
        }
        bp.searching = false;
        return false;
    }

    /// Laenge des gefundenen Zellpfads [cm]
    float bpPathLengthCm(float fieldX, float fieldY)
    {
        uint16_t len = 0;
        if (!pathfinder::takePath(bp.path, len) || len < 2)
            return 0.0f;
        const float cw = fieldX / pathfinder::kFieldWidth;
        const float ch = fieldY / pathfinder::kFieldHeight;
        float sum = 0.0f;
        for (uint16_t i = 1; i < len; i++)
        {
            const float dx = ((int)bp.path[i][0] - (int)bp.path[i - 1][0]) * cw;
            const float dy = ((int)bp.path[i][1] - (int)bp.path[i - 1][1]) * ch;
            sum += sqrtf(dx * dx + dy * dy);
        }
        return sum;
    }
}

#endif // PF_AVAILABLE

#ifndef BP_PERIOD_MS
#define BP_PERIOD_MS 100 // Pfadlaenge zum Ball hoechstens so oft neu berechnen [ms]
#endif

/**
 * Pfadlaenge Roboter -> Ball [cm] per A*. Laeuft in systemlib::readSensors();
 * rechnet hoechstens PF_SLICE_US je Zyklus und nur, wenn movePath() den
 * Pathfinder gerade nicht braucht.
 * Rueckgabe: Pfadlaenge [cm], -1 = Ball oder Position unbekannt. Kein Weg -> Luftlinie.
 * Solange die Suche laeuft oder das Ergebnis frisch ist, wird der letzte Wert geliefert.
 */
float Move::updateBallPath(bool ballValid, float ballX, float ballY, bool partnerLinked, float partnerX, float partnerY)
{
    float posX = -1.0f, posY = -1.0f;
    hooks.position(posX, posY);

    if (!ballValid)
    {
#if PF_AVAILABLE
        if (bp.searching)
        {
            pathfinder::abortSearch();
            bp.searching = false;
        }
#endif
        ballPathLast = -1.0f;
        return ballPathLast;
    }

#if PF_AVAILABLE
    if (!bp.searching)
    {
        if (pf.searching || (uint32_t)(millis() - bp.lastMs) < BP_PERIOD_MS)
            return ballPathLast; // Fahrplanung rechnet gerade oder Ergebnis noch frisch: alter Wert bleibt
        bp.lastMs = millis();

        const uint8_t W = pathfinder::kFieldWidth;
        const uint8_t H = pathfinder::kFieldHeight;
        bp.sx = posX;
        bp.sy = posY;
        bp.bx = ballX;
        bp.by = ballY;
        bp.sc[0] = cmToCell(bp.sx, feld_x, W);
        bp.sc[1] = cmToCell(bp.sy, feld_y, H);
        bp.tc[0] = cmToCell(bp.bx, feld_x, W);
        bp.tc[1] = cmToCell(bp.by, feld_y, H);
        bp.hasRob = partnerLinked && partnerX >= 0.0f && partnerY >= 0.0f;
        bp.rc[0] = bp.hasRob ? cmToCell(partnerX, feld_x, W) : PF_NO_OBSTACLE;
        bp.rc[1] = bp.hasRob ? cmToCell(partnerY, feld_y, H) : PF_NO_OBSTACLE;
        bp.attempt = 0;
        if (!bpNextAttempt())
        {
            ballPathLast = hypotf(bp.bx - bp.sx, bp.by - bp.sy); // eingemauert: Luftlinie
            return ballPathLast;
        }
    }

    const pathfinder::Status st = pathfinder::stepSearch(PF_SLICE_US);
    if (st == pathfinder::Status::Running)
        return ballPathLast;
    if (st == pathfinder::Status::Found)
    {
        ballPathLast = bpPathLengthCm(feld_x, feld_y);
        bp.searching = false;
        return ballPathLast;
    }
    if (bpNextAttempt())
        return ballPathLast;
    ballPathLast = hypotf(bp.bx - bp.sx, bp.by - bp.sy); // kein Weg: Luftlinie
    return ballPathLast;
#else
    ballPathLast = hypotf(ballX - posX, ballY - posY);
    return ballPathLast;
#endif
}

/**
 * Hindernisse fuer die Pfadplanung [cm, Feldkoordinaten]. -1 = kein Hindernis.
 * Zyklisch aufrufbar, vor movePath(). Ball = Ball, Roboter = Partner (oder Gegner).
 */
void Move::setPathObstacles(int16_t ballX, int16_t ballY, int16_t robotX, int16_t robotY)
{
#if PF_AVAILABLE
    pf.ballIn[0] = ballX;
    pf.ballIn[1] = ballY;
    pf.robIn[0] = robotX;
    pf.robIn[1] = robotY;
#endif
}

/**
 * Wie moveToPoint(), aber um Hindernisse herum. Zyklisch aufrufen.
 * Alle Parameter wie bei moveToPoint(); das Speed-Pattern gilt fuer die ganze Strecke.
 *
 * Kein Weg gefunden: PF_FALLBACK_DIRECT = 1 faehrt geradeaus per moveToPoint(),
 * sonst bleibt der Roboter stehen und haelt den Winkel. Status: givePathFound().
 */
void Move::movePath(uint16_t X, uint16_t Y, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, int16_t Andrehwinkel, bool Slow)
{
#if PF_AVAILABLE
    // Position unbekannt: moveToPoint() haelt an und regelt den Winkel
    float posX = -1.0f, posY = -1.0f;
    const bool posValid = hooks.position(posX, posY);
    if (posX < 0.0f || posY < 0.0f)
    {
        moveToPoint(X, Y, SpeedPattern, MaxSpeed, MinSpeed, Andrehwinkel, Slow);
        return;
    }

    const uint32_t nowMs = millis();

    const bool settingsChanged = !pf.valid || X != pf.tx || Y != pf.ty || SpeedPattern != pf.pattern || MaxSpeed != pf.maxS || MinSpeed != pf.minS;
    const bool moved = obstacleMoved(pf.ballIn, pf.ballUsed) || obstacleMoved(pf.robIn, pf.robUsed);
    const bool settled = pf.found && giveMoveArrived(); // am Ziel: nicht dauernd neu planen
    const uint32_t interval = pf.found ? PF_REPLAN_MS : PF_REPLAN_FAIL_MS;
    const bool due = !settled && (uint32_t)(nowMs - pf.lastPlanMs) >= interval;
    const bool movedDue = moved && (uint32_t)(nowMs - pf.lastPlanMs) >= PF_REPLAN_MIN_MS;

    // Neue Einstellungen verwerfen eine laufende Suche; sonst laeuft die begonnene Suche zu Ende
    const bool wantPlan = settingsChanged || ((movedDue || due) && !pf.searching);

    PlanResult plan = PlanIdle;
    ArrayPoint route[ARRAY_MAX_POINTS];
    uint8_t count = 0;

    if (wantPlan)
    {
        pf.lastPlanMs = nowMs;
        pf.valid = true;
        pf.tx = X;
        pf.ty = Y;
        pf.pattern = SpeedPattern;
        pf.maxS = MaxSpeed;
        pf.minS = MinSpeed;
        for (uint8_t i = 0; i < 2; i++)
        {
            pf.ballUsed[i] = pf.ballIn[i];
            pf.robUsed[i] = pf.robIn[i];
        }

        const uint32_t t0 = micros();
        if (!startPlan(posX, posY, feld_x, feld_y, X, Y,
                       SpeedPattern, MaxSpeed, MinSpeed, Andrehwinkel, Slow, settingsChanged))
        {
            plan = PlanFailed; // Start oder Ziel eingemauert: gar nicht erst suchen
        }
        pf.planUs += micros() - t0;
    }

    if (plan == PlanIdle)
        plan = servicePlan(route, count); // hoechstens PF_SLICE_US Rechenzeit in diesem Zyklus

    if (plan == PlanDone)
    {
        pf.found = true;
        pf.wpCount = count;
        setPointArray(route, count); // unveraenderte Wegpunkte: kein Neustart
    }
    else if (plan == PlanFailed)
    {
        pf.found = false;
        pf.wpCount = 0;
        resetArray();
    }

    if (pf.found)
    {
        // Winkel darf sich waehrend der Fahrt aendern, ohne dass neu geplant wird
        for (uint8_t i = 0; i < pa.count; i++)
        {
            pa.pts[i].Andrehwinkel = Andrehwinkel;
            pa.pts[i].Slow = Slow;
        }
        startArray();
        updateArray();
    }
    else
    {
#if PF_FALLBACK_DIRECT
        moveToPoint(X, Y, SpeedPattern, MaxSpeed, MinSpeed, Andrehwinkel, Slow);
#else
        hooks.setHeadingRad(Andrehwinkel * DEG_TO_RAD, Slow);
        setOmniWheelDir(0, 0, hooks.headingOutput() * 100);
#endif
    }
#else
    moveToPoint(X, Y, SpeedPattern, MaxSpeed, MinSpeed, Andrehwinkel, Slow);
#endif
}

/**
 * Verwirft Planung, Punkt-Array und Fahrprofil (Speed 0). Aufrufen beim Wechsel in einen anderen
 * Modus, damit die naechste Fahrt ohne Reste der vorigen beginnt.
 */
void Move::resetPathPlan(void)
{
#if PF_AVAILABLE
    pf.searching = false;
    bp.searching = false;
    pathfinder::abortSearch();
    pf.valid = false;
    pf.found = false;
    pf.wpCount = 0;
    pf.total0 = 1.0f;
#endif
    resetArray();
    mv.lastSpeed = 0.0f;
}

#if PF_AVAILABLE
bool Move::givePathFound(void) const { return pf.found; }
uint8_t Move::givePathWaypoints(void) const { return pf.wpCount; }
uint32_t Move::givePathTimeUs(void) const { return pf.planUs; }
#else
bool Move::givePathFound(void) const { return false; }
uint8_t Move::givePathWaypoints(void) const { return 0; }
uint32_t Move::givePathTimeUs(void) const { return 0; }
#endif

void Move::setOmniWheelVek(float vx, float vy, float omega)
{
    float w[4];
    static const float wheelAngles[4] = {45, 315, 135, 225};
    static constexpr float wheelSign[4] = {WHEEL_SIGN_VL, WHEEL_SIGN_VR, WHEEL_SIGN_HL, WHEEL_SIGN_HR};
    for (int i = 0; i < 4; ++i)
    {
        // MOVE_OMEGA_SIGN (params.h): das Vorzeichen, mit dem der Drehanteil
        // gegen den BNO-Heading wirkt -- falsch herum laeuft der Regler davon.
        // WHEEL_SIGN_* / MOVE_WHEEL_ANGLE_OFFSET (params.h): Hardware-
        // Kalibrierung je Rad, siehe docs/Tastenbelegung.md.
        const float th = (wheelAngles[i] + MOVE_WHEEL_ANGLE_OFFSET) * DEG_TO_RAD;
        w[i] = wheelSign[i] * (-sinf(th) * -vx + cosf(th) * vy + MOVE_OMEGA_SIGN * omega);
        w[i] = constrain(w[i], -100, 100);
    }
    hooks.setWheel(0, (int8_t)w[0], true, false);
    hooks.setWheel(1, (int8_t)w[1], true, false);
    hooks.setWheel(2, (int8_t)w[2], true, false);
    hooks.setWheel(3, (int8_t)w[3], true, false);
}

void Move::setOmniWheelDir(float directionDeg, uint8_t speedPercent, float omega)
{
    directionDeg = directionDeg - hooks.heading();

    directionDeg = Util.AMap(directionDeg);

    float w[4];
    static const float wheelAngles[4] = {45, 315, 135, 225};
    // Serial.println("omega : "+String(omega));  // deaktiviert: blockierendes USB-Serial im 100-Hz-Takt verfaelscht dt

    float directionRad = directionDeg * DEG_TO_RAD;
    float speedNorm = speedPercent / 100.0f; // 0..1

    // Fahrtrichtung 0 Grad = vorne, positiv = gegen den Uhrzeigersinn (links).
    //
    // Was die beiden Eingaenge des Rad-Mix unten am Roboter bewirken, folgt aus
    // der Rad-Geometrie (VL 45, VR 315, HL 135, HR 225) und dem Drehsinn der
    // Raeder: +omega auf allen vier Raedern dreht im UHRZEIGERSINN (params.h,
    // MOVE_OMEGA_SIGN). Damit gilt:
    //   vx-Eingang (VL+, VR-, HL+, HR-)  -> faehrt nach VORNE
    //   vy-Eingang (VL+, VR+, HL-, HR-)  -> faehrt nach RECHTS
    // Am Roboter bestaetigt (18.12.26): (vx, vy) = (sin, cos) fuhr bei 0 Grad
    // 90 Grad nach rechts -- der Vorwaertsanteil lag auf dem Seiten-Eingang.
    // Deshalb: vorne = cos auf vx, links = sin mit Minus auf vy (vy zeigt rechts).
    float vx = MOVE_FWD_SIGN * cosf(directionRad) * speedNorm * 100;
    float vy = -sinf(directionRad) * speedNorm * 100;

    static constexpr float wheelSign[4] = {WHEEL_SIGN_VL, WHEEL_SIGN_VR, WHEEL_SIGN_HL, WHEEL_SIGN_HR};
    for (int i = 0; i < 4; ++i)
    {
        const float th = (wheelAngles[i] + MOVE_WHEEL_ANGLE_OFFSET) * DEG_TO_RAD;
        w[i] = wheelSign[i] * (-sinf(th) * -vx + cosf(th) * vy + MOVE_OMEGA_SIGN * omega);
        w[i] = constrain(w[i], -100, 100);
    }

    hooks.setWheel(0, (int8_t)w[0], true, false);
    hooks.setWheel(1, (int8_t)w[1], true, false);
    hooks.setWheel(2, (int8_t)w[2], true, false);
    hooks.setWheel(3, (int8_t)w[3], true, false);
}

namespace
{
int checkWallDistance(float posX, float posY)
{
    const float MARGIN_CM = 20.0f;
    const float FIELD_X_CM = 183.0f;
    const float FIELD_Y_CM = 243.0f;

    // Ungueltige Positionen (z. B. -1 aus der Fallback-Logik) direkt abfangen
    if (posX < 0.0f || posY < 0.0f)
    {
        return -1;
    }

    // Pruefen, ob eine der 4 Waende unterschritten wird
    if (posX < MARGIN_CM || posX > (FIELD_X_CM - MARGIN_CM) ||
        posY < MARGIN_CM || posY > (FIELD_Y_CM - MARGIN_CM))
    {
        return 1; // Naeher als 10 cm an der Wand
    }

    return 0; // Sicherer Bereich
}
}

void Move::moveDir(int16_t Dir, uint8_t Speed, float Andrehwinkel, bool Slow)
{
    hooks.setHeadingRad(Andrehwinkel * DEG_TO_RAD, Slow);
    float posX = -1.0f, posY = -1.0f;
    hooks.position(posX, posY);
    if (checkWallDistance(posX, posY) == 1)
    {
        setOmniWheelDir(Dir, 5, hooks.headingOutput() * 100);
    }
    else
    {
        setOmniWheelDir(Dir, Speed, hooks.headingOutput() * 100);
    }
}
