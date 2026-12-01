/*
 * ============================================================================
 *  claudeTactic_Standard  --  Standardtaktik, Variante MIT Dribbler
 * ============================================================================
 *  Bodensee Koalas, RoboCupJunior Soccer 2v2 Infrared (Lightweight).
 *  Zum Flashen nach src/ kopieren (dort darf nur EIN Sketch liegen).
 *
 *  Die Datei ohne Dribbler (claudeTactic_Standard_NoDribbler.cpp) ist bis auf
 *  TACTIC_USE_DRIBBLER identisch. Aenderungen immer in beiden Dateien nachziehen.
 *
 *  Ablauf
 *  ------
 *   1. Ballanfahrt   Ball weit weg  -> A*-Pathfinding (moveToPointAvoid) zu einem Punkt
 *                                      HINTER dem Ball, der Ball ist dabei Hindernis.
 *                    Ball nah       -> Umkreisen/Aufnehmen direkt nach IR-Winkel
 *                                      (funktioniert auch ganz ohne Position).
 *   2. Toranfahrt    Ball am Roboter -> Richtung Tor fahren, auf das Tor ausrichten,
 *                                      schiessen sobald der Schuss ins Tor zeigt.
 *   3. Linie weich   Position: Zielpunkte werden ins erlaubte Feld gezogen, jede direkte
 *                    Fahrt wird zur Linie hin abgebremst (fieldGuard).
 *   4. Linie hart    Liniensensoren: sieht ein Sensor Weiss, wird ALLES ueberstimmt und
 *                    der Roboter faehrt von der Linie weg (lineGuard).
 *
 *  Regeln, die hier eingebaut sind (RCJ Soccer Rules 2026 + Field Specification)
 *  ----------------------------------------------------------------------------
 *   - Feld 182 x 243 cm bis zur Wand, weisse Linie 12 cm vor der Wand.
 *   - "Out of bounds": Roboter beruehrt die Wand ODER steht komplett im Strafraum
 *     -> 1 Minute raus. Deshalb bleibt die Robotermitte immer innerhalb der Linie und
 *     komplett ausserhalb beider Strafraeume (80 x 25 cm vor jedem Tor).
 *   - Tor 60 cm breit, zaehlt wenn der Ball die Rueckwand trifft.
 *   - Ball darf nicht festgehalten werden, Dribbler (Backspin) ist erlaubt,
 *     Fangzone max. 1,5 cm.
 *   - Schussstaerke wird geprueft (Anhang A) -> KICK_PULSE_MS am Roboter einstellen.
 *
 *  VOR DEM ERSTEN SPIEL AM ROBOTER PRUEFEN  (alles im Namespace cfg)
 *  ----------------------------------------------------------------
 *   [ ] IR_ANGLE_SIGN   Ball links vom Roboter -> ballRel muss POSITIV sein.
 *   [ ] IR_DIST_TO_CM   giveBallDistance() wird hier als Millimeter angenommen.
 *   [ ] LINE_SENSOR_SIGN / LINE_SENSOR_OFFSET_DEG   Sensor 0 = vorne? Zaehlrichtung?
 *   [ ] HAS_BALL_DIST_CM / HAS_BALL_ANGLE_DEG       Ball in der Fangzone -> hasBall.
 *   [ ] KICK_PULSE_MS, DRIBBLER_SPEED (Vorzeichen = Drehrichtung).
 *   [ ] TACTIC_DEBUG 1 gibt alle Werte ueber USB-Serial aus.
 *
 *  Winkel: Grad, 0 = Richtung gegnerisches Tor (+Y), positiv = gegen den Uhrzeigersinn
 *  (links), +X (rechts) = -90. Das ist die Konvention von systemlib::moveToPoint().
 * ============================================================================
 */

#include <Arduino.h>
#include <systemlib.h>

#define TACTIC_USE_DRIBBLER 1 // 1 = mit Dribbler, 0 = ohne
#define TACTIC_DEBUG 0        // 1 = Statuszeile ueber USB-Serial (alle 200 ms)

systemlib sys;

/* ============================================================================
 *  Einstellungen
 * ========================================================================== */
namespace cfg
{
    // ---- Feld [cm], Ursprung links unten am eigenen Tor --------------------
    constexpr float FIELD_W = POS_FIELD_X_CM;      // 182
    constexpr float FIELD_H = POS_FIELD_Y_CM;      // 243
    constexpr float LINE_CM = 12.0f;               // Linie -> Wand
    constexpr float GOAL_X = FIELD_W * 0.5f;       // Tormitte
    constexpr float GOAL_HALF_W = 30.0f;           // Tor 60 cm breit
    constexpr float OWN_GOAL_Y = LINE_CM;          // eigene Torlinie
    constexpr float OPP_GOAL_Y = FIELD_H - LINE_CM; // gegnerische Torlinie
    constexpr float PEN_HALF_W = 40.0f;            // Strafraum 80 cm breit
    constexpr float PEN_DEPTH = 25.0f;             // ... und 25 cm tief
    constexpr float ROBOT_R = 11.0f;               // Roboterradius (max. 22 cm Durchmesser)

    // ---- Weiche Liniengrenze (Position) ------------------------------------
    constexpr float SOFT_MARGIN = 10.0f;  // Robotermitte bleibt so weit innerhalb der Linie
    constexpr float PEN_KEEPOUT = 12.0f;  // Abstand Robotermitte -> Strafraumlinie (>= Radius: nie drin)
    // Gegnerischer Strafraum: so weit darf die Robotermitte ueber die Strafraumlinie (0 = gar nicht).
    // Verboten ist nur "komplett drin" (ab 11 cm). Bei > 0 wird die harte Liniengrenze an dieser
    // Linie per Position ausgeblendet -- nur mit zuverlaessiger Position benutzen!
    constexpr float PEN_ENTER_OPP_CM = 0.0f;
    constexpr float GUARD_KV = 4.0f;      // erlaubter Speed zur Grenze hin [% je cm Restabstand]
    constexpr float GUARD_PUSH_MIN = 10.0f; // Mindest-Speed zurueck, wenn die Grenze ueberschritten ist
    constexpr float GUARD_PUSH_MAX = 45.0f;

    constexpr float X_MIN = LINE_CM + SOFT_MARGIN;
    constexpr float X_MAX = FIELD_W - LINE_CM - SOFT_MARGIN;
    constexpr float Y_MIN = LINE_CM + SOFT_MARGIN;
    constexpr float Y_MAX = FIELD_H - LINE_CM - SOFT_MARGIN;
    constexpr float PEN_X_HALF = PEN_HALF_W + PEN_KEEPOUT;             // halbe Breite der Sperrzone
    constexpr float PEN_Y_OWN = OWN_GOAL_Y + PEN_DEPTH + PEN_KEEPOUT;  // darunter (vor dem eigenen Tor) gesperrt
    constexpr float PEN_LINE_OPP_Y = OPP_GOAL_Y - PEN_DEPTH;           // vordere Linie des gegnerischen Strafraums
    constexpr float PEN_Y_OPP = (PEN_ENTER_OPP_CM > 0.0f) ? (PEN_LINE_OPP_Y + PEN_ENTER_OPP_CM)
                                                          : (PEN_LINE_OPP_Y - PEN_KEEPOUT); // darueber gesperrt

    // ---- Harte Liniengrenze (Liniensensoren) -------------------------------
    constexpr float LINE_SENSOR_SIGN = -1.0f;       // -1: Sensorindex zaehlt im Uhrzeigersinn (Coding_Rules.md)
    constexpr float LINE_SENSOR_OFFSET_DEG = 0.0f;  // Winkel von Sensor 0 (0 = vorne)
    constexpr float LINE_SENSOR_STEP_DEG = 7.5f;    // 48 Sensoren
    constexpr uint8_t LINE_MIN_SENSORS = 1;         // so viele Sensoren muessen Weiss sehen
    constexpr uint32_t LINE_CLEAR_MS = 180;         // so lange nach dem letzten Weiss weiter wegfahren
    constexpr uint32_t LINE_STUCK_MS = 3000;        // Sensor laenger als das dauernd aktiv -> wird ignoriert
    constexpr float LINE_ESCAPE_SPEED = 50.0f;      // [%]
    constexpr float LINE_POS_CHECK_CM = 25.0f;      // Position naeher als das an einer Linie -> Plausibilitaetspruefung

    // ---- Ball (IR-Ring) ----------------------------------------------------
    constexpr float IR_ANGLE_SIGN = 1.0f;        // +1: IR-Winkel positiv = links (wie Fahrtrichtung), -1 = gespiegelt
    constexpr float IR_ANGLE_OFFSET_DEG = 0.0f;  // IR-Winkel, wenn der Ball genau vorne liegt
    constexpr float IR_RAW_MIN = 25.0f;          // Rohdistanz darunter = kein Ball (wie systemlib::readIR)
    constexpr float IR_DIST_TO_CM = 0.1f;        // giveBallDistance() [mm] -> cm
    constexpr uint32_t BALL_MEMORY_MS = 400;     // so lange gilt der Ball nach dem letzten Sehen als bekannt
    constexpr float BALL_FILTER_TAU_S = 0.05f;   // Glaettung der Ballposition

    constexpr float HAS_BALL_ANGLE_DEG = 14.0f;  // Ball in der Fangzone: |Winkel| kleiner ...
    constexpr float HAS_BALL_DIST_CM = 13.5f;    // ... und Abstand Robotermitte -> Ball kleiner
    constexpr uint32_t HAS_BALL_ON_MS = 30;
    constexpr uint32_t HAS_BALL_OFF_MS = 150;
    constexpr bool USE_LIGHT_BARRIER = false;    // Lichtschranke zusaetzlich auswerten (erst Schwelle messen!)
    constexpr int LIGHT_BARRIER_THRESHOLD = 500; // analogRead(LIGHT_BARRIER)
    constexpr bool LIGHT_BARRIER_BALL_IS_LOW = true;

    // ---- Kicker / Dribbler -------------------------------------------------
    constexpr uint32_t KICK_PULSE_MS = 30;       // Einschaltdauer der Spule
    constexpr uint32_t KICK_COOLDOWN_MS = 1200;  // Nachladen
    constexpr int8_t DRIBBLER_SPEED = 60;        // [%], Vorzeichen = Drehrichtung
    constexpr float DRIBBLER_ON_DIST_CM = 35.0f; // Dribbler laeuft, wenn der Ball naeher ist

    // ---- Fahren ------------------------------------------------------------
    constexpr uint8_t SPEED_PATH_FAST = 70; // Pathfinding, Ziel weiter als PATH_FAST_CM
    constexpr uint8_t SPEED_PATH_MID = 50;
    constexpr uint8_t SPEED_PATH_SLOW = 35; // Ziel naeher als PATH_SLOW_CM
    constexpr float PATH_FAST_CM = 60.0f;
    constexpr float PATH_SLOW_CM = 25.0f;
    constexpr float PATH_BALL_ENTER_CM = 32.0f; // Ball naeher als das am Roboter: ohne A* direkt am Ball vorbeifahren
    constexpr float PATH_BALL_EXIT_CM = 40.0f;
    constexpr float PATH_TARGET_HYST_CM = 6.0f;  // Ziel wird erst ab dieser Aenderung neu gesetzt (sonst plant A* dauernd neu)
    constexpr uint32_t PATH_TARGET_HOLD_MS = 250;

    constexpr float NEAR_ENTER_CM = 38.0f;  // Ball naeher: Pathfinding -> direktes Umkreisen
    constexpr float NEAR_EXIT_CM = 50.0f;
    constexpr float STAGE_DIST_CM = 22.0f;  // Pathfinding-Ziel: so weit hinter dem Ball
    constexpr float ORBIT_RADIUS_CM = 24.0f; // Abstand beim Umkreisen
    constexpr float ORBIT_GAIN = 2.5f;       // Versatzwinkel je Grad Fehler
    constexpr float SPEED_ORBIT = 45.0f;
    constexpr float SPEED_ORBIT_FAR = 60.0f; // ohne Position, Ball weit weg
    constexpr float SPEED_CAPTURE = TACTIC_USE_DRIBBLER ? 30.0f : 40.0f; // letztes Stueck auf den Ball
    constexpr float CAPTURE_CONE_DEG = 25.0f;
    constexpr float CAPTURE_DIST_CM = 11.6f; // Robotermitte -> Ballmitte, wenn der Ball in der Fangzone liegt
    constexpr float APPROACH_MAX_DEG = TACTIC_USE_DRIBBLER ? 120.0f : 45.0f; // so weit darf die Anfahrrichtung von "Richtung Tor" abweichen

    constexpr float SPEED_ATTACK = TACTIC_USE_DRIBBLER ? 55.0f : 50.0f;
    constexpr float AIM_MAX_DEG = TACTIC_USE_DRIBBLER ? 60.0f : 40.0f;   // max. Verdrehung zum Tor
    constexpr float AIM_RATE_DPS = TACTIC_USE_DRIBBLER ? 220.0f : 120.0f; // Drehrate mit Ball
    constexpr float TURN_RATE_DPS = 360.0f;                              // Drehrate ohne Ball
    constexpr float BALL_KEEP_GAIN = 1.2f;   // ohne Dribbler: dem Ball seitlich nachsteuern
    constexpr float KICK_RANGE_CM = 110.0f;  // Schuss erst naeher als das an der Torlinie
    constexpr float KICK_GOAL_MARGIN_CM = 9.0f; // Abstand des Schusses zum Pfosten
    constexpr float KICK_HEADING_TOL_DEG = 8.0f;
    constexpr uint32_t ATTACK_TIMEOUT_MS = 3000; // Ball so lange am Roboter ohne Schuss -> trotzdem schiessen
    constexpr uint32_t BLIND_KICK_MS = 600;      // ohne Position: nach dieser Zeit mit Ball geradeaus schiessen

    constexpr float HOME_X = GOAL_X; // Warteposition ohne Ball
    constexpr float HOME_Y = 90.0f;
}

/* ============================================================================
 *  Hilfsfunktionen
 * ========================================================================== */
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline float signf(float v) { return v < 0.0f ? -1.0f : 1.0f; }
static inline float wrap180(float a) { return Util.AMap(a); }
/// Richtung [Grad] des Vektors (dx, dy): 0 = +Y, positiv = links
static inline float dirOf(float dx, float dy) { return atan2f(-dx, dy) * RAD_TO_DEG; }
static inline float dirX(float deg) { return -sinf(deg * DEG_TO_RAD); }
static inline float dirY(float deg) { return cosf(deg * DEG_TO_RAD); }

/* ============================================================================
 *  Weltmodell: alles, was die Taktik pro Zyklus wissen muss
 * ========================================================================== */
struct World
{
    uint32_t nowMs = 0;
    float dt = 0.001f; // Zykluszeit [s]

    float px = 0, py = 0; // Roboterposition [cm]
    bool posOk = false;
    float heading = 0; // [Grad]

    bool ballSeen = false;   // in diesem Zyklus gesehen
    bool ballKnown = false;  // innerhalb BALL_MEMORY_MS gesehen
    float ballRel = 0;       // Ballwinkel relativ zum Roboter
    float ballField = 0;     // Ballrichtung im Feld
    float ballDist = 999;    // Robotermitte -> Ball [cm]
    uint32_t ballSeenMs = 0;

    float bx = 0, by = 0;    // Ballposition im Feld (geglaettet)
    bool ballPosOk = false;
    uint32_t ballPosMs = 0;

    bool hasBall = false;
    uint32_t hasBallSinceMs = 0;
    uint32_t hasRawChangeMs = 0;
    bool hasRaw = false;
};
static World W;

static void worldUpdate()
{
    static uint32_t lastUs = 0;
    const uint32_t nowUs = micros();
    W.dt = (lastUs == 0) ? 0.001f : clampf((uint32_t)(nowUs - lastUs) * 1e-6f, 0.0002f, 0.05f);
    lastUs = nowUs;
    W.nowMs = millis();

    W.px = sys.Position.X;
    W.py = sys.Position.Y;
    W.posOk = (W.px >= 0.0f && W.py >= 0.0f && isfinite(W.px) && isfinite(W.py));
    const float h = sys.giveOrbitDir();
    if (isfinite(h))
        W.heading = h;

    // ---- Ball ----------------------------------------------------------------
    // Sichtbarkeit ueber die ROHdistanz: giveBallDistance() ist auch bei sehr nahem Ball 0.
    W.ballSeen = sys.giveRawBallDistance() > cfg::IR_RAW_MIN;
    if (W.ballSeen)
    {
        W.ballRel = wrap180(cfg::IR_ANGLE_SIGN * sys.giveRawBallAngle() - cfg::IR_ANGLE_OFFSET_DEG);
        W.ballDist = clampf(sys.giveBallDistance() * cfg::IR_DIST_TO_CM, 4.0f, 320.0f);
        W.ballSeenMs = W.nowMs;
    }
    W.ballKnown = W.ballSeenMs != 0 && (uint32_t)(W.nowMs - W.ballSeenMs) <= cfg::BALL_MEMORY_MS;
    W.ballField = wrap180(W.ballRel + W.heading);

    if (W.ballSeen && W.posOk)
    {
        const float rx = clampf(W.px + dirX(W.ballField) * W.ballDist, 2.0f, cfg::FIELD_W - 2.0f);
        const float ry = clampf(W.py + dirY(W.ballField) * W.ballDist, 2.0f, cfg::FIELD_H - 2.0f);
        if (!W.ballPosOk || (uint32_t)(W.nowMs - W.ballPosMs) > 300)
        {
            W.bx = rx;
            W.by = ry;
        }
        else
        {
            const float a = W.dt / (cfg::BALL_FILTER_TAU_S + W.dt);
            W.bx += (rx - W.bx) * a;
            W.by += (ry - W.by) * a;
        }
        W.ballPosOk = true;
        W.ballPosMs = W.nowMs;
    }
    else if (!W.ballKnown || !W.posOk)
    {
        W.ballPosOk = false;
    }

    // ---- Ball in der Fangzone? (entprellt) ------------------------------------
    bool raw = W.ballSeen && fabsf(W.ballRel) < cfg::HAS_BALL_ANGLE_DEG && W.ballDist < cfg::HAS_BALL_DIST_CM;
    if (cfg::USE_LIGHT_BARRIER)
    {
        const bool low = analogRead(LIGHT_BARRIER) < cfg::LIGHT_BARRIER_THRESHOLD;
        raw = raw || (low == cfg::LIGHT_BARRIER_BALL_IS_LOW);
    }
    if (raw != W.hasRaw)
    {
        W.hasRaw = raw;
        W.hasRawChangeMs = W.nowMs;
    }
    const uint32_t stable = W.nowMs - W.hasRawChangeMs;
    if (!W.hasBall && raw && stable >= cfg::HAS_BALL_ON_MS)
    {
        W.hasBall = true;
        W.hasBallSinceMs = W.nowMs;
    }
    else if (W.hasBall && !raw && stable >= cfg::HAS_BALL_OFF_MS)
    {
        W.hasBall = false;
    }
}

/* ============================================================================
 *  Kicker und Dribbler
 * ========================================================================== */
static uint32_t kickStartMs = 0;
static bool kickActive = false;

/// Jeden Zyklus aufrufen (auch im Stopp): schaltet die Spule sicher wieder ab.
static void kickerUpdate()
{
    if (kickActive && (uint32_t)(millis() - kickStartMs) >= cfg::KICK_PULSE_MS)
    {
        digitalWrite(KICKER_PORT, LOW);
        kickActive = false;
    }
}

static bool kickReady() { return !kickActive && (kickStartMs == 0 || (uint32_t)(millis() - kickStartMs) >= cfg::KICK_COOLDOWN_MS); }

static bool kick()
{
    if (!kickReady())
        return false;
    kickStartMs = millis() | 1u;
    kickActive = true;
    digitalWrite(KICKER_PORT, HIGH);
    return true;
}

static void setDribbler(bool on)
{
#if TACTIC_USE_DRIBBLER
    sys.setMotorData((uint8_t)MotorDR_ID, (int8_t)(on ? cfg::DRIBBLER_SPEED : 0), on, !on);
#else
    (void)on;
    sys.setMotorData((uint8_t)MotorDR_ID, (int8_t)0, false, true);
#endif
}

/* ============================================================================
 *  Weiche Liniengrenze: Position
 * ========================================================================== */

/// Zielpunkt in den erlaubten Bereich ziehen (innerhalb der Linie, ausserhalb der Strafraeume).
static void clampToSafe(float &x, float &y)
{
    x = clampf(x, cfg::X_MIN, cfg::X_MAX);
    y = clampf(y, cfg::Y_MIN, cfg::Y_MAX);

    const float side = cfg::PEN_X_HALF - fabsf(x - cfg::GOAL_X); // > 0: in der Breite der Sperrzone
    if (side <= 0.0f)
        return;
    if (y < cfg::PEN_Y_OWN)
    {
        if (cfg::PEN_Y_OWN - y <= side)
            y = cfg::PEN_Y_OWN;
        else
            x = cfg::GOAL_X + signf(x - cfg::GOAL_X) * cfg::PEN_X_HALF;
    }
    else if (y > cfg::PEN_Y_OPP)
    {
        if (y - cfg::PEN_Y_OPP <= side)
            y = cfg::PEN_Y_OPP;
        else
            x = cfg::GOAL_X + signf(x - cfg::GOAL_X) * cfg::PEN_X_HALF;
    }
}

static bool inSafeZone(float x, float y, float tol = 0.5f)
{
    float cx = x, cy = y;
    clampToSafe(cx, cy);
    return fabsf(cx - x) <= tol && fabsf(cy - y) <= tol;
}

/// Geschwindigkeitsanteil zur Grenze hin begrenzen. d = Restabstand zur Grenze (negativ = schon drueber).
/// vOut = Anteil zur Grenze hin (positiv = nach aussen). Rueckgabe: neuer Anteil.
static float guardAxis(float vOut, float d)
{
    if (d <= 0.0f)
        return -clampf(cfg::GUARD_PUSH_MIN - d * cfg::GUARD_KV, cfg::GUARD_PUSH_MIN, cfg::GUARD_PUSH_MAX); // zurueck ins Feld
    const float lim = d * cfg::GUARD_KV;
    return vOut > lim ? lim : vOut;
}

/// Feld-Geschwindigkeit (vx, vy) [%] so begrenzen, dass die Robotermitte im erlaubten Bereich bleibt.
static void fieldGuard(float &vx, float &vy)
{
    if (!W.posOk)
        return;

    // Aussenlinien
    vx = -guardAxis(-vx, W.px - cfg::X_MIN);
    vx = guardAxis(vx, cfg::X_MAX - W.px);
    vy = -guardAxis(-vy, W.py - cfg::Y_MIN);
    vy = guardAxis(vy, cfg::Y_MAX - W.py);

    // Strafraeume: own = Sperrzone unterhalb PEN_Y_OWN, opp = oberhalb PEN_Y_OPP
    const float side = cfg::PEN_X_HALF - fabsf(W.px - cfg::GOAL_X); // > 0: in der Breite der Sperrzone
    const float sgn = signf(W.px - cfg::GOAL_X);
    for (uint8_t k = 0; k < 2; k++)
    {
        const bool own = (k == 0);
        const float depth = own ? (cfg::PEN_Y_OWN - W.py) : (W.py - cfg::PEN_Y_OPP); // > 0: in der Tiefe der Sperrzone
        const float ys = own ? -1.0f : 1.0f;                                        // Richtung in die Zone hinein
        if (side > 0.0f && depth > 0.0f)
        {
            // schon in der Sperrzone: auf dem kuerzesten Weg hinaus
            if (depth <= side)
                vy = ys * guardAxis(ys * vy, -depth);
            else
                vx = -sgn * guardAxis(-sgn * vx, -side);
        }
        else if (side > 0.0f)
        {
            vy = ys * guardAxis(ys * vy, -depth); // vor der Zone: nicht hineinfahren
        }
        else if (depth > 0.0f)
        {
            vx = -sgn * guardAxis(-sgn * vx, -side); // neben der Zone: nicht seitlich hinein
        }
    }
}

/// Richtung weg von der naechsten weissen Linie und Abstand dorthin (nur mit gueltiger Position).
static float nearestLine(float &inwardDir)
{
    float best = W.px - cfg::LINE_CM;
    inwardDir = -90.0f; // linke Linie -> nach rechts (+X)
    float d = (cfg::FIELD_W - cfg::LINE_CM) - W.px;
    if (d < best) { best = d; inwardDir = 90.0f; }
    d = W.py - cfg::LINE_CM;
    if (d < best) { best = d; inwardDir = 0.0f; }
    d = (cfg::FIELD_H - cfg::LINE_CM) - W.py;
    if (d < best) { best = d; inwardDir = 180.0f; }

    // Strafraumlinien (Rechteck, Eckenradius vernachlaessigt)
    const float ox = fabsf(W.px - cfg::GOAL_X) - cfg::PEN_HALF_W; // > 0: seitlich neben dem Strafraum
    for (uint8_t k = 0; k < 2; k++)
    {
        const bool own = (k == 0);
        const float oy = own ? (W.py - (cfg::OWN_GOAL_Y + cfg::PEN_DEPTH)) : ((cfg::OPP_GOAL_Y - cfg::PEN_DEPTH) - W.py); // > 0: vor dem Strafraum
        float dist, dir;
        if (ox <= 0.0f && oy <= 0.0f) // im Strafraum
        {
            if (-oy < -ox) { dist = -oy; dir = own ? 0.0f : 180.0f; }
            else { dist = -ox; dir = (W.px > cfg::GOAL_X) ? -90.0f : 90.0f; }
        }
        else if (ox <= 0.0f) { dist = oy; dir = own ? 0.0f : 180.0f; }
        else if (oy <= 0.0f) { dist = ox; dir = (W.px > cfg::GOAL_X) ? -90.0f : 90.0f; }
        else
        {
            dist = sqrtf(ox * ox + oy * oy);
            dir = dirOf((W.px > cfg::GOAL_X) ? ox : -ox, own ? oy : -oy);
        }
        if (dist < best) { best = dist; inwardDir = dir; }
    }
    return best;
}

/* ============================================================================
 *  Fahrbefehle
 *  Alle direkten Fahrten laufen ueber drive(), Pathfinding ueber pathTo().
 *  WICHTIG: systemlib::readSensors() ruft updateArray() auf. Solange das Punkt-Array
 *  des Pathfinders laeuft, ueberschreibt es jeden direkten Motorbefehl -- deshalb
 *  verwirft leavePathMode() die Planung, bevor direkt gefahren wird.
 * ========================================================================== */
static bool pathActive = false;
static float pathTx = -100, pathTy = -100;
static uint32_t pathTargetMs = 0;
static uint8_t pathSpeed = 0;
static float headingSet = 0;   // aktueller Soll-Winkel [Grad], wird mit begrenzter Rate nachgefuehrt
static float lastDriveDir = 0; // letzte kommandierte Fahrtrichtung (Feld)

static void leavePathMode()
{
    if (pathActive)
    {
        sys.resetPathPlan();
        pathActive = false;
    }
}

/// Soll-Winkel mit begrenzter Drehrate auf target nachfuehren.
static void aimHeading(float target, float rateDps)
{
    const float err = wrap180(target - headingSet);
    const float step = rateDps * W.dt;
    headingSet = wrap180(headingSet + clampf(err, -step, step));
}

/// Direkt in Feldrichtung dirDeg fahren. guard = weiche Liniengrenze anwenden.
static void drive(float dirDeg, float speed, bool guard = true)
{
    leavePathMode();
    float vx = dirX(dirDeg) * speed;
    float vy = dirY(dirDeg) * speed;
    if (guard)
        fieldGuard(vx, vy);
    const float v = clampf(sqrtf(vx * vx + vy * vy), 0.0f, 100.0f);
    if (v > 0.5f)
        lastDriveDir = dirOf(vx, vy);
    sys.setHeading(headingSet * DEG_TO_RAD);
    sys.setOmniWheelDir(lastDriveDir, (uint8_t)(v + 0.5f), sys.giveHeadingController() * 100.0f);
}

/// Mit A*-Pathfinding zu einem Punkt fahren. avoidBall = Ball als Hindernis eintragen.
static void pathTo(float x, float y, bool avoidBall)
{
    clampToSafe(x, y);

    // Ball direkt neben dem Roboter: die Sperrflaeche der A*-Karte um den Ball ist schmaler als der
    // Roboter, der geplante Weg wuerde den Ball mitnehmen (im Zweifel Richtung eigenes Tor).
    // Deshalb hier ohne Pathfinding: Fahrtrichtung so weit wegdrehen, dass der Roboter am Ball vorbeikommt.
    static bool passing = false;
    if (avoidBall && W.ballKnown && W.ballDist < (passing ? cfg::PATH_BALL_EXIT_CM : cfg::PATH_BALL_ENTER_CM))
    {
        passing = true;
        const float dxT = x - W.px, dyT = y - W.py;
        const float dT = sqrtf(dxT * dxT + dyT * dyT);
        float dir = dirOf(dxT, dyT);
        const float off = wrap180(dir - W.ballField); // Winkel zwischen Fahrtrichtung und Ball
        const float clearance = cfg::ROBOT_R + 9.0f;  // Robotermitte -> Ballmitte beim Vorbeifahren
        const float need = asinf(clampf(clearance / fmaxf(W.ballDist, clearance), 0.0f, 1.0f)) * RAD_TO_DEG + 10.0f;
        if (fabsf(off) < need)
        {
            static float passSide = 1.0f;
            if (fabsf(off) > 8.0f)
                passSide = signf(off);
            dir = wrap180(W.ballField + passSide * need);
        }
        drive(dir, (dT < 2.0f) ? 0.0f : clampf(dT * 3.0f, 12.0f, cfg::SPEED_ORBIT));
        return;
    }
    passing = false;
    const float ex = x - pathTx, ey = y - pathTy;
    const float e2 = ex * ex + ey * ey;
    // Ziel nur bei deutlicher Aenderung neu setzen: jedes neue Ziel verwirft die laufende A*-Suche
    if (!pathActive || e2 > cfg::PATH_TARGET_HYST_CM * cfg::PATH_TARGET_HYST_CM ||
        (e2 > 4.0f && (uint32_t)(W.nowMs - pathTargetMs) > cfg::PATH_TARGET_HOLD_MS))
    {
        pathTx = roundf(x);
        pathTy = roundf(y);
        pathTargetMs = W.nowMs;
    }

    // Tempo in drei Stufen mit Hysterese (auch eine Tempoaenderung loest eine Neuplanung aus)
    const float dx = pathTx - W.px, dy = pathTy - W.py;
    const float d = sqrtf(dx * dx + dy * dy);
    if (!pathActive)
        pathSpeed = cfg::SPEED_PATH_MID;
    if (d > cfg::PATH_FAST_CM + 6.0f)
        pathSpeed = cfg::SPEED_PATH_FAST;
    else if (d < cfg::PATH_SLOW_CM - 4.0f)
        pathSpeed = cfg::SPEED_PATH_SLOW;
    else if (d > cfg::PATH_SLOW_CM + 4.0f && d < cfg::PATH_FAST_CM - 6.0f)
        pathSpeed = cfg::SPEED_PATH_MID;

    if (avoidBall && W.ballPosOk)
        sys.setPathObstacles((int16_t)W.bx, (int16_t)W.by, -1, -1);
    else
        sys.setPathObstacles(-1, -1, -1, -1);

    pathActive = true;
    lastDriveDir = dirOf(dx, dy);
    sys.moveToPointAvoid((uint16_t)pathTx, (uint16_t)pathTy, SPattern_Constant, pathSpeed, pathSpeed, (int16_t)lroundf(headingSet));
}

static void stopDrive()
{
    leavePathMode();
    sys.setHeading(headingSet * DEG_TO_RAD);
    sys.setOmniWheelDir(0, 0, sys.giveHeadingController() * 100.0f);
}

/// Alles aus (Spiel angehalten).
static void haltAll()
{
    leavePathMode();
    headingSet = W.heading;
    sys.setHeading(headingSet * DEG_TO_RAD);
    sys.setMotorData((uint8_t)MotorVL_ID, (int8_t)0, false, true);
    sys.setMotorData((uint8_t)MotorVR_ID, (int8_t)0, false, true);
    sys.setMotorData((uint8_t)MotorHL_ID, (int8_t)0, false, true);
    sys.setMotorData((uint8_t)MotorHR_ID, (int8_t)0, false, true);
    setDribbler(false);
}

/* ============================================================================
 *  Harte Liniengrenze: Liniensensoren
 *  Beim ersten Weiss wird die Richtung ZUR Linie (im Feld) gemerkt. Solange Weiss gesehen
 *  wird (+ LINE_CLEAR_MS), faehrt der Roboter in die Gegenrichtung. Kippt die gemessene
 *  Richtung um mehr als 120 Grad, ist die Robotermitte ueber die Linie -> gemerkte Richtung
 *  bleibt. Mit gueltiger Position nahe einer Linie wird zusaetzlich geprueft, ob die
 *  Fluchtrichtung ins Feld zeigt.
 * ========================================================================== */
static bool lineActive = false;
static float lineToDir = 0;         // Richtung zur Linie (Feld)
static uint32_t lineSeenMs = 0;
static uint32_t lineOnSince[48] = {0};

/// true, wenn der Roboter laut Position an der gegnerischen Strafraumlinie steht und sie betreten darf.
static bool atOppPenaltyLine()
{
    return cfg::PEN_ENTER_OPP_CM > 0.0f && W.posOk &&
           fabsf(W.px - cfg::GOAL_X) < cfg::PEN_HALF_W + 13.0f &&
           W.py > cfg::PEN_LINE_OPP_Y - 13.0f && W.py < cfg::PEN_Y_OPP + 5.0f;
}

static bool lineGuardUpdate()
{
    float sx = 0.0f, sy = 0.0f;
    uint8_t n = 0;
    const bool ignore = atOppPenaltyLine() && !lineActive;
    for (uint8_t i = 0; i < 48 && !ignore; i++)
    {
        if (!sys.line_bool_array[i])
        {
            lineOnSince[i] = 0;
            continue;
        }
        if (lineOnSince[i] == 0)
            lineOnSince[i] = W.nowMs | 1u;
        if ((uint32_t)(W.nowMs - lineOnSince[i]) > cfg::LINE_STUCK_MS)
            continue; // haengender / falsch kalibrierter Sensor
        const float a = cfg::LINE_SENSOR_SIGN * i * cfg::LINE_SENSOR_STEP_DEG + cfg::LINE_SENSOR_OFFSET_DEG;
        sx += dirX(a);
        sy += dirY(a);
        n++;
    }

    if (n >= cfg::LINE_MIN_SENSORS)
    {
        lineSeenMs = W.nowMs;
        const bool clear = sqrtf(sx * sx + sy * sy) > 0.2f * n; // Sensoren liegen nicht genau gegenueber
        const float measured = wrap180(dirOf(sx, sy) + W.heading);
        if (!lineActive)
        {
            lineActive = true;
            lineToDir = clear ? measured : lastDriveDir; // Linie mitten unter dem Roboter: wir kamen aus lastDriveDir
        }
        else if (clear)
        {
            // Bis 120 Grad Abweichung ist es eine andere Linie (Ecke: zweite Linie quer zur ersten)
            // -> Richtung nachfuehren. Darueber ist es dieselbe Linie von der anderen Seite
            // (Robotermitte ist drueber) -> gemerkte Richtung behalten.
            const float diff = wrap180(measured - lineToDir);
            if (fabsf(diff) < 120.0f)
                lineToDir = wrap180(lineToDir + 0.2f * diff);
        }
    }
    else if (lineActive && (uint32_t)(W.nowMs - lineSeenMs) > cfg::LINE_CLEAR_MS)
    {
        lineActive = false;
    }
    return lineActive;
}

static void lineGuardDrive()
{
    float escape = wrap180(lineToDir + 180.0f);
    if (W.posOk)
    {
        float inward;
        if (nearestLine(inward) < cfg::LINE_POS_CHECK_CM && fabsf(wrap180(escape - inward)) > 90.0f)
            escape = inward; // Sensoren und Position widersprechen sich -> ins Feld
    }
    drive(escape, cfg::LINE_ESCAPE_SPEED, false);
}

/* ============================================================================
 *  Ballanfahrt
 * ========================================================================== */

/// Anfahrrichtung waehlen: moeglichst pref, aber der Roboter muss den Ball von dort auch erreichen
/// koennen, ohne den erlaubten Bereich zu verlassen (Ball an der Linie / im Aus: schraeg oder frontal anfahren).
static float chooseApproachHeading(float pref)
{
    if (!W.posOk || !W.ballPosOk)
        return pref;
    for (uint8_t k = 0; k * 15.0f <= cfg::APPROACH_MAX_DEG; k++)
    {
        for (int8_t s = 1; s >= -1; s -= 2)
        {
            const float th = wrap180(pref + s * k * 15.0f);
            const float ux = dirX(th), uy = dirY(th);
            if (inSafeZone(W.bx - ux * cfg::CAPTURE_DIST_CM, W.by - uy * cfg::CAPTURE_DIST_CM, 1.5f) &&
                inSafeZone(W.bx - ux * cfg::STAGE_DIST_CM, W.by - uy * cfg::STAGE_DIST_CM, 8.0f))
                return th;
            if (k == 0)
                break;
        }
    }
    return pref;
}

static bool ballNear = false;
static bool sideLatched = false;

/// Zum Ball fahren und ihn so aufnehmen, dass der Roboter danach in Richtung thetaPref schaut.
static void goForBall(float thetaPref)
{
    static float theta = 0;
    static uint32_t thetaMs = 0;
    const float cand = chooseApproachHeading(thetaPref);
    if (fabsf(wrap180(cand - theta)) > 20.0f || (uint32_t)(W.nowMs - thetaMs) > 400)
    {
        theta = cand; // nicht in jedem Zyklus umentscheiden
        thetaMs = W.nowMs;
    }

    const float d = W.ballDist;
    if (ballNear)
    {
        if (d > cfg::NEAR_EXIT_CM)
            ballNear = false;
    }
    else if (d < cfg::NEAR_ENTER_CM)
    {
        ballNear = true;
    }

    setDribbler(d < cfg::DRIBBLER_ON_DIST_CM && fabsf(W.ballRel) < 70.0f);

    // ---- weit weg: Pathfinding hinter den Ball -----------------------------------
    if (!ballNear && W.posOk && W.ballPosOk)
    {
        aimHeading(theta, cfg::TURN_RATE_DPS);
        pathTo(W.bx - dirX(theta) * cfg::STAGE_DIST_CM, W.by - dirY(theta) * cfg::STAGE_DIST_CM, true);
        return;
    }

    // ---- nah (oder keine Position): Umkreisen und Aufnehmen nach IR-Winkel -----------
    // e = Winkel zwischen Anfahrrichtung und Ballrichtung. e = 0: Roboter steht genau hinter dem Ball.
    aimHeading(theta, cfg::TURN_RATE_DPS);
    const float e = wrap180(W.ballField - theta);

    // Seite zum Umkreisen. Steht der Roboter VOR dem Ball (|e| gross), ist das Vorzeichen von e
    // Zufall -> Seite festhalten und auf der Seite der Feldmitte vorbeifahren: ein versehentlich
    // angestossener Ball rollt dann nach aussen und nicht vor das eigene Tor.
    static float side = 1.0f;
    if (fabsf(e) < 120.0f)
        side = signf(e);
    else if (!sideLatched)
        side = (W.ballPosOk ? (W.bx < cfg::GOAL_X) : (e > 0.0f)) ? 1.0f : -1.0f;
    sideLatched = fabsf(e) >= 120.0f;

    const float radial = clampf((cfg::ORBIT_RADIUS_CM - d) * 4.0f, -50.0f, 50.0f); // zu nah -> nach aussen
    const float offset = fminf(fabsf(e) * cfg::ORBIT_GAIN, 90.0f + radial);
    const float dir = wrap180(W.ballField + side * offset);

    float v;
    if (fabsf(e) < cfg::CAPTURE_CONE_DEG)
        v = (d > 40.0f) ? cfg::SPEED_ORBIT : cfg::SPEED_CAPTURE;
    else
        v = (d > 60.0f) ? cfg::SPEED_ORBIT_FAR : cfg::SPEED_ORBIT;
    drive(dir, v);
}

/* ============================================================================
 *  Toranfahrt mit Schuss
 * ========================================================================== */

/// true, wenn ein Schuss in Blickrichtung zwischen den Pfosten landet.
static bool shotOnGoal(float halfWidth)
{
    const float c = dirY(W.heading);
    if (c < 0.3f)
        return false;
    const float xHit = W.px + dirX(W.heading) * (cfg::OPP_GOAL_Y - W.py) / c;
    return fabsf(xHit - cfg::GOAL_X) < halfWidth;
}

static void attack()
{
    setDribbler(true);
    const uint32_t held = W.nowMs - W.hasBallSinceMs;

    if (!W.posOk)
    {
        // ohne Position: geradeaus Richtung Gegnertor, nach kurzer Zeit schiessen
        aimHeading(0.0f, cfg::AIM_RATE_DPS);
        drive(0.0f, cfg::SPEED_ATTACK);
        if (held > cfg::BLIND_KICK_MS && fabsf(W.heading) < 12.0f)
            kick();
        return;
    }

    const float gx = cfg::GOAL_X - W.px;
    const float gy = cfg::OPP_GOAL_Y - W.py;
    aimHeading(clampf(dirOf(gx, gy), -cfg::AIM_MAX_DEG, cfg::AIM_MAX_DEG), cfg::AIM_RATE_DPS);

    float dir = dirOf(gx, gy - 15.0f);
#if !TACTIC_USE_DRIBBLER
    dir = wrap180(dir + clampf(W.ballRel * cfg::BALL_KEEP_GAIN, -30.0f, 30.0f)); // Ball rutscht seitlich weg -> nachsteuern
#endif
    drive(dir, cfg::SPEED_ATTACK);

    const bool aligned = shotOnGoal(cfg::GOAL_HALF_W - cfg::KICK_GOAL_MARGIN_CM) &&
                         fabsf(wrap180(headingSet - W.heading)) < cfg::KICK_HEADING_TOL_DEG;
    if (aligned && gy < cfg::KICK_RANGE_CM)
        kick();
    else if (held > cfg::ATTACK_TIMEOUT_MS && shotOnGoal(cfg::GOAL_HALF_W + 25.0f))
        kick(); // zu lange ohne Schuss (blockiert) -> Ball wenigstens nach vorne
}

/* ============================================================================
 *  Kein Ball in Sicht
 * ========================================================================== */
static void search()
{
    setDribbler(false);
    aimHeading(0.0f, cfg::TURN_RATE_DPS);
    if (W.posOk)
        pathTo(cfg::HOME_X, cfg::HOME_Y, false);
    else
        stopDrive();
}

/* ============================================================================
 *  Debug
 * ========================================================================== */
const char *stateName = "-";

static void debugPrint()
{
#if TACTIC_DEBUG
    static uint32_t last = 0;
    if ((uint32_t)(W.nowMs - last) < 200)
        return;
    last = W.nowMs;
    Serial.printf("[%s] pos %s %.0f/%.0f  hdg %.0f(soll %.0f)  ball %s rel %.0f dist %.0fcm feld %.0f/%.0f  has %d  line %d  cyc %uus\n",
                  stateName, W.posOk ? "ok" : "--", W.px, W.py, W.heading, headingSet,
                  W.ballSeen ? "ja" : "nein", W.ballRel, W.ballDist, W.bx, W.by,
                  W.hasBall, lineActive, (unsigned)sys.giveCycleTime_us());
#endif
}

/* ============================================================================
 *  setup / loop
 * ========================================================================== */
void setup()
{
    sys.initialize();
    sys.enableLIGHTBARRIER(cfg::USE_LIGHT_BARRIER);
    pinMode(LIGHT_BARRIER, INPUT);
}

void loop()
{
    sys.readSensors();
    worldUpdate();
    kickerUpdate();
    debugPrint();

    // ---- Spiel angehalten (RCJ-Modul / Startschalter) -----------------------------
    if (!sys.giveStart())
    {
        stateName = "STOP";
        haltAll();
        lineActive = false;
        ballNear = false;
        return;
    }

    // ---- harte Liniengrenze hat Vorrang vor allem ---------------------------------
    if (lineGuardUpdate())
    {
        stateName = "LINIE";
        lineGuardDrive();
        return;
    }

    // ---- Standardtaktik ------------------------------------------------------------
    if (W.hasBall)
    {
        stateName = "TOR";
        attack();
    }
    else if (W.ballKnown)
    {
        stateName = "BALL";
        float pref = 0.0f;
#if !TACTIC_USE_DRIBBLER
        // ohne Dribbler schon beim Aufnehmen Richtung Tor schauen: geschoben wird nur geradeaus
        if (W.ballPosOk)
            pref = clampf(dirOf(cfg::GOAL_X - W.bx, cfg::OPP_GOAL_Y - W.by), -35.0f, 35.0f);
#endif
        goForBall(pref);
    }
    else
    {
        stateName = "SUCHE";
        ballNear = false;
        search();
    }
}
