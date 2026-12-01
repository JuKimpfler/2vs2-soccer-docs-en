/*
 * ============================================================================
 *  claude_Fable_fallback_tactic  --  Standard-Fallback-Taktik
 * ============================================================================
 *  Bodensee Koalas, RoboCupJunior Soccer 2v2 Infrared.
 *  Zum Flashen nach src/ kopieren (dort darf nur EIN Sketch liegen).
 *
 *  Notfall-Taktik fuer den Fall, dass Positionsbestimmung oder Dribbler ausfallen.
 *  Sie benutzt NUR:
 *     - IR-Ring        (Ballwinkel, Balldistanz)
 *     - Kompass        (Blickrichtung, 0 = Richtung gegnerisches Tor)
 *     - Liniensensoren (LineDetector)
 *     - Kicker
 *  KEINE Position, KEIN Pathfinding, KEIN Dribbler.
 *  DERSELBE Sketch laeuft auf beiden Robotern.
 *
 *  Rollen (dynamisch, Details bei roleUpdate())
 *  ------
 *   Grundrolle = ROBO_ID-Pin (cfg::DEFENDER_ROBO_ID), SW1 tauscht sie.
 *   VERTEIDIGER faehrt nach hinten, bis hinter ihm eine Linie kommt (Strafraumlinie), bleibt
 *               darauf und faehrt an ihr entlang seitlich vor den Ball. Er kommt nur raus, wenn
 *               der Ball nah vor ihm liegt (= eigenes Drittel) -> dann ist er Angreifer.
 *   ANGREIFER   holt den Ball und schiesst (Ablauf unten). Liegt der Ball weit hinter ihm, ist
 *               der Partner naeher dran: er faehrt so schnell wie moeglich nach hinten und
 *               uebernimmt die Linie, bis der Ball wieder vor ihm liegt.
 *   Wer den Ball hat, ist immer Angreifer.
 *   ACHTUNG: ohne Position kann der Verteidiger die Strafraumlinie nicht von der Torauslinie
 *   NEBEN dem Strafraum unterscheiden. Startet/steht er seitlich neben dem Strafraum, haelt
 *   er dort die hintere Auslinie.
 *
 *  Ablauf Angreifer
 *  ------
 *   1. LINIE   Der LineDetector meldet Weiss -> alles andere wird ueberstimmt, der Roboter
 *              faehrt von der Linie weg. Danach darf er LINE_BLOCK_MS lang nicht wieder
 *              Richtung dieser Linie fahren (sonst pendelt er bei Ball im Aus auf der Linie).
 *   2. SCHUSS  Ball in der Fangzone -> geradeaus Richtung Gegnertor schieben und schiessen.
 *   3. BALL    Ball gesehen -> nach IR-Winkel hinter den Ball fahren (umkreisen), dann drauf.
 *              Der Roboter schaut dabei immer Richtung Gegnertor.
 *   4. STEHEN  Kein Ball in Sicht -> stehen bleiben (ohne Position gibt es keinen Platz,
 *              auf den er fahren koennte).
 *
 *  Start/Stopp: sys.giveStart() (RCJ-Modul, ohne Modul der Startschalter).
 *  Im Stopp: BTN1 = Linie neu einmessen (Roboter darf dabei auf keiner Linie stehen).
 *
 *  VOR DEM ERSTEN SPIEL AM ROBOTER PRUEFEN  (alles im Namespace cfg)
 *  ----------------------------------------------------------------
 *   [ ] Kompass genullt: Roboter schaut beim Einschalten zum GEGNERISCHEN Tor.
 *   [ ] IR_ANGLE_SIGN   Ball links vom Roboter -> ballRel muss POSITIV sein.
 *   [ ] IR_DIST_TO_CM   giveBallDistance() wird hier als Millimeter angenommen.
 *   [ ] LINE_ANGLE_SIGN giveLineAngle() zaehlt im Uhrzeigersinn -> -1.
 *   [ ] HAS_BALL_DIST_CM / HAS_BALL_ANGLE_DEG   Ball in der Fangzone -> hasBall.
 *   [ ] KICK_PULSE_MS
 *   [ ] DEFENDER_ROBO_ID  welcher Roboter (ROBO_ID-Pin HIGH/LOW) Verteidiger ist.
 *   [ ] OUT_DIST_CM       haengt an der IR-Distanz: am Feld pruefen, wann der Verteidiger rauskommt.
 *   [ ] TACTIC_DEBUG 1 gibt alle Werte ueber USB-Serial aus.
 *
 *  Winkel: Grad, 0 = Richtung gegnerisches Tor, positiv = gegen den Uhrzeigersinn (links).
 * ============================================================================
 */

#include <Arduino.h>
#include <systemlib.h>

#define TACTIC_DEBUG 0 // 1 = Statuszeile ueber USB-Serial (alle 200 ms)

systemlib sys;

/* ============================================================================
 *  Einstellungen
 * ========================================================================== */
namespace cfg
{
    // ---- Linie (LineDetector) ----------------------------------------------
    constexpr float LINE_ANGLE_SIGN = -1.0f;   // giveLineAngle() zaehlt im Uhrzeigersinn (Coding_Rules.md)
    constexpr float LINE_ANGLE_OFFSET_DEG = 0.0f;
    constexpr uint32_t LINE_CLEAR_MS = 180;    // so lange nach dem letzten Weiss weiter wegfahren
    constexpr uint32_t LINE_BLOCK_MS = 800;    // danach so lange nicht wieder Richtung Linie fahren
    constexpr float LINE_ESCAPE_SPEED = 50.0f; // [%]
    constexpr float LINE_DIRECT_MAX_DEG = 125.0f; // nach einer Linie: Ball innerhalb dieses Winkels -> direkt anfahren

    // ---- Ball (IR-Ring) ----------------------------------------------------
    constexpr float IR_ANGLE_SIGN = 1.0f;       // +1: IR-Winkel positiv = links, -1 = gespiegelt
    constexpr float IR_ANGLE_OFFSET_DEG = 0.0f; // IR-Winkel, wenn der Ball genau vorne liegt
    constexpr float IR_RAW_MIN = 25.0f;         // Rohdistanz darunter = kein Ball (wie systemlib::readIR)
    constexpr float IR_DIST_TO_CM = 0.1f;       // giveBallDistance() [mm] -> cm
    constexpr uint32_t BALL_MEMORY_MS = 400;    // so lange gilt der Ball nach dem letzten Sehen als bekannt

    constexpr float HAS_BALL_ANGLE_DEG = 14.0f; // Ball in der Fangzone: |Winkel| kleiner ...
    constexpr float HAS_BALL_DIST_CM = 13.5f;   // ... und Abstand Robotermitte -> Ball kleiner
    constexpr uint32_t HAS_BALL_ON_MS = 30;
    constexpr uint32_t HAS_BALL_OFF_MS = 150;

    // ---- Kicker ------------------------------------------------------------
    constexpr uint32_t KICK_PULSE_MS = 30;       // Einschaltdauer der Spule
    constexpr uint32_t KICK_COOLDOWN_MS = 1200;  // Nachladen
    constexpr uint32_t KICK_DELAY_MS = 150;      // Ball so lange in der Fangzone, dann schiessen
    constexpr float KICK_HEADING_TOL_DEG = 12.0f; // nur schiessen, wenn der Roboter Richtung Gegnertor schaut

    // ---- Fahren ------------------------------------------------------------
    constexpr float TURN_RATE_DPS = 360.0f;  // Drehrate des Soll-Winkels
    constexpr float ORBIT_RADIUS_CM = 24.0f; // Abstand beim Umkreisen
    constexpr float ORBIT_GAIN = 2.5f;       // Versatzwinkel je Grad Fehler
    constexpr float CAPTURE_CONE_DEG = 25.0f; // Ball so genau vor dem Roboter -> drauf fahren
    constexpr float SPEED_FAR = 60.0f;       // Ball weiter weg als FAR_CM
    constexpr float SPEED_ORBIT = 45.0f;
    constexpr float SPEED_CAPTURE = 40.0f;   // letztes Stueck auf den Ball
    constexpr float FAR_CM = 60.0f;
    constexpr float SPEED_ATTACK = 50.0f;    // mit Ball Richtung Tor
    constexpr float BALL_KEEP_GAIN = 1.2f;   // dem Ball seitlich nachsteuern (er wird nur geschoben)

    constexpr uint8_t CONFIG_BUTTON = 0; // SwitchBoard BTN1 (Index 0): im Stopp Linie neu einmessen

    // ---- Rollen ------------------------------------------------------------
    constexpr int DEFENDER_ROBO_ID = LOW;   // Roboter mit diesem Pegel am ROBO_ID-Pin ist Verteidiger
    constexpr uint8_t ROLE_SWAP_SWITCH = 0; // SwitchBoard SW1 (Index 0) tauscht die Grundrolle

    // Verteidiger kommt raus (wird Angreifer): er steht an der Linie und der Ball ist naeher als ...
    constexpr float OUT_DIST_CM = 45.0f;    // ... das (Linie + 45 cm = etwa das eigene Drittel)
    constexpr float OUT_ANGLE_DEG = 100.0f; // ... und liegt nicht hinter ihm
    constexpr float OUT_EXIT_CM = 75.0f;    // Ball wieder weiter weg -> zurueck an die Linie
    constexpr uint32_t OUT_LOST_MS = 500;   // Ball so lange nicht gesehen -> zurueck
    constexpr uint32_t OUT_MAX_MS = 5000;   // spaetestens dann zurueck (wenn er den Ball nicht hat)

    // Angreifer geht nach hinten (wird Verteidiger): der Ball liegt weit HINTER ihm -> der Partner
    // ist naeher dran und kommt raus.
    constexpr float COVER_DIST_CM = 60.0f;   // Ball weiter weg als das ...
    constexpr float COVER_ANGLE_DEG = 110.0f; // ... und weiter hinten als dieser Winkel ...
    constexpr uint32_t COVER_WAIT_MS = 300;  // ... fuer diese Zeit
    constexpr float COVER_END_DEG = 80.0f;   // Ball wieder vor ihm (kleinerer Winkel) ...
    constexpr uint32_t COVER_END_MS = 400;   // ... fuer diese Zeit -> wieder Angreifer
    constexpr uint32_t COVER_MAX_MS = 6000;  // spaetestens dann wieder Angreifer

    // ---- Verteidiger an der Strafraumlinie -----------------------------------
    // Nach hinten, bis die Linie kommt. NICHT schneller: der Roboter weiss nicht, wie weit es ist, und
    // muss auf den ersten Zentimetern nach der Linie stehen (hinter der Auslinie sind es 12 cm bis zur Wand).
    constexpr float DEF_RETREAT_SPEED = 40.0f;
    constexpr float DEF_REAR_DEG = 55.0f;      // Linie zaehlt als "hinter mir" bis zu diesem Winkel von hinten
    constexpr float DEF_DEPTH = 0.25f;         // Soll-Tiefe der Linie unter dem Sensorring (0 = Rand, 0.5 = Mitte)
    constexpr float DEF_DEPTH_KP = 150.0f;     // [% je Tiefe]
    constexpr float DEF_RADIAL_MAX = 30.0f;    // max. Speed quer zur Linie
    constexpr float DEF_BALL_KP = 2.5f;        // [% je Grad] seitlich vor den Ball
    constexpr float DEF_BALL_DEADBAND_DEG = 3.0f;
    constexpr float DEF_SPEED = 80.0f;         // max. Speed entlang der Linie
    constexpr uint32_t DEF_AT_LINE_MS = 500;   // so lange nach dem letzten Halten gilt "steht an der Linie"
    constexpr float DEF_PASS_DIST_CM = 55.0f;  // beim Zurueckfahren: Ball naeher als das -> seitlich vorbei
    constexpr float DEF_PASS_CLEAR_CM = 26.0f; // ... mit so viel Abstand Robotermitte -> Ball
    // Ende der Linie (Strafraumecke, Seitenlinie quer davor): in diese Richtung nicht weiter
    constexpr uint32_t DEF_END_BLOCK_MS = 1500; // so lange gesperrt
    constexpr float DEF_END_SPEED = 30.0f;      // damit zurueck auf die Linie
    constexpr float DEF_DEEP = 0.4f;            // Linientiefe ab der die Robotermitte fast auf der Linie ist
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
 *  Weltmodell
 * ========================================================================== */
struct World
{
    uint32_t nowMs = 0;
    float dt = 0.001f; // Zykluszeit [s]
    float heading = 0; // [Grad]

    bool ballSeen = false;  // in diesem Zyklus gesehen
    bool ballKnown = false; // innerhalb BALL_MEMORY_MS gesehen
    float ballRel = 0;      // Ballwinkel relativ zum Roboter
    float ballField = 0;    // Ballrichtung im Feld
    float ballDist = 999;   // Robotermitte -> Ball [cm]
    uint32_t ballSeenMs = 0;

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

    const float h = sys.giveOrbitDir();
    if (isfinite(h))
        W.heading = h;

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

    // ---- Ball in der Fangzone? (entprellt) ------------------------------------
    const bool raw = W.ballSeen && fabsf(W.ballRel) < cfg::HAS_BALL_ANGLE_DEG && W.ballDist < cfg::HAS_BALL_DIST_CM;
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
 *  Kicker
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

static bool kick()
{
    if (kickActive || (kickStartMs != 0 && (uint32_t)(millis() - kickStartMs) < cfg::KICK_COOLDOWN_MS))
        return false;
    kickStartMs = millis() | 1u;
    kickActive = true;
    digitalWrite(KICKER_PORT, HIGH);
    return true;
}

/* ============================================================================
 *  Fahren
 * ========================================================================== */
static float headingSet = 0; // Soll-Winkel [Grad], wird mit begrenzter Rate nachgefuehrt

static bool lineActive = false;
static float lineToDir = 0;     // Richtung zur Linie (Feld)
static uint32_t lineSeenMs = 0; // letztes Weiss
static bool lineBlock = false;  // nach dem Wegfahren: nicht wieder Richtung Linie
static bool lineNow = false;    // in diesem Zyklus Weiss gesehen
static bool lineFlipped = false; // Linie wird von der anderen Seite gesehen (Robotermitte ist drueber)

/// Soll-Winkel mit begrenzter Drehrate auf target nachfuehren.
static void aimHeading(float target, float rateDps)
{
    const float err = wrap180(target - headingSet);
    const float step = rateDps * W.dt;
    headingSet = wrap180(headingSet + clampf(err, -step, step));
}

/// Mit Feld-Geschwindigkeit (vx, vy) [%] fahren. block: kurz nach einer Linie den Anteil Richtung Linie entfernen.
static void driveVec(float vx, float vy, bool block = true)
{
    if (block && lineBlock && !lineActive)
    {
        const float lx = dirX(lineToDir), ly = dirY(lineToDir);
        const float toLine = vx * lx + vy * ly;
        if (toLine > 0.0f)
        {
            vx -= toLine * lx;
            vy -= toLine * ly;
        }
    }
    const float v = clampf(sqrtf(vx * vx + vy * vy), 0.0f, 100.0f);
    static float lastDir = 0;
    if (v > 0.5f)
        lastDir = dirOf(vx, vy);
    sys.setHeading(headingSet * DEG_TO_RAD);
    sys.setOmniWheelDir(lastDir, (uint8_t)(v + 0.5f), sys.giveHeadingController() * 100.0f);
}

/// In Feldrichtung dirDeg fahren.
static void drive(float dirDeg, float speed, bool block = true)
{
    driveVec(dirX(dirDeg) * speed, dirY(dirDeg) * speed, block);
}

/// Alles aus (Spiel angehalten).
static void haltAll()
{
    headingSet = W.heading;
    sys.setHeading(headingSet * DEG_TO_RAD);
    sys.setMotorData((uint8_t)MotorVL_ID, (int8_t)0, false, true);
    sys.setMotorData((uint8_t)MotorVR_ID, (int8_t)0, false, true);
    sys.setMotorData((uint8_t)MotorHL_ID, (int8_t)0, false, true);
    sys.setMotorData((uint8_t)MotorHR_ID, (int8_t)0, false, true);
    sys.setMotorData((uint8_t)MotorDR_ID, (int8_t)0, false, true); // Dribbler bleibt aus
}

/* ============================================================================
 *  1. Linie
 *  Beim ersten Weiss wird die Richtung ZUR Linie (im Feld) gemerkt. Solange Weiss gesehen
 *  wird (+ LINE_CLEAR_MS), faehrt der Roboter in die Gegenrichtung. Kippt die gemessene
 *  Richtung um mehr als 120 Grad, ist die Robotermitte ueber die Linie -> die gemerkte
 *  Richtung bleibt, der Roboter faehrt weiter zurueck ins Feld.
 * ========================================================================== */
static bool lineUpdate()
{
    lineNow = sys.giveLinePresent();
    if (lineNow)
    {
        lineSeenMs = W.nowMs;
        const float measured = wrap180(cfg::LINE_ANGLE_SIGN * (float)sys.giveLineAngle() + cfg::LINE_ANGLE_OFFSET_DEG + W.heading);
        if (!lineActive)
        {
            lineActive = true;
            lineBlock = true;
            lineFlipped = false;
            lineToDir = measured;
        }
        else
        {
            // Bis 120 Grad Abweichung ist es eine andere Linie (Ecke) -> Richtung nachfuehren.
            const float diff = wrap180(measured - lineToDir);
            lineFlipped = fabsf(diff) >= 120.0f;
            if (!lineFlipped)
                lineToDir = wrap180(lineToDir + 0.2f * diff);
        }
    }
    else if (lineActive && (uint32_t)(W.nowMs - lineSeenMs) > cfg::LINE_CLEAR_MS)
    {
        lineActive = false;
    }
    if (lineBlock && !lineActive && (uint32_t)(W.nowMs - lineSeenMs) > cfg::LINE_CLEAR_MS + cfg::LINE_BLOCK_MS)
        lineBlock = false;
    return lineActive;
}

/* ============================================================================
 *  2. Schuss: Ball in der Fangzone -> Richtung Gegnertor schieben und schiessen
 * ========================================================================== */
static void attack()
{
    aimHeading(0.0f, cfg::TURN_RATE_DPS);
    // Ball rutscht seitlich weg -> nachsteuern
    drive(clampf(W.ballRel * cfg::BALL_KEEP_GAIN, -30.0f, 30.0f), cfg::SPEED_ATTACK);
    if ((uint32_t)(W.nowMs - W.hasBallSinceMs) >= cfg::KICK_DELAY_MS && fabsf(W.heading) < cfg::KICK_HEADING_TOL_DEG)
        kick();
}

/* ============================================================================
 *  3. Ballanfahrt nach IR-Winkel
 *  Der Roboter schaut Richtung Gegnertor (0 Grad). e = Ballrichtung im Feld:
 *  e = 0 -> Roboter steht genau hinter dem Ball -> drauf fahren.
 *  Sonst seitlich um den Ball herum, bis er wieder vor dem Roboter liegt.
 * ========================================================================== */
static void goForBall()
{
    aimHeading(0.0f, cfg::TURN_RATE_DPS);
    const float e = W.ballField;
    const float d = W.ballDist;

    // Gerade von einer Linie zurueckgekommen und der Ball liegt nicht hinter dem Roboter: hinter dem
    // Ball ist kein Platz zum Umkreisen (Ball liegt knapp vor der Linie). Direkt auf den Ball fahren
    // und ihn von der Linie wegschieben, statt immer wieder in die Linie zu fahren.
    if (lineBlock && fabsf(e) < cfg::LINE_DIRECT_MAX_DEG)
    {
        drive(W.ballField, cfg::SPEED_ORBIT);
        return;
    }

    // Seite zum Umkreisen. Steht der Roboter VOR dem Ball (|e| gross), springt das Vorzeichen
    // von e bei 180 Grad -> die einmal gewaehlte Seite festhalten.
    static float side = 1.0f;
    static bool latched = false;
    if (fabsf(e) < 120.0f || !latched)
        side = signf(e);
    latched = fabsf(e) >= 120.0f;

    const float radial = clampf((cfg::ORBIT_RADIUS_CM - d) * 4.0f, -50.0f, 50.0f); // zu nah -> nach aussen
    const float offset = fminf(fabsf(e) * cfg::ORBIT_GAIN, 90.0f + radial);
    const float dir = wrap180(W.ballField + side * offset);

    float v;
    if (d > cfg::FAR_CM)
        v = cfg::SPEED_FAR;
    else if (fabsf(e) < cfg::CAPTURE_CONE_DEG)
        v = cfg::SPEED_CAPTURE;
    else
        v = cfg::SPEED_ORBIT;
    drive(dir, v);
}

const char *stateName = "-";

/* ============================================================================
 *  4. Verteidiger: an der Linie vor dem eigenen Strafraum, zwischen Ball und Tor
 *  Ohne Position findet er die Linie nur ueber die Liniensensoren: nach hinten fahren,
 *  bis HINTER dem Roboter eine Linie kommt, dann mit dem hinteren Teil des Sensorrings
 *  auf der Linie bleiben und an ihr entlang seitlich vor den Ball fahren.
 *  Eine Linie, die nicht hinter ihm liegt (Seitenlinie, Strafraumecke), ist eine normale
 *  Linie: wegfahren.
 * ========================================================================== */
static uint32_t defHoldMs = 0; // zuletzt an der Linie gehalten
static float defLastLat = 0.0f; // letzte Seitwaertsfahrt an der Linie (positiv = links)
static float defEndSide = 0.0f; // Ende der Linie auf dieser Seite (+1 links, -1 rechts, 0 = keins)
static uint32_t defEndMs = 0;
static bool defLastDeep = false; // zuletzt tiefer als die Soll-Tiefe auf der Linie

static bool defAtLine() { return defHoldMs != 0 && (uint32_t)(W.nowMs - defHoldMs) <= cfg::DEF_AT_LINE_MS; }

static void defMarkEnd(float side)
{
    defEndSide = side;
    defEndMs = W.nowMs;
}

static void defenderRun()
{
    aimHeading(0.0f, cfg::TURN_RATE_DPS);
    if (defEndSide != 0.0f && (uint32_t)(W.nowMs - defEndMs) > cfg::DEF_END_BLOCK_MS)
        defEndSide = 0.0f;

    const float depth = lineNow ? sys.giveLineDepth() : 0.0f;

    // Robotermitte auf oder ueber der gehaltenen Linie: dann sehen nur noch Sensoren links und
    // rechts Weiss, der Linienwinkel ist unbrauchbar -> nach vorne (weg vom eigenen Tor) zurueck.
    if (lineActive && defAtLine() && lineNow && (lineFlipped || depth >= cfg::DEF_DEEP))
    {
        stateName = "V-TIEF";
        defHoldMs = W.nowMs | 1u;
        defLastDeep = true;
        driveVec(0.0f, cfg::DEF_RADIAL_MAX, false);
        return;
    }

    if (lineActive && fabsf(wrap180(lineToDir - 180.0f)) > cfg::DEF_REAR_DEG)
    {
        if (defAtLine())
        {
            // Beim Entlangfahren an eine Linie quer dazu gekommen (z. B. Seitenlinie des Strafraums
            // bei einem Verteidiger an der Torauslinie): nicht drueber, diese Seite sperren und
            // seitlich zurueck.
            stateName = "V-ENDE";
            const float side = signf(-dirX(lineToDir)); // Linie links (+) oder rechts (-)
            defMarkEnd(side);
            driveVec(dirX(90.0f) * -side * cfg::DEF_END_SPEED, 0.0f, false);
            return;
        }
        stateName = "V-LINIE";
        drive(wrap180(lineToDir + 180.0f), cfg::LINE_ESCAPE_SPEED, false);
        return;
    }

    if (!lineActive && defAtLine())
    {
        stateName = "V-ENDE";
        if (defLastDeep)
        {
            // zu weit nach hinten ueber die Linie gerutscht: nach vorne, bis sie wieder da ist
            driveVec(0.0f, cfg::DEF_END_SPEED, false);
            return;
        }
        // Linie beim Entlangfahren verloren (Ecke des Strafraums: dort knickt die Linie nach hinten ab):
        // diese Seite sperren, zurueck und leicht nach hinten, bis die Linie wieder da ist.
        if (defLastLat != 0.0f && defEndSide != signf(defLastLat))
            defMarkEnd(signf(defLastLat));
        const float back = (defEndSide != 0.0f) ? -defEndSide : 0.0f;
        driveVec(dirX(90.0f) * back * cfg::DEF_END_SPEED, dirY(180.0f) * 0.5f * cfg::DEF_END_SPEED, false);
        return;
    }

    if (lineActive)
    {
        stateName = "V-HALT";
        defHoldMs = W.nowMs | 1u;
        defLastDeep = lineNow && depth > cfg::DEF_DEPTH + 0.1f;
        // quer zur Linie (Feldrichtung 180 = nach hinten): Soll-Tiefe halten (positiv = Richtung Linie)
        float radial;
        if (!lineNow)
            radial = cfg::DEF_RADIAL_MAX * 0.5f; // Linie gerade verloren: wieder ran
        else
            radial = clampf((cfg::DEF_DEPTH - depth) * cfg::DEF_DEPTH_KP, -cfg::DEF_RADIAL_MAX, cfg::DEF_RADIAL_MAX);
        // entlang der Linie: seitlich vor den Ball (positiv = nach links)
        float lat = 0.0f;
        if (W.ballKnown && fabsf(W.ballField) > cfg::DEF_BALL_DEADBAND_DEG)
            lat = clampf(clampf(W.ballField, -90.0f, 90.0f) * cfg::DEF_BALL_KP, -cfg::DEF_SPEED, cfg::DEF_SPEED);
        if (defEndSide != 0.0f && signf(lat) == defEndSide)
            lat = 0.0f; // dort ist die Linie zu Ende
        defLastLat = (fabsf(lat) > 5.0f) ? lat : 0.0f;
        // Die gehaltene Linie liegt immer quer hinter dem Roboter (er schaut nach vorne): radial = nach hinten.
        driveVec(dirX(90.0f) * lat, -radial, false);
        return;
    }

    // keine Linie: so schnell wie moeglich nach hinten. Liegt der Ball im Weg, seitlich vorbei
    // (sonst schiebt er ihn Richtung eigenes Tor).
    stateName = "V-ZURUECK";
    float dir = 180.0f;
    if (W.ballKnown && W.ballDist < cfg::DEF_PASS_DIST_CM)
    {
        const float off = wrap180(dir - W.ballField);
        const float need = asinf(clampf(cfg::DEF_PASS_CLEAR_CM / fmaxf(W.ballDist, cfg::DEF_PASS_CLEAR_CM), 0.0f, 1.0f)) * RAD_TO_DEG + 10.0f;
        if (fabsf(off) < need)
            dir = wrap180(W.ballField + signf(off) * need);
    }
    drive(dir, cfg::DEF_RETREAT_SPEED, false);
}

/* ============================================================================
 *  Rollen (dynamisch)
 *  Grundrolle = ROBO_ID-Pin, SW1 tauscht sie. Die Roboter sprechen nicht miteinander
 *  (commlib fehlt noch), jeder entscheidet deshalb nur aus dem, was er selbst sieht:
 *    VERTEIDIGER -> Angreifer: er steht an der Linie und der Ball liegt nah vor ihm
 *                              (= Ball im eigenen Drittel, er ist dran), oder er hat den Ball.
 *                   zurueck:   Ball gespielt / weit weg / verloren.
 *    ANGREIFER -> Verteidiger: der Ball liegt weit HINTER ihm (= der Partner ist naeher dran
 *                              und kommt raus) -> so schnell wie moeglich nach hinten.
 *                   zurueck:   Ball liegt wieder vor ihm.
 * ========================================================================== */
enum Role : uint8_t { ROLE_ATTACKER = 0, ROLE_DEFENDER };
static Role nominalRole = ROLE_ATTACKER;
static Role role = ROLE_ATTACKER;
static uint32_t roleSinceMs = 0;

static void setRole(Role r)
{
    if (r == role)
        return;
    role = r;
    roleSinceMs = W.nowMs;
    defHoldMs = 0;
    defEndSide = 0.0f;
    defLastLat = 0.0f;
    defLastDeep = false;
}

static void roleUpdate()
{
    const uint32_t since = W.nowMs - roleSinceMs;
    const bool lost = !W.ballKnown && (uint32_t)(W.nowMs - W.ballSeenMs) > cfg::OUT_LOST_MS;
    static uint32_t coverCandMs = 0, frontCandMs = 0;

    if (W.hasBall)
    {
        setRole(ROLE_ATTACKER); // wer den Ball hat, greift an
        coverCandMs = W.nowMs;
        return;
    }

    if (role == ROLE_DEFENDER)
    {
        if (!(W.ballKnown && fabsf(W.ballField) < cfg::COVER_END_DEG))
            frontCandMs = W.nowMs;
        if (defAtLine() && W.ballKnown && W.ballDist < cfg::OUT_DIST_CM && fabsf(W.ballField) < cfg::OUT_ANGLE_DEG)
            setRole(ROLE_ATTACKER); // rauskommen
        else if (nominalRole == ROLE_ATTACKER &&
                 ((uint32_t)(W.nowMs - frontCandMs) > cfg::COVER_END_MS || since > cfg::COVER_MAX_MS))
            setRole(ROLE_ATTACKER); // Ball ist wieder vorne
        coverCandMs = W.nowMs;
        return;
    }

    // ---- Angreifer ----
    if (nominalRole == ROLE_DEFENDER)
    {
        if (lost || W.ballDist > cfg::OUT_EXIT_CM || since > cfg::OUT_MAX_MS)
            setRole(ROLE_DEFENDER); // zurueck an die Linie
        return;
    }
    if (!(W.ballKnown && W.ballDist > cfg::COVER_DIST_CM && fabsf(W.ballField) > cfg::COVER_ANGLE_DEG))
        coverCandMs = W.nowMs;
    if ((uint32_t)(W.nowMs - coverCandMs) > cfg::COVER_WAIT_MS)
    {
        frontCandMs = W.nowMs;
        setRole(ROLE_DEFENDER); // Partner ist naeher am Ball -> nach hinten
    }
}

/* ============================================================================
 *  Debug
 * ========================================================================== */

static void debugPrint()
{
#if TACTIC_DEBUG
    static uint32_t last = 0;
    if ((uint32_t)(W.nowMs - last) < 200)
        return;
    last = W.nowMs;
    Serial.printf("[%s>%s %s] hdg %.0f(soll %.0f)  ball %s rel %.0f dist %.0fcm  has %d  line %d/%d (%d Grad)  cyc %uus\n",
                  nominalRole == ROLE_DEFENDER ? "VT" : "AN", role == ROLE_DEFENDER ? "VT" : "AN", stateName, W.heading, headingSet, W.ballSeen ? "ja" : "nein", W.ballRel, W.ballDist,
                  W.hasBall, lineActive, lineBlock, (int)sys.giveLineAngle(), (unsigned)sys.giveCycleTime_us());
#endif
}

/* ============================================================================
 *  setup / loop
 * ========================================================================== */
static int roboIdLevel = HIGH;

void setup()
{
    sys.initialize();
    roboIdLevel = digitalRead(ROBO_ID); // initialize() hat den Pin als Eingang gesetzt
}

void loop()
{
    sys.readSensors();
    worldUpdate();
    kickerUpdate();
    debugPrint();

    // ---- Grundrolle: ROBO_ID-Pin, SW1 tauscht ---------------------------------------
    nominalRole = ((roboIdLevel == cfg::DEFENDER_ROBO_ID) != sys.giveExpSwitch(cfg::ROLE_SWAP_SWITCH))
                      ? ROLE_DEFENDER : ROLE_ATTACKER;

    // ---- Spiel angehalten (RCJ-Modul / Startschalter) -----------------------------
    if (!sys.giveStart())
    {
        stateName = "STOP";
        haltAll();
        lineActive = false;
        lineBlock = false;
        role = nominalRole; // jeder (Neu-)Start beginnt mit der Grundrolle
        roleSinceMs = W.nowMs;
        defHoldMs = 0;
        uint8_t btn[5];
        sys.giveButtonStates(btn);
        if (btn[cfg::CONFIG_BUTTON] == fancy_CLICKED)
            sys.resetLineCalibration(); // Boden neu messen
        return;
    }

    const bool onLine = lineUpdate();
    roleUpdate();

    if (role == ROLE_DEFENDER)
    {
        defenderRun(); // behandelt die Linie selbst (er steht absichtlich drauf)
    }
    else if (onLine)
    {
        stateName = "LINIE";
        aimHeading(0.0f, cfg::TURN_RATE_DPS);
        drive(wrap180(lineToDir + 180.0f), cfg::LINE_ESCAPE_SPEED);
    }
    else if (W.hasBall)
    {
        stateName = "SCHUSS";
        attack();
    }
    else if (W.ballKnown)
    {
        stateName = "BALL";
        goForBall();
    }
    else
    {
        stateName = "STEHEN";
        aimHeading(0.0f, cfg::TURN_RATE_DPS);
        drive(0.0f, 0.0f);
    }
}
