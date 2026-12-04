// Kinematische 2D-Simulation fuer die claudeTactic-Sketche (PC, MSVC).
// Feld-Konvention wie systemlib: Winkel 0 = +Y, positiv = links (CCW), +X = -90.
#include "systemlib.h"
#include <string>
#include <vector>

void setup();
void loop();
extern systemlib sys;
SerialMock Serial;

static const double DT = 0.001;
static const double VMAX = 150.0;    // cm/s bei 100 %
static const double WMAX = 600.0;    // Grad/s bei omega = 100 %
static const double RR = 11.0, BR = 2.1;
static const double KICK_V = 220.0;

// ------------------------------------------------------------------ Zeit / Pins
static double simT = 0.0;
uint32_t millis() { return (uint32_t)(simT * 1000.0 + 0.5) + 1000; }
uint32_t micros() { return (uint32_t)(simT * 1e6 + 0.5) + 1000000; }
static int pinState[64] = {0};
static int roboIdPin = 1;
void digitalWrite(int pin, int v) { pinState[pin & 63] = v; }
int digitalRead(int pin) { return pin == ROBO_ID ? roboIdPin : pinState[pin & 63]; }
int analogRead(int) { return 1023; }

// ------------------------------------------------------------------ Zufall
static uint32_t rngS = 12345;
static double rnd() { rngS = rngS * 1664525u + 1013904223u; return ((rngS >> 8) & 0xFFFFFF) / 16777216.0; }
static double rndRange(double a, double b) { return a + (b - a) * rnd(); }
static double gauss() { double s = 0; for (int i = 0; i < 6; i++) s += rnd(); return (s - 3.0) * 1.41; }

static double wrap(double a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }
static double dX(double deg) { return -sin(deg * M_PI / 180.0); }
static double dY(double deg) { return cos(deg * M_PI / 180.0); }
static double dirOfD(double dx, double dy) { return atan2(-dx, dy) * 180.0 / M_PI; }

// ------------------------------------------------------------------ Welt
struct Opp { double x, y; int mode; }; // mode 0 = steht, 1 = Torwart (folgt Ball-x auf y), 2 = jagt den Ball
struct SimWorld
{
    double rx = 91, ry = 60, rh = 0, rvx = 0, rvy = 0, rw = 0;
    double bx = 91, by = 121, bvx = 0, bvy = 0;
    bool held = false;
    double noHoldUntil = 0;
    std::vector<Opp> opp;
    bool posValid = true;
    bool irFlip = false;
    // Statistik
    int goalsFor = 0, goalsAgainst = 0, kicks = 0;
    double wallTouch = 0, inPenalty = 0, overLine = 0, lineSensorT = 0;
    bool kickPrev = false;
    int event = 0; // 1 = Tor fuer uns, 2 = Gegentor
    double posBiasPhase = 0;
    double lastContact = -10, selfViol = 0;
} G;

static bool nearSeg(double px, double py, double x0, double y0, double x1, double y1, double tol)
{
    double vx = x1 - x0, vy = y1 - y0, wx = px - x0, wy = py - y0;
    double L2 = vx * vx + vy * vy;
    double t = L2 > 0 ? (wx * vx + wy * vy) / L2 : 0;
    t = t < 0 ? 0 : (t > 1 ? 1 : t);
    double ex = px - (x0 + t * vx), ey = py - (y0 + t * vy);
    return ex * ex + ey * ey <= tol * tol;
}
static bool onWhite(double x, double y)
{
    const double t = 1.0;
    if (nearSeg(x, y, 12, 12, 170, 12, t) || nearSeg(x, y, 12, 231, 170, 231, t) ||
        nearSeg(x, y, 12, 12, 12, 231, t) || nearSeg(x, y, 170, 12, 170, 231, t))
        return true;
    if (nearSeg(x, y, 51, 12, 51, 37, t) || nearSeg(x, y, 131, 12, 131, 37, t) || nearSeg(x, y, 51, 37, 131, 37, t))
        return true;
    if (nearSeg(x, y, 51, 231, 51, 206, t) || nearSeg(x, y, 131, 231, 131, 206, t) || nearSeg(x, y, 51, 206, 131, 206, t))
        return true;
    return false;
}

static void collideBallCircle(double cx, double cy, double cvx, double cvy, double minD, double rest)
{
    double dx = G.bx - cx, dy = G.by - cy;
    double d = sqrt(dx * dx + dy * dy);
    if (d >= minD || d < 1e-6)
        return;
    double nx = dx / d, ny = dy / d;
    G.bx = cx + nx * minD;
    G.by = cy + ny * minD;
    double rel = (G.bvx - cvx) * nx + (G.bvy - cvy) * ny;
    if (rel < 0)
    {
        G.bvx -= (1.0 + rest) * rel * nx;
        G.bvy -= (1.0 + rest) * rel * ny;
    }
}

static void stepWorld()
{
    // ---- Roboter: Radbefehle -> Koerpergeschwindigkeit ------------------------
    auto wv = [](const MotorData &m) { return (m.Enable && !m.Break) ? (m.Dir ? m.Speed : -m.Speed) : 0.0f; };
    const double w[4] = {wv(sys.MoDataVL), wv(sys.MoDataVR), wv(sys.MoDataHL), wv(sys.MoDataHR)};
    const double wa[4] = {45, 315, 135, 225};
    double vf = 0, vl = 0, om = 0;
    for (int i = 0; i < 4; i++)
    {
        vf += w[i] * sin(wa[i] * M_PI / 180) / 2.0;
        vl += w[i] * cos(wa[i] * M_PI / 180) / 2.0;
        om += w[i] / 4.0;
    }
    const double fx = dX(G.rh), fy = dY(G.rh), lx = dX(G.rh + 90), ly = dY(G.rh + 90);
    const double tvx = (vf * fx + vl * lx) * VMAX / 100.0;
    const double tvy = (vf * fy + vl * ly) * VMAX / 100.0;
    const double a = DT / 0.08;
    G.rvx += (tvx - G.rvx) * a;
    G.rvy += (tvy - G.rvy) * a;
    G.rw += (om * WMAX / 100.0 - G.rw) * (DT / 0.05);
    G.rx += G.rvx * DT;
    G.ry += G.rvy * DT;
    G.rh = wrap(G.rh + G.rw * DT);

    // Gegner bewegen
    for (auto &o : G.opp)
    {
        if (o.mode == 1)
        {
            double tx = G.bx < 65 ? 65 : (G.bx > 117 ? 117 : G.bx);
            double s = 60.0 * DT;
            o.x += (tx > o.x + s) ? s : ((tx < o.x - s) ? -s : (tx - o.x));
        }
        else if (o.mode == 2)
        {
            double dx = G.bx - o.x, dy = (G.by + 14) - o.y, d = sqrt(dx * dx + dy * dy);
            if (d > 1) { o.x += dx / d * 50.0 * DT; o.y += dy / d * 50.0 * DT; }
        }
        // Roboter-Roboter: unser Roboter wird hinausgeschoben
        double dx = G.rx - o.x, dy = G.ry - o.y, d = sqrt(dx * dx + dy * dy);
        if (d < 2 * RR && d > 1e-6) { G.rx = o.x + dx / d * 2 * RR; G.ry = o.y + dy / d * 2 * RR; G.lastContact = simT; }
    }
    // Waende fuer den Roboter
    if (G.rx < RR) G.rx = RR;
    if (G.rx > 182 - RR) G.rx = 182 - RR;
    if (G.ry < RR) G.ry = RR;
    if (G.ry > 243 - RR) G.ry = 243 - RR;

    // ---- Ball ------------------------------------------------------------------
    const bool dribOn = sys.MoDataDR.Enable && sys.MoDataDR.Speed > 1.0f;
    const double brel = wrap(dirOfD(G.bx - G.rx, G.by - G.ry) - G.rh);
    const double bd = sqrt((G.bx - G.rx) * (G.bx - G.rx) + (G.by - G.ry) * (G.by - G.ry));
    const bool inNotch = fabs(brel) < 13.0 && bd < 12.8;
    const bool kickNow = pinState[KICKER_PORT] != 0;
    if (kickNow && !G.kickPrev)
    {
        G.kicks++;
        if (fabs(brel) < 16.0 && bd < 14.0)
        {
            G.bvx = G.rvx + fx * KICK_V;
            G.bvy = G.rvy + fy * KICK_V;
            G.held = false;
            G.noHoldUntil = simT + 0.3;
            G.bx = G.rx + fx * (RR + BR + 0.5);
            G.by = G.ry + fy * (RR + BR + 0.5);
        }
    }
    G.kickPrev = kickNow;

    G.held = dribOn && inNotch && simT > G.noHoldUntil && fabs(G.rw) < 450.0;
    if (G.held)
    {
        G.bx = G.rx + fx * (RR - 1.5 + BR);
        G.by = G.ry + fy * (RR - 1.5 + BR);
        G.bvx = G.rvx;
        G.bvy = G.rvy;
    }
    else
    {
        double sp = sqrt(G.bvx * G.bvx + G.bvy * G.bvy);
        if (sp > 1e-6)
        {
            double dec = 60.0 * DT;
            double ns = sp > dec ? sp - dec : 0;
            G.bvx *= ns / sp;
            G.bvy *= ns / sp;
        }
        // Keile am Rand schieben den Ball zurueck (nicht hinter den Toren)
        if (G.bx < 10) G.bvx += 80 * DT;
        if (G.bx > 172) G.bvx -= 80 * DT;
        const bool goalX = fabs(G.bx - 91) < 30;
        if (!goalX && G.by < 10) G.bvy += 80 * DT;
        if (!goalX && G.by > 233) G.bvy -= 80 * DT;
        G.bx += G.bvx * DT;
        G.by += G.bvy * DT;
        // Roboter (Kerbe vorne: Ball darf 1,5 cm hinein)
        collideBallCircle(G.rx, G.ry, G.rvx, G.rvy, (fabs(brel) < 13.0) ? RR - 1.5 + BR : RR + BR, 0.1);
        for (auto &o : G.opp)
            collideBallCircle(o.x, o.y, 0, 0, RR + BR, 0.3);
        // Waende
        if (G.bx < BR) { G.bx = BR; G.bvx = fabs(G.bvx) * 0.5; }
        if (G.bx > 182 - BR) { G.bx = 182 - BR; G.bvx = -fabs(G.bvx) * 0.5; }
        if (G.by < BR) { G.by = BR; G.bvy = fabs(G.bvy) * 0.5; }
        if (G.by > 243 - BR) { G.by = 243 - BR; G.bvy = -fabs(G.bvy) * 0.5; }
    }
    // Tore: Rueckwand 7,4 cm hinter der Torlinie
    if (fabs(G.bx - 91) < 30 - BR)
    {
        if (G.by > 231 + 2.5) G.event = 1;
        if (G.by < 12 - 2.5) G.event = 2;
    }

    // ---- Regelverstoesse ----------------------------------------------------------
    if (G.rx <= RR + 0.01 || G.rx >= 182 - RR - 0.01 || G.ry <= RR + 0.01 || G.ry >= 243 - RR - 0.01) G.wallTouch += DT;
    if (G.rx < 12 || G.rx > 170 || G.ry < 12 || G.ry > 231) G.overLine += DT;
    if (fabs(G.rx - 91) < 40 - RR && (G.ry < 37 - RR || G.ry > 206 + RR)) { G.inPenalty += DT; if (simT - G.lastContact > 0.6) G.selfViol += DT; }
    if ((G.rx < 12 || G.rx > 170 || G.ry < 12 || G.ry > 231) && simT - G.lastContact > 0.6) G.selfViol += DT;

    simT += DT;
}

// ------------------------------------------------------------------ systemlib-Mock
void systemlib::initialize()
{
    MoDataVL.ID = MotorVL_ID; MoDataVR.ID = MotorVR_ID; MoDataHL.ID = MotorHL_ID; MoDataHR.ID = MotorHR_ID; MoDataDR.ID = MotorDR_ID;

    // Hardware-Anbindung der Move-Library (lib/Move): Position, Heading, Raeder
    move.hooks.position = [this](float &x, float &y) -> bool
    {
        x = Position.X;
        y = Position.Y;
        return Position.XValid && Position.YValid;
    };
    move.hooks.heading = [this]() -> float
    { return BNO_OrbitDir; };
    move.hooks.setHeadingRad = [this](float rad)
    { setHeading(rad); };
    move.hooks.headingOutput = [this]() -> float
    { return giveHeadingController(); };
    move.hooks.setWheel = [this](uint8_t wheel, int8_t speed, bool enable, bool brake)
    {
        const uint8_t ids[4] = {MoDataVL.ID, MoDataVR.ID, MoDataHL.ID, MoDataHR.ID};
        setMotorData(ids[wheel & 3], speed, enable, brake);
    };
}

void systemlib::setMotorData(uint8_t ID, int8_t Speed, bool Enable, bool Break)
{
    MotorData *m = ID == MotorVL_ID ? &MoDataVL : ID == MotorVR_ID ? &MoDataVR : ID == MotorHL_ID ? &MoDataHL : ID == MotorHR_ID ? &MoDataHR : &MoDataDR;
    m->Dir = Speed >= 0;
    m->Speed = (float)abs((int)Speed);
    m->Enable = Enable;
    m->Break = Break;
}

// Bewegung: duenne Wrapper auf die echte Library lib/Move
void systemlib::setOmniWheelVek(float vx, float vy, float omega) { move.setOmniWheelVek(vx, vy, omega); }

void systemlib::setOmniWheelDir(float directionDeg, uint8_t speedPercent, float omega) { move.setOmniWheelDir(directionDeg, speedPercent, omega); }

void systemlib::moveDir(int16_t Dir, uint8_t Speed, float Andrehwinkel) { move.moveDir(Dir, Speed, Andrehwinkel); }

void systemlib::moveToPoint(uint16_t X, uint16_t Y, uint8_t Speed, int16_t Andrehwinkel) { move.moveToPoint(X, Y, Speed, Andrehwinkel); }

void systemlib::moveToPoint(uint16_t X, uint16_t Y, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, int16_t Andrehwinkel) { move.moveToPoint(X, Y, SpeedPattern, MaxSpeed, MinSpeed, Andrehwinkel); }

void systemlib::resetMoveProfile(void) { move.resetMoveProfile(); }

bool systemlib::giveMoveArrived(void) const { return move.giveMoveArrived(); }

float systemlib::giveMoveProgress(void) const { return move.giveMoveProgress(); }

bool systemlib::setPointArray(const ArrayPoint *points, uint8_t count, bool loop) { return move.setPointArray(points, count, loop); }

bool systemlib::addPointToArray(uint16_t X, uint16_t Y, int16_t Andrehwinkel, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, uint16_t HoldMs) { return move.addPointToArray(X, Y, Andrehwinkel, SpeedPattern, MaxSpeed, MinSpeed, HoldMs); }

bool systemlib::addPointToArray(const ArrayPoint &point) { return move.addPointToArray(point); }

void systemlib::resetArray(void) { move.resetArray(); }

void systemlib::startArray(bool restart) { move.startArray(restart); }

void systemlib::pauseArray(void) { move.pauseArray(); }

void systemlib::resumeArray(void) { move.resumeArray(); }

void systemlib::updateArray(void) { move.updateArray(); }

ArrayState systemlib::giveArrayState(void) const { return move.giveArrayState(); }

uint8_t systemlib::giveArrayIndex(void) const { return move.giveArrayIndex(); }

uint8_t systemlib::giveArrayCount(void) const { return move.giveArrayCount(); }

void systemlib::setPathObstacles(int16_t ballX, int16_t ballY, int16_t robotX, int16_t robotY) { move.setPathObstacles(ballX, ballY, robotX, robotY); }

void systemlib::movePath(uint16_t X, uint16_t Y, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, int16_t Andrehwinkel) { move.movePath(X, Y, SpeedPattern, MaxSpeed, MinSpeed, Andrehwinkel); }

void systemlib::resetPathPlan(void) { move.resetPathPlan(); }

bool systemlib::givePathFound(void) const { return move.givePathFound(); }

uint8_t systemlib::givePathWaypoints(void) const { return move.givePathWaypoints(); }

uint32_t systemlib::givePathTimeUs(void) const { return move.givePathTimeUs(); }

void systemlib::readSensors()
{
    // Reihenfolge wie im Original: Sensoren, updateArray(), Heading-Regler, Motoren -> Welt
    // --- IR ---
    const double d = sqrt((G.bx - G.rx) * (G.bx - G.rx) + (G.by - G.ry) * (G.by - G.ry));
    double rel = wrap(dirOfD(G.bx - G.rx, G.by - G.ry) - G.rh + gauss() * 2.0);
    IR_rawAngle = (float)(G.irFlip ? -rel : rel);
    IR_rawDistance = 200.0f;
    IR_Distance = (float)(10.0 * d * (1.0 + 0.05 * gauss()) * (d > 80 ? 1.0 + 0.1 * sin(simT * 3.0) : 1.0));
    IR_Angle = Util.AMap(IR_rawAngle + BNO_OrbitDir);

    updateArray();

    // --- Linie: Sensor i sitzt bei -i*7,5 Grad (im Uhrzeigersinn), Radius 8 cm ---
    bool any = false;
    for (int i = 0; i < 48; i++)
    {
        const double a = -i * 7.5 + G.rh;
        line_bool_array[i] = onWhite(G.rx + dX(a) * 8.0, G.ry + dY(a) * 8.0);
        any = any || line_bool_array[i];
    }
    if (any) G.lineSensorT += DT;
    // Winkel/Tiefe wie der LineDetector (vereinfacht): Vektorsumme der aktiven Sensoren
    LinePresent = any;
    if (any)
    {
        double sx = 0, sy = 0;
        for (int i = 0; i < 48; i++)
            if (line_bool_array[i]) { sx += sin(i * 7.5 * M_PI / 180); sy += cos(i * 7.5 * M_PI / 180); }
        const double ang = atan2(sx, sy);
        LineWinkel = (int16_t)lround(ang * 180.0 / M_PI);
        double minProj = 1.0;
        for (int i = 0; i < 48; i++)
            if (line_bool_array[i]) minProj = fmin(minProj, cos(i * 7.5 * M_PI / 180 - ang));
        LineDepth = (float)((1.0 - minProj) / 2.0);
    }
    else
        LineDepth = 0;

    // --- Position / Heading ---
    if (G.posValid)
    {
        Position.X = (float)(G.rx + 2.0 * sin(simT * 0.7) + 0.3 * gauss());
        Position.Y = (float)(G.ry + 2.0 * cos(simT * 0.5) + 0.3 * gauss());
    }
    else
    {
        Position.X = -1;
        Position.Y = -1;
    }
    Position.XValid = Position.YValid = G.posValid;
    BNO_OrbitDir = (float)G.rh;

    const float err = Util.AMap(_OrbitHeading * RAD_TO_DEG - BNO_OrbitDir) * DEG_TO_RAD;
    PID_Out = constrain(0.2f * err - 0.016f * (float)(G.rw * M_PI / 180.0), -1.0f, 1.0f);

    stepWorld();
}

// ------------------------------------------------------------------ Szenarien
static bool trace = false;
static int traceK = -1;
extern const char *stateName;

static void placeRandom(bool ballAnywhere)
{
    G.rx = rndRange(30, 152); G.ry = rndRange(55, 180); G.rh = rndRange(-10, 10);
    G.rvx = G.rvy = G.rw = 0;
    do
    {
        G.bx = ballAnywhere ? rndRange(8, 174) : rndRange(30, 152);
        G.by = ballAnywhere ? rndRange(14, 229) : rndRange(50, 190);
    } while (fabs(G.bx - G.rx) < 20 && fabs(G.by - G.ry) < 20);
    G.bvx = G.bvy = 0;
    G.held = false;
    G.event = 0;
}

struct Result { int goals = 0, own = 0, timeouts = 0; double tSum = 0; };

static Result runTrials(const char *name, int n, double tMax, bool ballAnywhere, int oppMode)
{
    Result r;
    const double w0 = G.wallTouch, p0 = G.inPenalty, o0 = G.overLine, l0 = G.lineSensorT, s0 = G.selfViol;
    for (int k = 0; k < n; k++)
    {
        placeRandom(ballAnywhere);
        G.opp.clear();
        if (oppMode >= 1) G.opp.push_back({91, 196, 1});
        if (oppMode >= 2) G.opp.push_back({rndRange(40, 140), 215, 2});
        const double t0 = simT;
        const double sbx = G.bx, sby = G.by, srx = G.rx, sry = G.ry;
        double nextTrace = 0;
        bool reported = false;
        while (simT - t0 < tMax && G.event == 0)
        {
            const double ol0 = G.overLine;
            loop();
            if (G.overLine > ol0 && !reported) { reported = true; printf("   UEBER LINIE k=%d t=%.2f rob %.0f/%.0f ball %.0f/%.0f\n", k, simT - t0, G.rx, G.ry, G.bx, G.by); }
            if ((trace || k == traceK) && simT - t0 >= nextTrace)
            {
                nextTrace += 0.2;
                printf("   t=%5.2f %-6s rob %6.1f %6.1f h %6.1f | ball %6.1f %6.1f v %5.0f %5.0f held %d\n", simT - t0, stateName, G.rx, G.ry, G.rh, G.bx, G.by, G.bvx, G.bvy, (int)G.held);
            }
        }
        if (G.event == 1) { r.goals++; r.tSum += simT - t0; }
        else if (G.event == 2) { r.own++; printf("   EIGENTOR k=%d start rob %.0f/%.0f ball %.0f/%.0f\n", k, srx, sry, sbx, sby); }
        else { r.timeouts++; printf("   timeout  k=%d start rob %.0f/%.0f ball %.0f/%.0f  -> rob %.0f/%.0f h %.0f ball %.0f/%.0f\n", k, srx, sry, sbx, sby, G.rx, G.ry, G.rh, G.bx, G.by); }
    }
    printf("%-34s Tore %2d/%2d (mittel %.1f s)  Eigentore %d  Timeouts %d | Wand %.2fs  ueber Linie %.2fs  im Strafraum %.2fs  Liniensensor %.1fs | ohne Gegnerkontakt: %.2fs\n",
           name, r.goals, n, r.goals ? r.tSum / r.goals : 0.0, r.own, r.timeouts,
           G.wallTouch - w0, G.overLine - o0, G.inPenalty - p0, G.lineSensorT - l0, G.selfViol - s0);
    return r;
}

// Torwart-Test: Baelle werden aus dem Mittelfeld aufs eigene Tor geschossen
static void runKeeperShots(int n)
{
    int saved = 0, conceded = 0;
    const double w0 = G.wallTouch, p0 = G.inPenalty, o0 = G.overLine;
    G.opp.clear();
    G.rx = 91; G.ry = 60; G.rh = 0;
    for (int k = 0; k < n; k++)
    {
        // Ball liegt kurz, dann Schuss
        G.bx = rndRange(30, 152); G.by = rndRange(120, 190); G.bvx = G.bvy = 0; G.event = 0; G.held = false;
        double t0 = simT;
        while (simT - t0 < 1.5) loop();
        const double tx = rndRange(66, 116), sp = rndRange(120, 220);
        const double dx = tx - G.bx, dy = 12 - G.by, dl = sqrt(dx * dx + dy * dy);
        G.bvx = dx / dl * sp; G.bvy = dy / dl * sp;
        t0 = simT;
        while (simT - t0 < 4.0 && G.event == 0) loop();
        if (G.event == 2) conceded++; else saved++;
    }
    printf("%-34s gehalten %d/%d  Gegentore %d | Wand %.2fs  ueber Linie %.2fs  im Strafraum %.2fs\n", "Torwart: Schuesse aufs Tor", saved, n, conceded,
           G.wallTouch - w0, G.overLine - o0, G.inPenalty - p0);
}

int main(int argc, char **argv)
{
    std::string mode = argc > 1 ? argv[1] : "all";
    for (int i = 2; i < argc; i++)
    {
        if (!strcmp(argv[i], "trace")) trace = true;
        if (!strncmp(argv[i], "k=", 2)) traceK = atoi(argv[i] + 2);
        if (!strcmp(argv[i], "id0")) roboIdPin = 0;
        if (!strcmp(argv[i], "sw1")) sys.SWI[0] = true;
    }
    setup();
    for (int i = 0; i < 300; i++) loop();

    if (mode == "all" || mode == "open")
        runTrials("freies Feld", 30, 20.0, false, 0);
    if (mode == "all" || mode == "edge")
        runTrials("Ball ueberall (auch Rand)", 40, 25.0, true, 0);
    if (mode == "all" || mode == "keeper")
        runTrials("mit gegnerischem Torwart", 30, 30.0, false, 1);
    if (mode == "all" || mode == "two")
        runTrials("Torwart + Stoerer", 30, 30.0, true, 2);
    if (mode == "all" || mode == "nopos")
    {
        G.posValid = false;
        runTrials("ohne Position (nur IR)", 20, 25.0, false, 0);
        G.posValid = true;
    }
    if (mode == "shots")
        runKeeperShots(40);
    if (mode == "home")
    {
        // RCJ-Modul steckt, Signal aus, Startschalter an -> Sketch soll auf die Startposition fahren
        sys.rcjPresentFlag = true; sys.rcjFlag = false;
        for (int k = 0; k < 10; k++)
        {
            placeRandom(false);
            const double t0 = simT;
            while (simT - t0 < 8.0) loop();
            printf("   Homing k=%d -> rob %.0f/%.0f h %.0f  (%s)  Ball %.0f/%.0f v %.0f\n", k, G.rx, G.ry, G.rh, stateName, G.bx, G.by, sqrt(G.bvx * G.bvx + G.bvy * G.bvy));
        }
        sys.rcjFlag = true;
    }
    return 0;
}
