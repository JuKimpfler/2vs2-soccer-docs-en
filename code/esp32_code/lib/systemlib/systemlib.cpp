#include <systemlib.h>


/* -------------- Instanzen -------------- */

BNO055 BNO(BNO_ADDRESS, &I2C_BNO);

elapsedMillis lastvaliddata_Radar_X;
elapsedMillis lastvaliddata_Radar_Y;



/* -------------- System Worker -------------- */

// Link zum Teensy waehrend blockierender Radar-Phasen (Einrichten, Kalibrieren,
// Wiederanlauf) weiter bedienen -- sonst reisst er nach TIMEOUT_MS (1,5 s) ab
// und der Teensy sperrt die Motoren (SW_FAILSAFE_KILL).
static DataSync *s_idleLink = nullptr;
static void radarIdle() { if (s_idleLink) s_idleLink->poll(); }

void systemlib::initialize()
{
    Wire.begin();
    Wire.setClock(I2C_BUS_HZ);

    datasync.begin();
    s_idleLink = &datasync;
    XM125Base::setIdleHook(radarIdle);
    // Abgelehnte Link-Anmeldungen (datasync.regFailed()) meldet der Teensy im
    // PDS -- hier bewusst KEINE serielle Ausgabe (XIAO ESP32-S3 startet sonst
    // erst mit offenem seriellen Monitor).

    BNO.init();
    calibBNO();

    Radar.begin(I2C_RADAR); // richtet alle Sensoren ein und startet die erste Messrunde

    guards.add(gBNO, SB_ESP_BNO);
    guards.add(gSW, SB_ESP_SWITCH);
    Radar.registerGuards(guards, SB_ESP_RADAR0);

    Position.X = 90;
    Position.Y = 120;
}

void systemlib::readSensors(void)
{
    datasync.update();

    datasync.PositionX = Position.X;
    datasync.PositionY = Position.Y;
    datasync.Position_XVal = Position.XValid;
    datasync.Position_YVal = Position.YValid;
    datasync.Position_AtGoal = Position.AtGoal;
    datasync.Position_Cert = Position.Certainty;
    datasync.BNO_Heading = BNO_OrbitDir;

    BallPosition.X = datasync.BallPositionX;
    BallPosition.Y = datasync.BallPositionY;
    
    // Abgeschaltete Sensoren an den Teensy melden. BNO zaehlt auch als "aus", solange er nicht
    // geantwortet hat: der Teensy haelt dann den Heading-Regler auf 0 statt auf einem alten Winkel zu regeln.
    datasync.Sensor_Mask = (int32_t)(guards.mask() | (_bnoReady ? 0u : (1u << SB_ESP_BNO)));

    if(datasync.BNO_Calib){
        calibBNO();
    }

    // Nach jedem langen Abschnitt den Link bedienen: der Teensy sendet weiter, waehrend
    // I2C laeuft. Ohne das laeuft bei langsamem Zyklus der RX-Puffer des ESP voll.
    readBNO();
    datasync.poll();
    readSwitchboard();
    datasync.poll();
    Radar.update();
    datasync.poll();

    // Radar-Messwerte einzeln an den Teensy (dort PDS-Kanaele 140..155,
    // siehe teensy_code lib/PDS/pds_channels.h). Index = RadarPos:
    // 0 = Vo (vorne), 1 = Re (rechts), 2 = Hi (hinten), 3 = Li (links).
    for (uint8_t i = 0; i < Radar.giveCount(); i++)
    {
        datasync.Radar_Dist[i] = Radar[i].Dist;
        datasync.Radar_Strenght[i] = Radar[i].Strenght;
        datasync.Radar_Peaks[i] = Radar[i].Peaks;
        datasync.Radar_Con[i] = Radar[i].isCon;
    }

    float motorRpm[4] = { datasync.Motor_SpeedVL, datasync.Motor_SpeedVR, datasync.Motor_SpeedHL, datasync.Motor_SpeedHR };
    static float lastHeadingOdo = BNO_OrbitDir;
    const float hNow = BNO_OrbitDir;
    const float hMid = Util.AMap(lastHeadingOdo + 0.5f * Util.AMap(hNow - lastHeadingOdo));
    lastHeadingOdo = hNow;
    RobotVelocity vel = calculateFieldVelocityFromMotorRpm(motorRpm, hMid);
    calculatePosition(millis(), vel.vx_field, vel.vy_field);
}


/* -------------- Position/Radar -------------- */
/**
 * Alter eines Messwerts -> Gewicht zwischen 1 (brandaktuell) und 0 (uralt).
 * Faellt linear von 1 bei 0 ms auf 0 bei POS_AGE_MAX_MS.
 */
static float posAgeFactor(uint32_t age_ms)
{
    if (age_ms >= POS_AGE_MAX_MS)
        return 0.0f;

    return 1.0f - ((float)age_ms / (float)POS_AGE_MAX_MS);
}

/**
 * Tiefe, um die die Y-Achse an EINEM Feldende durch das Tor kuerzer wird.
 *
 * Beide Tore stehen mittig auf der X-Achse und gleich tief im Feld, der Wert
 * gilt also fuer beide Enden. Ob der Sensor die Torrueckwand oder die Feldwand
 * trifft, haengt allein davon ab, wo der Roboter auf X steht:
 *
 *   Abstand zur Feldmitte + POS_GOAL_EDGE_CM < Torbreite/2  -> sicher Tor
 *   Abstand zur Feldmitte - POS_GOAL_EDGE_CM > Torbreite/2  -> sicher Wand
 *   dazwischen -> nicht entscheidbar, die Radarkeule deckt beides ab
 *
 * Im Uebergangsband wird linear zwischen beiden Faellen geblendet -- der Fehler
 * bleibt damit unter der halben Tortiefe statt sie voll zu treffen -- und
 * sureness faellt auf 0, weil eben nicht feststeht, was der Sensor gesehen hat.
 *
 * @param x_cm      aktuelle X-Position (muss VOR der Y-Achse gerechnet sein)
 * @param sureness  [out] 1 = eindeutig Tor oder eindeutig Wand ... 0 = genau auf der Torkante
 * @return Verkuerzung der Achse an diesem Ende in cm
 */
float systemlib::goalOffset(float x_cm, float &sureness) const
{
    sureness = 1.0f;

    // Kein Tor eingetragen -> nichts zu korrigieren, und vor allem keine
    // Certainty verschenken.
    if (POS_GOAL_DEPTH_CM == 0.0f || POS_GOAL_WIDTH_CM <= 0.0f)
        return 0.0f;

    const float halfGoal = POS_GOAL_WIDTH_CM / 2.0f;
    const float dx       = fabsf(x_cm - (feld_x / 2.0f)); // Abstand zur Feldmitte

    if (dx <= halfGoal - POS_GOAL_EDGE_CM) // klar vor der Toroeffnung
        return POS_GOAL_DEPTH_CM;

    if (dx >= halfGoal + POS_GOAL_EDGE_CM) // klar vor der Feldwand
        return 0.0f;

    // Uebergangsband: t = 1 an der Innenkante (ganz Tor) ... 0 an der Aussenkante
    // (ganz Wand). Genau auf der Torkante (t = 0.5) ist die Entscheidung ein
    // Muenzwurf -> sureness = 0.
    const float t = constrain((halfGoal + POS_GOAL_EDGE_CM - dx) / (2.0f * POS_GOAL_EDGE_CM), 0.0f, 1.0f);
    sureness = fabsf(2.0f * t - 1.0f);

    return POS_GOAL_DEPTH_CM * t;
}

/**
 * Rechnet Motordrehzahl + Richtungs-Bool in Radgeschwindigkeit (cm/s) um.
 */
float systemlib::convertMotorRpmToWheelSpeedCmS(float motor_rpm)
{
    float wheel_rpm = motor_rpm / GEAR_RATIO;
    float v_cms = (wheel_rpm * 2.0f * M_PI * WHEEL_RADIUS_CM) / 60.0f;
    return v_cms;
}

/**
 * Berechnet aus den 4 Motordrehzahlen [VL, VR, HL, HR] und dem IMU-Winkel
 * die Feld-Geschwindigkeiten vx_field und vy_field (cm/s).
 *
 * Index-Zuordnung (passend zu setOmniWheelDir):
 * [0] = Vorne Links (45°), [1] = Vorne Rechts (315°),
 * [2] = Hinten Links (135°), [3] = Hinten Rechts (225°)
 *
 * Aenderungen gegenueber vorher:
 *  - vx_rob / vy_rob waren int -> Nachkommastellen gingen verloren (bei
 *    langsamer Fahrt kam oft exakt 0 raus, bei schneller ein Stufenmuster).
 *  - Kalibrierfaktoren im Roboter-Frame statt in der Rotation.
 *  - Die Matrix selbst ist unveraendert.
 */
RobotVelocity systemlib::calculateFieldVelocityFromMotorRpm(const float motor_rpm[4], float heading_deg)
{
    const float v_VL = convertMotorRpmToWheelSpeedCmS(motor_rpm[0]);
    const float v_VR = convertMotorRpmToWheelSpeedCmS(motor_rpm[1]);
    const float v_HL = convertMotorRpmToWheelSpeedCmS(motor_rpm[2]);
    const float v_HR = convertMotorRpmToWheelSpeedCmS(motor_rpm[3]);

    static constexpr float s = 0.70710678f; // √2/2

    float vy_rob =  0.5f * s * (v_VL - v_VR + v_HL - v_HR);
    float vx_rob = -0.5f * s * (v_VL - v_VR - v_HL + v_HR);

    vx_rob *= ODO_SCALE_X;
    vy_rob *= ODO_SCALE_Y;

    const float heading_rad = heading_deg * (M_PI / 180.0f);
    const float cos_h = cosf(heading_rad);
    const float sin_h = sinf(heading_rad);

    RobotVelocity vel;
    vel.vx_field = vx_rob * cos_h - vy_rob * sin_h;
    vel.vy_field = vx_rob * sin_h + vy_rob * cos_h;

    return vel;
}

/**
 * Hilfsfunktion: Berechnet die minimal erforderliche Signalstärke in mdB (milli-dB)
 * basierend auf der gemessenen Distanz (in cm).
 */
static inline int32_t getMinStrengthMdb(float distCm)
{
    float distM = distCm / 100.0f;
    float minDb = -11000.0f - (distM * 2500.0f);
    return (int32_t)max(minDb, -17000.0f);
}

/**
 * Eine Achse aus dem gegenüberliegenden Radar-Paar bestimmen.
 */
float systemlib::calcAxisPosition(uint8_t posLow, uint8_t posHigh, float feldSize, float offsetLow, float offsetHigh, float lastPos, float &certainty)
{
    const RadarData &low  = Radar[posLow];
    const RadarData &high = Radar[posHigh];

    const float span = feldSize - offsetLow - offsetHigh;

    const float distLow  = (low.Dist  / 10.0f) + POS_RADAR_OFFSET_CM;
    const float distHigh = (high.Dist / 10.0f) + POS_RADAR_OFFSET_CM;

    const float minDist = (RADAR_START_MM / 10.0f) + POS_RADAR_OFFSET_CM;
    const float blindDistThreshold = max(POS_BLIND_CM, minDist + 2.0f);

    // 1. Grundprüfung je Sensor
    bool lowOk  = low.isCon  && (low.Peaks  > 0) 
                  && (low.Strenght >= getMinStrengthMdb(distLow))
                  && (distLow  >= minDist) 
                  && (distLow  <= span + POS_MAX_OVERSHOOT_CM);

    bool highOk = high.isCon && (high.Peaks > 0) 
                  && (high.Strenght >= getMinStrengthMdb(distHigh))
                  && (distHigh >= minDist) 
                  && (distHigh <= span + POS_MAX_OVERSHOOT_CM);

    // 2. Blindbereich des Gegenübers
    const bool lowFar  = lowOk  && (distLow  > span - blindDistThreshold);
    const bool highFar = highOk && (distHigh > span - blindDistThreshold);

    if (lowFar && highFar)
    {
        lowOk  = false;
        highOk = false;
    }
    else if (lowFar)
        highOk = false;
    else if (highFar)
        lowOk = false;

    // 3. Position und Plausibilität
    float pos;
    float plaus = 0.0f;
    uint32_t age = 0;
    int32_t usedStrength = -20000;

    if (lowOk && highOk)
    {
        const float err = fabsf((distLow + distHigh) - span);

        if (err <= POS_PAIR_TOL_CM)
        {
            pos   = (distLow + (span - distHigh)) / 2.0f;
            plaus = POS_PLAUS_PAIR - (err / POS_PAIR_TOL_CM) * (POS_PLAUS_PAIR - POS_PLAUS_SINGLE);
            age   = max(Radar.giveAge(posLow), Radar.giveAge(posHigh));
            usedStrength = min(low.Strenght, high.Strenght);
        }
        else
        {
            int32_t diffMdb = low.Strenght - high.Strenght;
            bool useLow;

            if (diffMdb > 3000 || diffMdb < -3000)
            {
                useLow = (diffMdb > 0);
            }
            else
            {
                const bool sumTooSmall = ((distLow + distHigh) < span);
                useLow = sumTooSmall ? (distLow >= distHigh) : (distLow <= distHigh);
            }

            pos   = useLow ? distLow : (span - distHigh);
            plaus = POS_PLAUS_CONFLICT;
            age   = Radar.giveAge(useLow ? posLow : posHigh);
            usedStrength = useLow ? low.Strenght : high.Strenght;
        }
    }
    else if (lowOk)
    {
        pos   = distLow;
        plaus = POS_PLAUS_SINGLE;
        age   = Radar.giveAge(posLow);
        usedStrength = low.Strenght;
    }
    else if (highOk)
    {
        pos   = span - distHigh;
        plaus = POS_PLAUS_SINGLE;
        age   = Radar.giveAge(posHigh);
        usedStrength = high.Strenght;
    }
    else
    {
        certainty = 0.0f;
        return lastPos;
    }

    // 4. Alter und Signalstärke-Gewichtung
    float strengthFactor = constrain(1.0f + (usedStrength + 10000.0f) / 15000.0f, 0.7f, 1.0f);
    certainty = constrain(plaus * posAgeFactor(age) * strengthFactor, 0.0f, 1.0f);

    float calculatedPos = offsetLow + constrain(pos, 0.0f, span);

    // 5. Sprungbegrenzung
    const float MAX_JUMP_CM = 20.0f;
    if (lastPos >= 0.0f && certainty > POS_MIN_THRESHOLD && fabsf(calculatedPos - lastPos) > MAX_JUMP_CM)
    {
        certainty *= 0.2f;
        calculatedPos = lastPos;
    }

    return calculatedPos;
}

/* ========================================================================
 * Positionsfusion: Odometrie (Raeder) + Radar  --  1D-Kalman je Achse
 *
 *  Vorhersage (jeder Zyklus):  x += v * dt          Odometrie fuehrt
 *                              P += Q * dt          Unsicherheit waechst
 *  Korrektur  (wenn Radar ok): x += K * (z - x)     Radar zieht nur sanft nach
 *
 *  Q waechst mit Geschwindigkeit und Drehrate (Schlupf der Omniraeder).
 *  R (Radar-Rauschen) waechst mit schlechter Certainty und mit Schraeglage.
 *
 *  Sprung-/Hinderniserkennung ueber Gate: Ein Radarwert, der weiter als
 *  FUS_GATE_SIGMA Sigma von der Vorhersage weg liegt, wird ignoriert.
 *  Bleibt ein abweichender Wert aber stabil ueber FUS_REACQ_MS, war die
 *  Odometrie wohl weggedriftet (Anschieben, Kollision) -> Position wird
 *  neu gesetzt. Werte, die wie ein Hindernis aussehen (Sensor sieht
 *  KUERZER als erwartet), muessen dafuer laenger stabil sein.
 * ===================================================================== */
namespace
{
    // ACHTUNG: wird auf dem ESP nirgends gesetzt (nur der Teensy misst die Motor-ADCs) -> die
    // Totzeitkompensation unten ist hier inaktiv. Aktivieren nur nach Test am Roboter, da die
    // Fusion bisher ohne sie abgestimmt wurde.
    uint32_t motorSampleUs = 0;

    struct AxisMeas
    {
        float    z;       // gemessene Position auf der Achse (cm)
        float    cert;    // 0..1
        int8_t   suspect; // -1: Sensor an der niedrigen Wand, +1: an der hohen, 0: Paar stimmt ueberein
        uint32_t t;       // Zeitstempel des Radarwerts (millis)
    };

    struct AxisMeasSet
    {
        AxisMeas m[2];
        uint8_t  n;
    };

    struct AxisFilter
    {
        float    x = 0.0f;
        float    P = FUS_P_INIT;
        float    innov = 0.0f;
        bool     accepted = false;
        float    cand[3]      = {0, 0, 0};
        uint32_t candSince[3] = {0, 0, 0};
        bool     candActive[3] = {false, false, false};
        // Positionshistorie (Ringpuffer) fuer die Radar-Latenzkompensation
        uint32_t hT[FUS_HIST_N] = {0};
        float    hX[FUS_HIST_N] = {0};
        uint8_t  hHead  = 0;
        uint8_t  hCount = 0;
    };

    AxisFilter filtX;
    AxisFilter filtY;

    AxisMeas makeMeas(float z, float cert, int8_t suspect, uint32_t t)
    {
        AxisMeas m;
        m.z = z;
        m.cert = cert;
        m.suspect = suspect;
        m.t = t;
        return m;
    }

    void histPush(AxisFilter &f, uint32_t t, float x)
    {
        if (f.hCount > 0)
        {
            const uint8_t last = (f.hHead + FUS_HIST_N - 1) % FUS_HIST_N;
            if (f.hT[last] == t) { f.hX[last] = x; return; } // zwei Zyklen in derselben ms
        }
        f.hT[f.hHead] = t;
        f.hX[f.hHead] = x;
        f.hHead = (f.hHead + 1) % FUS_HIST_N;
        if (f.hCount < FUS_HIST_N) f.hCount++;
    }

    /// Position zum Zeitpunkt t (linear interpoliert). false, wenn t aelter als die Historie ist.
    bool histLookup(const AxisFilter &f, uint32_t t, float &x)
    {
        for (uint8_t k = 0; k < f.hCount; k++)
        {
            const uint8_t idx = (f.hHead + FUS_HIST_N - 1 - k) % FUS_HIST_N;
            if (f.hT[idx] <= t)
            {
                if (k == 0) { x = f.hX[idx]; return true; } // t ist neuer als alles -> neuester Wert
                const uint8_t nxt  = (idx + 1) % FUS_HIST_N;
                const uint32_t span = f.hT[nxt] - f.hT[idx];
                const float a = (span > 0) ? (float)(t - f.hT[idx]) / (float)span : 0.0f;
                x = f.hX[idx] + a * (f.hX[nxt] - f.hX[idx]);
                return true;
            }
        }
        return false;
    }

    /// Korrektur d gilt ab Messzeitpunkt tFrom -> auch in der Historie nachtragen,
    /// sonst wuerde die naechste Messung dieselbe Korrektur nochmal anwenden.
    void histShift(AxisFilter &f, uint32_t tFrom, float d)
    {
        for (uint8_t k = 0; k < f.hCount; k++)
        {
            const uint8_t idx = (f.hHead + FUS_HIST_N - 1 - k) % FUS_HIST_N;
            if (f.hT[idx] >= tFrom) f.hX[idx] += d;
        }
    }

    /// Geschwindigkeit um die Rueckmelde-Verzoegerung nach vorne schieben.
    /// Extrapoliert nie ueber Null hinaus (kein Rueckwaertsruckeln beim Bremsen).
    float leadVelocity(float v, float a, float lead)
    {
        if (v == 0.0f) return 0.0f;
        const float vt = v + a * lead;
        return (vt * v < 0.0f) ? 0.0f : vt;
    }
}

/**
 * Radar-Validierung (unveraendert aus calcAxisPosition uebernommen), liefert
 * aber KEINE fertige Position mehr, sondern 0..2 Messungen. Ueber Sprung,
 * Hinderniss und Vertrauen entscheidet der Filter, der die Vorhersage kennt.
 */
static AxisMeasSet radarAxisMeasurements(const RadarData &low, const RadarData &high, uint32_t ageLow, uint32_t ageHigh, float feldSize, float offLow, float offHigh)
{
    AxisMeasSet out;
    out.n = 0;

    const float span     = feldSize - offLow - offHigh;
    const float distLow  = (low.DistRaw  / 10.0f) + POS_RADAR_OFFSET_CM; // ungefilterter Wert
    const float distHigh = (high.DistRaw / 10.0f) + POS_RADAR_OFFSET_CM;

    const float minDist = (RADAR_START_MM / 10.0f) + POS_RADAR_OFFSET_CM;
    const float blindDistThreshold = max(POS_BLIND_CM, minDist + 2.0f);

    bool lowOk  = low.isCon  && (low.Peaks  > 0)
                  && (low.Strenght >= getMinStrengthMdb(distLow))
                  && (distLow  >= minDist)
                  && (distLow  <= span + POS_MAX_OVERSHOOT_CM);

    bool highOk = high.isCon && (high.Peaks > 0)
                  && (high.Strenght >= getMinStrengthMdb(distHigh))
                  && (distHigh >= minDist)
                  && (distHigh <= span + POS_MAX_OVERSHOOT_CM);

    // Blindbereich des Gegenuebers
    const bool lowFar  = lowOk  && (distLow  > span - blindDistThreshold);
    const bool highFar = highOk && (distHigh > span - blindDistThreshold);

    if (lowFar && highFar) { lowOk = false; highOk = false; }
    else if (lowFar)       { highOk = false; }
    else if (highFar)      { lowOk = false; }

    auto certOf = [](float plaus, uint32_t age, int32_t strength) -> float
    {
        const float sf = constrain(1.0f + (strength + 10000.0f) / 15000.0f, 0.7f, 1.0f);
        return constrain(plaus * posAgeFactor(age) * sf, 0.0f, 1.0f);
    };

    const float zLow  = offLow + constrain(distLow,        0.0f, span);
    const float zHigh = offLow + constrain(span - distHigh, 0.0f, span);

    if (lowOk && highOk)
    {
        const float err = fabsf((distLow + distHigh) - span);

        if (err <= POS_PAIR_TOL_CM)
        {
            // Beide Waende sehen dasselbe -> sehr belastbar, ein gemittelter Wert
            const float plaus = POS_PLAUS_PAIR - (err / POS_PAIR_TOL_CM) * (POS_PLAUS_PAIR - POS_PLAUS_SINGLE);
            out.m[0] = makeMeas(0.5f * (zLow + zHigh),
                                certOf(plaus, max(ageLow, ageHigh), min(low.Strenght, high.Strenght)), 0,
                                max(low.Time, high.Time));
            out.n = 1;
        }
        else
        {
            // Widerspruch: ein Sensor sieht ein Hindernis. Beide getrennt an den
            // Filter geben, die Vorhersage entscheidet, welcher glaubwuerdig ist.
            out.m[0] = makeMeas(zLow,  certOf(POS_PLAUS_CONFLICT, ageLow,  low.Strenght),  -1, low.Time);
            out.m[1] = makeMeas(zHigh, certOf(POS_PLAUS_CONFLICT, ageHigh, high.Strenght), +1, high.Time);
            out.n = 2;
        }
    }
    else if (lowOk)
    {
        out.m[0] = makeMeas(zLow, certOf(POS_PLAUS_SINGLE, ageLow, low.Strenght), -1, low.Time);
        out.n = 1;
    }
    else if (highOk)
    {
        out.m[0] = makeMeas(zHigh, certOf(POS_PLAUS_SINGLE, ageHigh, high.Strenght), +1, high.Time);
        out.n = 1;
    }
    return out;
}

static void fusionPredict(AxisFilter &f, float dx, float speed, float omega, float dt, float limit)
{
    f.x = constrain(f.x + dx, 0.0f, limit);
    const float q = FUS_Q_BASE
                    + (FUS_Q_SPEED * speed) * (FUS_Q_SPEED * speed)
                    + (FUS_Q_ROT * omega) * (FUS_Q_ROT * omega);
    f.P += q * dt;
}

/** @return true, wenn die Messung den Zustand veraendert hat */
static bool fusionUpdate(AxisFilter &f, const AxisMeas &m, float tiltFactor, uint32_t now_ms)
{
    const float cert  = max(m.cert, FUS_MIN_CERT);
    const float sigma = FUS_SIGMA_RADAR_CM / cert;
    const float R     = sigma * sigma * tiltFactor;

    // Der Radarwert ist alt: er gehoert zur Position von vor ~Latenz, nicht zu "jetzt".
    const uint32_t tMeas = (m.t > FUS_RADAR_LATENCY_MS) ? (m.t - FUS_RADAR_LATENCY_MS) : 0;
    float xRef = f.x;
    if (!histLookup(f, tMeas, xRef)) xRef = f.x;

    const float y = m.z - xRef;
    const float S = f.P + R;

    f.innov    = y;
    f.accepted = false;

    if (y * y <= FUS_GATE_SIGMA * FUS_GATE_SIGMA * S)
    {
        const float K = f.P / S;
        const float d = K * y;
        f.x += d;
        f.P *= (1.0f - K);
        histShift(f, tMeas, d);
        for (uint8_t i = 0; i < 3; i++) f.candActive[i] = false;
        f.accepted = true;
        return true;
    }

    // Ausreisser: Hindernis / Sprung. Merken, ob er stabil bleibt.
    const bool     obstacleLike = (m.suspect != 0) && (y * (float)m.suspect > 0.0f);
    const uint32_t need         = obstacleLike ? FUS_REACQ_OBST_MS : FUS_REACQ_MS;
    const uint8_t  idx          = (m.suspect < 0) ? 0 : (m.suspect > 0 ? 1 : 2);

    if (!f.candActive[idx] || fabsf(m.z - f.cand[idx]) > FUS_REACQ_TOL_CM)
    {
        f.cand[idx]       = m.z;
        f.candSince[idx]  = now_ms;
        f.candActive[idx] = true;
    }
    else if (now_ms - f.candSince[idx] >= need)
    {
        f.x += y; // = Messwert + Weg seit dem Messzeitpunkt
        f.P  = R;
        histShift(f, tMeas, y);
        for (uint8_t i = 0; i < 3; i++) f.candActive[i] = false;
        f.accepted = true;
        return true;
    }
    return false;
}

/**
 * Feldposition berechnen (Odometrie-gefuehrt, Radar korrigiert).
 *
 * Signatur unveraendert. current_time_ms muss millis() sein (gleiche Zeitbasis
 * wie Radar[..].Time); dt kommt aus micros().
 *
 * Gegen das "Hinterherhinken":
 *  - Motor: Die Analog-Rueckmeldung hinkt der echten Drehzahl nach. Aus der
 *    Beschleunigung (zwischen zwei ADC-Messungen) wird die Geschwindigkeit um
 *    FUS_MOTOR_LAG_MS + Alter der Messung nach vorne geschoben.
 *  - Radar: Der Messwert wird mit der Position von damals verglichen
 *    (Historie, FUS_RADAR_LATENCY_MS), die Korrektur wirkt dann auf "jetzt".
 */
PositionData systemlib::calculatePosition(uint32_t current_time_ms, float vx_field, float vy_field, bool use_radar, bool use_odometry)
{
    static bool     first        = true;
    static uint32_t lastUs       = 0;
    static float    lastHeading  = 0.0f;
    static float    vxPrev       = 0.0f; // zuletzt verwendete (vorgeschobene) Geschwindigkeit
    static float    vyPrev       = 0.0f;
    static uint32_t radarUsed[4] = {0, 0, 0, 0}; // Time des zuletzt verrechneten Radarwerts je Sensor
    static uint32_t lastSampleUs = 0;            // ADC-Zeitstempel der letzten Auswertung
    static float    vxSample = 0.0f, vySample = 0.0f; // Messwerte der vorigen ADC-Messung
    static float    axLP = 0.0f, ayLP = 0.0f;         // geglaettete Beschleunigung [cm/s²]
    static float    latEstX = 0.0f, latEstY = 0.0f;   // Tuning-Hilfe, siehe PDS 196/197

    // ---- Zeit & Drehrate ------------------------------------------------
    const uint32_t nowUs   = micros();
    const float    heading = giveOrbitDir(); // Grad, +-180
    float dt    = 0.0f;
    float omega = 0.0f; // rad/s

    if (first)
    {
        filtX.x = Position.X;
        filtY.x = Position.Y;
        vxPrev = vx_field;
        vyPrev = vy_field;
        first = false;
    }
    else
    {
        dt = constrain((nowUs - lastUs) * 1e-6f, 0.0f, 0.05f);
        if (dt > 0.0f)
            omega = DEG_TO_RAD * Util.AMap(heading - lastHeading) / dt;
    }
    lastUs      = nowUs;
    lastHeading = heading;

    // ---- Geschwindigkeit: Totzeit der Analogrueckmeldung ausgleichen ------
    float vxm = vx_field;
    float vym = vy_field;
    if (sqrtf(vxm * vxm + vym * vym) < FUS_V_DEADBAND) { vxm = 0.0f; vym = 0.0f; }

    const uint32_t sUs = motorSampleUs;
    if (sUs != lastSampleUs)
    {
        if (lastSampleUs != 0 && sUs != 0)
        {
            const float sdt = (uint32_t)(sUs - lastSampleUs) * 1e-6f; // Abstand zweier ADC-Messungen
            if (sdt > 0.0005f && sdt < 0.1f)
            {
                const float ax = constrain((vxm - vxSample) / sdt, -FUS_MAX_ACCEL, FUS_MAX_ACCEL);
                const float ay = constrain((vym - vySample) / sdt, -FUS_MAX_ACCEL, FUS_MAX_ACCEL);
                axLP += FUS_ACCEL_LPF * (ax - axLP);
                ayLP += FUS_ACCEL_LPF * (ay - ayLP);
            }
        }
        vxSample = vxm;
        vySample = vym;
        lastSampleUs = sUs;
    }

    // Alter der Messung: ADC wurde am Ende des letzten Zyklus gelesen
    float age = (sUs != 0) ? (uint32_t)(nowUs - sUs) * 1e-6f : 0.0f;
    age = constrain(age, 0.0f, 0.05f);
    const float lead = FUS_MOTOR_LAG_MS * 1e-3f + age;

    const float vx = leadVelocity(vxm, axLP, lead);
    const float vy = leadVelocity(vym, ayLP, lead);
    const float speed = sqrtf(vx * vx + vy * vy);

    // ---- Vorhersage (Raeder) --------------------------------------------
    if (use_odometry)
    {
        // Trapez: Mittel aus voriger und aktueller (vorgeschobener) Geschwindigkeit
        fusionPredict(filtX, 0.5f * (vx + vxPrev) * dt, speed, fabsf(omega), dt, feld_x);
        fusionPredict(filtY, 0.5f * (vy + vyPrev) * dt, speed, fabsf(omega), dt, feld_y);
    }
    else
    {
        fusionPredict(filtX, 0.0f, FUS_ASSUMED_SPEED, fabsf(omega), dt, feld_x);
        fusionPredict(filtY, 0.0f, FUS_ASSUMED_SPEED, fabsf(omega), dt, feld_y);
    }
    vxPrev = vx;
    vyPrev = vy;

    // Historie fuer die Radar-Latenzkompensation (nach der Vorhersage, vor den Korrekturen)
    histPush(filtX, current_time_ms, filtX.x);
    histPush(filtY, current_time_ms, filtY.x);
    filtX.accepted = false;
    filtY.accepted = false;

    // ---- Korrektur (Radar) ----------------------------------------------
    // Sensoren sind am Roboter fest montiert: bei ~180° schauen Li/Re und
    // Vo/Hi auf die jeweils andere Wand. Bei ~90° / 270° oder mitten in der
    // Drehung ist die Zuordnung unbrauchbar -> nur Raeder.
    if (use_radar)
    {
        const float hAbs     = fabsf(heading);
        const bool  backward = (hAbs > 90.0f);
        const float tilt     = backward ? (180.0f - hAbs) : hAbs;

        if (tilt <= FUS_MAX_TILT_DEG)
        {
            const float tn         = tilt / 10.0f;
            const float tiltFactor = 1.0f + tn * tn; // 25° -> Sigma x2.7

            // Das Radar liefert nur alle paar Zyklen einen NEUEN Wert. Jeder Wert
            // darf nur einmal in den Filter, sonst zaehlt er mehrfach als
            // "unabhaengige" Messung und der Filter wird ueberselbstsicher.
            auto isFresh = [&](uint8_t a, uint8_t b) -> bool
            {
                return (Radar[a].Time != radarUsed[a]) || (Radar[b].Time != radarUsed[b]);
            };
            auto markUsed = [&](uint8_t a, uint8_t b)
            {
                radarUsed[a] = Radar[a].Time;
                radarUsed[b] = Radar[b].Time;
            };

            // X
            const uint8_t xl = backward ? RadarRe : RadarLi;
            const uint8_t xh = backward ? RadarLi : RadarRe;
            if (isFresh(xl, xh))
            {
                AxisMeasSet mx = radarAxisMeasurements(Radar[xl], Radar[xh],
                                                       Radar.giveAge(xl), Radar.giveAge(xh),
                                                       feld_x, 0.0f, 0.0f);
                for (uint8_t i = 0; i < mx.n; i++)
                    if (fusionUpdate(filtX, mx.m[i], tiltFactor, current_time_ms))
                        lastvaliddata_Radar_X = 0;
                markUsed(xl, xh);
            }

            // Tor-Offset aus der GEFILTERTEN X-Position (ruhiger als Rohradar)
            const float sigmaX = sqrtf(filtX.P);
            const bool  xFallback = (sigmaX > FUS_LOST_SIGMA);
            float goalSure = 1.0f;
            const float goalOff = goalOffset(xFallback ? feld_x / 2.0f : filtX.x, goalSure);

            if (xFallback)
                goalSure = min(goalSure, 0.5f);
            else if (sigmaX > POS_GOAL_EDGE_CM)
                goalSure = min(goalSure, (float)(POS_GOAL_EDGE_CM / sigmaX)); // X unsicher -> Tor/Wand unsicher

            Position.AtGoal = (goalOff > 0.5f);

            // Y
            const uint8_t yl = backward ? RadarVo : RadarHi;
            const uint8_t yh = backward ? RadarHi : RadarVo;
            if (isFresh(yl, yh))
            {
                AxisMeasSet my = radarAxisMeasurements(Radar[yl], Radar[yh],
                                                       Radar.giveAge(yl), Radar.giveAge(yh),
                                                       feld_y, goalOff, goalOff);
                const float goalFactor = POS_PLAUS_GOAL_EDGE + (1.0f - POS_PLAUS_GOAL_EDGE) * goalSure;
                for (uint8_t i = 0; i < my.n; i++)
                {
                    my.m[i].cert *= goalFactor;
                    if (fusionUpdate(filtY, my.m[i], tiltFactor, current_time_ms))
                        lastvaliddata_Radar_Y = 0;
                }
                markUsed(yl, yh);
            }
        }
    }

    // ---- Tuning-Hilfe: wie falsch ist FUS_RADAR_LATENCY_MS? ----------------
    // Bei Fahrt mit v > 30 cm/s ist Innovation = -v * (Latenz_echt - Latenz_angenommen).
    // Positiver Wert in ms -> FUS_RADAR_LATENCY_MS um diesen Wert ERHOEHEN (Mittelwert ueber Zeit).
    if (filtX.accepted && fabsf(vx) > 30.0f) latEstX += 0.05f * ((-filtX.innov / vx) * 1000.0f - latEstX);
    if (filtY.accepted && fabsf(vy) > 30.0f) latEstY += 0.05f * ((-filtY.innov / vy) * 1000.0f - latEstY);

    // ---- Ausgabe --------------------------------------------------------
    const float sx = sqrtf(filtX.P);
    const float sy = sqrtf(filtY.P);

    Position.X = (sx > FUS_LOST_SIGMA) ? -1.0f : filtX.x;
    Position.Y = (sy > FUS_LOST_SIGMA) ? -1.0f : filtY.x;

    Position.XValid = (sx <= FUS_VALID_SIGMA);
    Position.YValid = (sy <= FUS_VALID_SIGMA);
    Position.Certainty = (Position.XValid && Position.YValid)
                         ? 1.0f / (1.0f + 0.3f * max(sx, sy))
                         : 0.0f;

    return Position;
}

void systemlib::calibRadar()
{
    #if SYS_EN_RADAR
    Radar.calib();
    #endif
}

/* -------------- SwitchBoard (TCA9534 0x26 / 0x27) -------------- */
// Beide Expander sind reine Eingaenge (Power-Up-Default), daher kein Setup noetig.
static bool readTCA(uint8_t addr, uint8_t &out)
{
    I2C_SW.beginTransmission(addr);
    I2C_SW.write(0x00); // Input-Port-Register
    if (I2C_SW.endTransmission() != 0)
        return false;
    if (I2C_SW.requestFrom((int)addr, 1) != 1)
        return false;
    out = I2C_SW.read();
    return true;
}

void systemlib::readSwitchboard(void)
{
#if SYS_EN_SWITCHBOARD
    static uint32_t lastMs = 0;
    static uint8_t fails = 0;
    static uint8_t swByte = 0, btnByte = 0;
    const uint32_t now = millis();
    if (lastMs != 0 && (uint32_t)(now - lastMs) < SW_READ_PERIOD_MS)
        return;
    lastMs = now ? now : 1;

    // SensorGuard hat das SwitchBoard abgeschaltet: nicht mehr lesen, als "ungueltig" melden.
    // ACHTUNG: Der Teensy stoppt die Motoren bei ungueltigem SwitchBoard (SW_FAILSAFE_KILL) -- das ist
    // der bisherige Kill-Schalter-Schutz und unabhaengig vom SensorGuard.
    if (!gSW.allow()) {
        datasync.SW_Bits = (int32_t)swByte | ((int32_t)btnByte << 8);
        return;
    }

    uint8_t a = swByte, b = btnByte;
    gSW.begin();
    const bool okA = readTCA(SW_SWITCH_ADDRESS, a);
    const bool okB = readTCA(SW_BUTTON_ADDRESS, b);
    gSW.end(okA && okB);
    if (okA && okB) {
        fails = 0;
        swByte = a;
        btnByte = b;
    } else if (fails < 255) {
        fails++; // letzte gueltigen Bytes bleiben stehen, bis SW_FAIL_LIMIT erreicht ist
    }
    const bool valid = fails < SW_FAIL_LIMIT;
    datasync.SW_Bits = (int32_t)swByte | ((int32_t)btnByte << 8) | (valid ? (1 << 16) : 0);
#endif
}

/* -------------- BNO -------------- */
void systemlib::calibBNO(void)
{
    BNO_calibration = BNO_eulerZ;
}

#ifndef BNO_MIN_PERIOD_US
#define BNO_MIN_PERIOD_US 5000 // 0 = bei jedem Durchlauf lesen (altes Verhalten)
#endif

void systemlib::readBNO(void)
{
    #if SYS_EN_BNO
    if (!gBNO.allow()) {
        // Vom SensorGuard abgeschaltet: nicht anfassen. Beim Wiederanlauf wird neu geprueft + init().
        _bnoReady = false;
    } else {
        gBNO.begin();
        bool didInit = false;
        // BNO055 kann nach dem Einschalten spaeter bereit sein als der ESP32.
        // Solange er nicht nachweislich antwortet, regelmaessig nachsehen und dann init() wiederholen.
        static uint32_t lastTry  = 0;
        if (!_bnoReady && millis() - lastTry >= 500) {
            lastTry = millis();
            I2C_BNO.beginTransmission(BNO_ADDRESS);
            I2C_BNO.write(REG_CHIP_ID);
            if (I2C_BNO.endTransmission() == 0 &&
                I2C_BNO.requestFrom((int)BNO_ADDRESS, 1) == 1 &&
                I2C_BNO.read() == BNO055_CHIP_ID) {
                BNO.init();        // dauert bei antwortendem Sensor nur ~50 ms
                _bnoReady = true;
                didInit = true;
            }
        }
        // Fusion laeuft intern mit 100 Hz (10 ms). Haeufigeres Lesen liefert denselben Wert und
        // belegt nur den I2C-Bus (BNO055 mit Clock-Stretching). Daher hoechstens alle BNO_MIN_PERIOD_US.
        static uint32_t lastReadUs = 0;
        if (_bnoReady && (uint32_t)(micros() - lastReadUs) >= BNO_MIN_PERIOD_US) {
            lastReadUs = micros();
            BNO_eulerZ = BNO.eulHeading();
        }
        gBNO.end(_bnoReady, didInit); // init() dauert ~50 ms: bei setup=true zaehlt nur ok, nicht die Dauer
    }
    #endif
    BNO_OrbitDir = Util.AMap(BNO_eulerZ - BNO_calibration);
}