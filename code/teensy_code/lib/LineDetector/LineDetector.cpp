#include "LineDetector.h"

static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static inline float wrap180(float a)
{
    a = fmodf(a + 180.0f, 360.0f);
    if (a < 0) a += 360.0f;
    return a - 180.0f;
}

LineDetector::LineDetector()
{
    buildGeometry();
    reset(false);
}

void LineDetector::buildGeometry()
{
    const float DEG = 0.017453292519943295f;
    for (uint8_t i = 0; i < N; i++)
    {
        const float a = wrap180(i * 7.5f);            // 0 = oben, CW
        sinT_[i] = sinf(a * DEG);
        cosT_[i] = cosf(a * DEG);
        float r = 1.0f;
        if (i <= 2 || i >= 46)                        // eingedellte Frontsensoren auf einer Sehne
            r = LINE_FRONT_CHORD / cosT_[i];
        px_[i] = r * sinT_[i];
        py_[i] = r * cosT_[i];
    }
}

void LineDetector::setGeometry(const float (&x)[N], const float (&y)[N])
{
    for (uint8_t i = 0; i < N; i++) { px_[i] = x[i]; py_[i] = y[i]; }
}

void LineDetector::reset(bool keepPeak)
{
    calibrated_ = false;
    initCount_ = 0;
    haveLast_ = false;
    mass_ = 0;
    if (!keepPeak) peak_ = LINE_PEAK_INIT_MV;
    for (uint8_t i = 0; i < N; i++)
    {
        mean_[i] = 0; m2_[i] = 0; floor_[i] = 0; minC_[i] = LINE_MIN_CONTRAST_MV;
        state_[i] = false; deb_[i] = 0; iso_[i] = 0; c_[i] = 0;
    }
    const float keepAngle = res_.angle;
    res_ = LineResult();
    res_.angle = keepAngle;
}

void LineDetector::initStep(const uint16_t *v, uint32_t nowUs)
{
    if (initCount_ == 0) initStartUs_ = nowUs;
    initCount_++;
    for (uint8_t i = 0; i < N; i++)                    // Welford: Mittelwert und Varianz
    {
        const float x = v[i];
        const float d = x - mean_[i];
        mean_[i] += d / initCount_;
        m2_[i] += d * (x - mean_[i]);
    }
    if (initCount_ >= LINE_INIT_MIN_SAMPLES && (uint32_t)(nowUs - initStartUs_) >= (uint32_t)LINE_INIT_MS * 1000u)
    {
        for (uint8_t i = 0; i < N; i++)
        {
            const float sigma = sqrtf(m2_[i] / (initCount_ - 1));
            floor_[i] = mean_[i];
            const float mc = LINE_NOISE_K * sigma;
            minC_[i] = mc > LINE_MIN_CONTRAST_MV ? mc : LINE_MIN_CONTRAST_MV;
        }
        calibrated_ = true;
    }
}

void LineDetector::update(const uint16_t *v, uint32_t nowUs)
{
    float dt = 0.001f;
    if (haveLast_) dt = clampf((uint32_t)(nowUs - lastUs_) * 1e-6f, 1e-4f, 0.05f);
    lastUs_ = nowUs;
    haveLast_ = true;

    if (!calibrated_)
    {
        initStep(v, nowUs);
        return;                                        // waehrend der Kalibrierung: keine Linie
    }

    /* 1) Sensorzustand mit dynamischer Schwelle, Hysterese und Entprellung */
    for (uint8_t i = 0; i < N; i++)
    {
        const float contrast = (float)v[i] - floor_[i];
        const float mc = minC_[i];
        const float pe = peak_ > 2.5f * mc ? peak_ : 2.5f * mc;       // nie empfindlicher als das Rauschen erlaubt
        const float on = LINE_FRAC_ON * pe > mc ? LINE_FRAC_ON * pe : mc;
        const float off = LINE_FRAC_OFF * pe > 0.6f * mc ? LINE_FRAC_OFF * pe : 0.6f * mc;
        c_[i] = clampf(contrast / pe, 0.0f, 1.0f);

        const bool cand = state_[i] ? (contrast > off) : (contrast > on);
        if (cand == state_[i]) deb_[i] = 0;
        else if (++deb_[i] >= (state_[i] ? LINE_DEBOUNCE_OFF : LINE_DEBOUNCE_ON))
        {
            state_[i] = cand;
            deb_[i] = 0;
        }

        /* Boden nachfuehren, solange der Sensor nicht angesprochen hat. Knapp unter der Schwelle
           (Linienrand oder Untergrund-Sprung?) nur sehr langsam, damit ein Linienrand den Boden nicht anhebt */
        if (!state_[i])
        {
            const float tau = (float)v[i] < floor_[i]  ? LINE_FLOOR_TAU_DOWN_S
                            : contrast < 0.5f * on     ? LINE_FLOOR_TAU_UP_S
                                                       : LINE_FLOOR_TAU_SUSPECT_S;
            floor_[i] += ((float)v[i] - floor_[i]) * clampf(dt / tau, 0.0f, 1.0f);
        }
    }

    /* 2) einzelne Sensoren ohne aktiven Nachbarn: Linienkontrast lernen ausschliessen,
          bei Dauer-"an" Boden neu lernen (Verschmutzung, Schatten, defekter Sensor) */
    bool clusterSeen = false;
    float clusterMax = 0.0f;
    for (uint8_t i = 0; i < N; i++)
    {
        if (!state_[i]) { iso_[i] = 0; continue; }
        const bool nb = state_[(i + N - 1) % N] || state_[(i + 1) % N];
        if (nb)
        {
            iso_[i] = 0;
            clusterSeen = true;
            const float cm = (float)v[i] - floor_[i];
            if (cm > clusterMax) clusterMax = cm;
        }
        else
        {
            iso_[i] += dt;
            if (iso_[i] > LINE_STUCK_S)
            {
                floor_[i] = v[i];
                state_[i] = false;
                iso_[i] = 0;
            }
        }
    }

    /* 2b) fast der ganze Ring "an" laenger als LINE_STUCK_S: keine Linie, sondern der Untergrund
           (Licht, Wechsel der Matte, Roboter hochgehoben) -> Boden aller Sensoren neu lernen */
    {
        uint8_t cnt = 0;
        for (uint8_t i = 0; i < N; i++) cnt += state_[i];
        if (cnt >= LINE_MASS_COUNT)
        {
            mass_ += dt;
            if (mass_ > LINE_STUCK_S)
            {
                for (uint8_t i = 0; i < N; i++) { floor_[i] = v[i]; state_[i] = false; deb_[i] = 0; iso_[i] = 0; }
                mass_ = 0;
            }
        }
        else mass_ = 0;
    }

    /* 3) Linienkontrast: schnell hoch auf das, was ein Linien-Cluster zeigt, langsam zurueck */
    if (clusterSeen)
    {
        if (clusterMax > peak_)
            peak_ += (clampf(clusterMax, 0.0f, LINE_PEAK_MAX_MV) - peak_) * clampf(dt / LINE_PEAK_ATTACK_S, 0.0f, 1.0f);
    }
    else if (peak_ > LINE_PEAK_INIT_MV)
    {
        peak_ -= (peak_ - LINE_PEAK_INIT_MV) * clampf(dt / LINE_PEAK_DECAY_S, 0.0f, 1.0f);
    }

    evaluate();
}

void LineDetector::evaluate()
{
    uint8_t n = 0;
    float sx = 0, sy = 0;
    for (uint8_t i = 0; i < N; i++)
    {
        if (!state_[i]) continue;
        n++;
        const float w = c_[i] < LINE_FRAC_OFF ? LINE_FRAC_OFF : c_[i];  // weiche Abdeckung als Gewicht
        sx += w * sinT_[i];
        sy += w * cosT_[i];
    }
    res_.count = n;
    res_.present = n > 0;
    if (n == 0) { res_.depth = 0.0f; return; }
    if (n == N) { res_.depth = 1.0f; return; }              // ganzer Ring "an": Winkel unbestimmt, letzten halten

    const float len2 = sx * sx + sy * sy;
    if (len2 < 1e-6f) { res_.depth = 0.5f; return; }       // symmetrisch: Winkel unbestimmt, letzten halten
    const float len = sqrtf(len2);
    const float ux = sx / len, uy = sy / len;              // Richtung zur Linie

    float ang = atan2f(sx, sy) * 57.29577951308232f;
#if !LINE_ANGLE_TO_LINE
    ang += 180.0f;
#endif
    res_.angle = wrap180(ang);

    /* Linienabstand d aus den echten Sensorpositionen: Mitte zwischen kleinster Projektion
       eines angesprochenen und groesster Projektion eines freien Sensors laengs u */
    float pc = 1e9f, pu = -1e9f;
    for (uint8_t i = 0; i < N; i++)
    {
        const float p = px_[i] * ux + py_[i] * uy;
        if (state_[i]) { if (p < pc) pc = p; }
        else           { if (p > pu) pu = p; }
    }
    const float d = pu < -1e8f ? pc : 0.5f * (pc + pu);
    res_.depth = clampf((1.0f - d) * 0.5f, 0.0f, 1.0f);
}
