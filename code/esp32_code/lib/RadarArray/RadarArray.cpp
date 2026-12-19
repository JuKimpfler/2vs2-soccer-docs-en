/**
 * RadarArray.cpp  —  Implementierung, siehe RadarArray.h fuer die Doku.
 */

#include "RadarArray.h"

RadarArray::RadarArray()
{
    // Abstimmung auf eine gerade Holzwand bis 2,5 m, Werte siehe params.h.
    config.startMm             = RADAR_START_MM;
    config.endMm               = RADAR_END_MM;   // > 2500, damit die Wand nicht auf der Bereichskante liegt
    config.maxProfile          = XM125D_PROFILE3;            // laengste Pulse = groesste Reichweite
    config.thresholdMethod     = XM125D_THRESHOLD_CFAR;      // adaptiv, unabhaengig von der Umgebung
    config.thresholdSensitivity = RADAR_THRESHOLD_SENSITIVITY;
    config.signalQuality       = RADAR_SIGNAL_QUALITY;
    config.peakSorting         = XM125D_SORT_FARTHEST;
    // PLANAR: bei einer flaechigen Wand faellt die Echo-Amplitude langsamer mit der
    // Distanz als bei einem punktfoermigen Reflektor. Ohne diese Angabe setzt der
    // Detektor die Schwelle am Bereichsende zu hoch an und die Wand faellt raus.
    config.reflectorShape      = XM125D_REFLECTOR_PLANAR;
    config.closeRangeLeakageCancellation = false; // sauberer Nahbereich ab startMm

    static const char *const names[4] = {"Radar0", "Radar1", "Radar2", "Radar3"};
    for (uint8_t i = 0; i < RADAR_NUM_SENSORS; i++)
        _guard[i].configure(names[i < 4 ? i : 3], SG_BUDGET_RADAR_US, 3, SG_RETRY_MS, SG_RETRY_MAX_MS);
}

float RadarArray::filterRadar(int sensorIndex, float rawValue, unsigned long nowMs) {
  static float pos[4] = {0, 0, 0, 0};
  static float vel[4] = {0, 0, 0, 0};
  static unsigned long lastTime[4] = {0, 0, 0, 0};
  static bool initialized[4] = {false, false, false, false};
  static int rejectCount[4] = {0, 0, 0, 0};

  if (!initialized[sensorIndex]) {
    pos[sensorIndex] = rawValue;
    lastTime[sensorIndex] = nowMs;
    initialized[sensorIndex] = true;
    return rawValue;
  }

  float dt = (nowMs - lastTime[sensorIndex]) / 1000.0f;
  if (dt <= 0.0f || dt > 0.5f) {
    lastTime[sensorIndex] = nowMs;
    return pos[sensorIndex];
  }
  lastTime[sensorIndex] = nowMs;

  const float maxSpeedMM = 3000; // ~1.266 m/s in mm/s

  // 1. Vorhersage
  float predictedPos = pos[sensorIndex] + vel[sensorIndex] * dt;

  // 2. Erlaubte Änderung: Physikalische Strecke + 10mm Puffer für 4mm Rauschen
  float maxAllowedChange = (maxSpeedMM * dt * 1.15f) + 10.0f;

  // 3. Ausreißer-Prüfung
  float diff = rawValue - predictedPos;
  
  if (fabs(diff) > maxAllowedChange) {
    rejectCount[sensorIndex]++;
    
    if (rejectCount[sensorIndex] < 10) { 
      // Ausreißer verworfen -> Vorhersage beibehalten
      rawValue = predictedPos;
    } else {
      // Bei anhaltender Abweichung kontrolliert annähern (kein Sprung)
      rawValue = predictedPos + (diff > 0 ? maxAllowedChange : -maxAllowedChange);
      vel[sensorIndex] = 0.0f;
    }
  } else {
    rejectCount[sensorIndex] = 0;
  }

  // 4. Alpha-Beta Glättung
  // Wegen des geringen Rauschens vertrauen wir dem Messwert stark (Alpha = 0.8)
  const float alpha = 0.8f;
  const float beta = 0.1f;

  float residual = rawValue - predictedPos;
  pos[sensorIndex] = predictedPos + alpha * residual;
  vel[sensorIndex] = vel[sensorIndex] + (beta / dt) * residual;

  // Geschwindigkeitsbegrenzung gegen Aufschaukeln
  if (vel[sensorIndex] > maxSpeedMM)  vel[sensorIndex] = maxSpeedMM;
  if (vel[sensorIndex] < -maxSpeedMM) vel[sensorIndex] = -maxSpeedMM;

  return pos[sensorIndex];
}

/* -------------- System Worker -------------- */

uint8_t RadarArray::begin(TwoWire &wire)
{
    _wire = &wire;

    // KEINE seriellen Ausgaben (Serial/USB-CDC) auf dem ESP32-S3 XIAO: das
    // Programm laeuft sonst erst los, wenn am PC ein serieller Monitor offen
    // ist -- im Spiel nie der Fall. Diagnose laeuft ueber den Link zum Teensy
    // (Radar_Con / Radar_Dist im PDS).

    // Anlauf: EINE gemeinsame Wartezeit fuer alle Sensoren, bis jeder seine
    // Adresse quittiert (oder RADAR_BOOT_WAIT_MS um ist). Frueher wartete
    // jeder fehlende Sensor einzeln 1,5 s (wakeUp) -> 4 fehlende = 6 s Start.
    const uint32_t bootStart = millis();
    while (millis() - bootStart < RADAR_BOOT_WAIT_MS)
    {
        bool all = true;
        for (uint8_t i = 0; i < RADAR_NUM_SENSORS && all; i++)
            all = _probe(RADAR_SENSOR_ADDRS[i]);
        if (all)
            break;
        XM125Base::idleWait(20); // Link zum Teensy wird dabei weiter bedient
    }

    uint8_t ok = 0;
    for (uint8_t i = 0; i < RADAR_NUM_SENSORS; i++)
    {
        _sensors[i].configure(RADAR_SENSOR_ADDRS[i], RADAR_WAKE_PIN, RADAR_INT_PIN);
        _ready[i]       = _setupSens(i);
        _lastSetupMs[i] = millis();
        if (_ready[i])
            ok++;
        else
            _guard[i].disable(); // nicht gefunden: abgeschaltet, Wiederanlauf nur gedrosselt (Backoff)
    }

    _startRound(); // erste Messung laeuft schon, waehrend der Rest hochfaehrt
    return ok;
}

void RadarArray::update(void)
{
    // Nicht blockierend: hier wird nie auf ein Messergebnis gewartet.
    // Je Aufruf wird bei jedem laufenden Sensor genau einmal nachgesehen
    // (isMeasuring() = hoechstens ein Registerlesezugriff). Sobald die Runde
    // komplett ist, startet sofort die naechste -- bei allen Sensoren
    // gleichzeitig, siehe _startRound().
    bool roundRunning = false;

    for (uint8_t i = 0; i < RADAR_NUM_SENSORS; i++)
    {
        if (_guard[i].disabled())
        {
            _markDead(i); // SensorGuard hat ihn abgeschaltet: nicht mehr anfassen
            continue;
        }

        if (!_pending[i])
            continue;

        _guard[i].begin();
        if (_sensors[i].isMeasuring())
        {
            _guard[i].end();
            roundRunning = true;
            continue;
        }

        _pending[i] = false;
        if (_sensors[i].hasResult())
            _takeResult(i);
        else
            _measureFailed(i);
        _guard[i].end();
    }

    if (!roundRunning)
        _startRound();
}

void RadarArray::calib(void)
{
    for (uint8_t i = 0; i < RADAR_NUM_SENSORS; i++)
    {
        if (_guard[i].disabled())
            continue; // abgeschalteter Sensor: sonst blockiert die Kalibrierung ~1 s auf einem fehlenden Geraet
        _sensors[i].config = config;
        _ready[i] = _sensors[i].applyConfigAndCalibrate();
        _data[i].isCon = _ready[i];
        _pending[i] = false;
    }

    _startRound();
}

/* -------------- Intern -------------- */

bool RadarArray::_setupSens(uint8_t idx)
{
    if (idx >= RADAR_NUM_SENSORS)
        return false;

    XM125Distance &radar = _sensors[idx];

    _data[idx].isCon = false;

    // Erst EIN Adress-Ping (~0,1 ms). Antwortet der Sensor nicht, sofort
    // aufgeben -- radar.begin() wuerde sonst bis zu 1,5 s (wakeUp) warten,
    // und das bei jedem Wiederanlauf-Versuch im laufenden loop(): der ESP
    // stand dann jedes Mal still und der Link zum Teensy riss ab.
    if (!_probe(RADAR_SENSOR_ADDRS[idx]))
        return false;

    if (!radar.begin(*_wire))
        return false;

    // Messbetrieb: nie auf ein Ergebnis warten, und pro Messung nur die Peaks
    // holen, die auch ausgewertet werden (jeder Peak = zwei Registerlesezugriffe).
    radar.setMeasureTimeout(RADAR_MEASURE_TIMEOUT_MS);
    radar.setMaxPeaksToFetch(RADAR_PEAKS_TO_FETCH);

    radar.config = config;

    if (!radar.applyConfigAndCalibrate())
    {
        uint16_t failedReg = radar.getLastFailedConfigRegister();
        if (failedReg != 0xFFFF)
        { /*-> I2C-Schreibfehler bei Register 0xfailedReg*/
        }
        return false;
    }

    _fails[idx]      = 0;
    _data[idx].isCon = true;
    return true;
}

void RadarArray::_startRound(void)
{
    // Alle Sensoren zusammen anstossen: startMeasurement() schreibt nur das
    // Kommando (< 1 ms), sie messen also praktisch zeitgleich und die Messdauer
    // faellt einmal fuer alle an statt einmal pro Sensor.
    for (uint8_t i = 0; i < RADAR_NUM_SENSORS; i++)
    {
        if (!_ready[i])
        {
            _retrySetup(i);
            continue;
        }

        _guard[i].begin();
        _pending[i] = _sensors[i].startMeasurement();
        _guard[i].end(_pending[i]);
        if (!_pending[i])
            _measureFailed(i);
    }
}

void RadarArray::_takeResult(uint8_t idx)
{
    _fails[idx] = 0;

    // Peak 0: bei peakSorting = FARTHEST das am weitesten entfernte Objekt.
    // Peaks == 0 (keine Wand erkannt) liefert Dist/Strenght = 0, damit kein
    // alter Wert stehen bleibt und "reagiert nicht" sichtbar wird.
    const XM125DistanceResult &res = _sensors[idx].getLastResult();
    _data[idx].Peaks    = res.numDistances;
    _data[idx].DistRaw  = (res.numDistances > 0) ? res.peakDistanceRaw[0] : 0;
    _data[idx].Dist     = _data[idx].DistRaw;
    // Filter nur mit echten Peaks fuettern: Nullen ("keine Wand") wuerden ihn
    // sonst Richtung 0 ziehen und die Rueckkehr der Wand um ~10 Zyklen verzoegern.
    if (res.numDistances > 0)
        _data[idx].Dist = filterRadar(idx, _data[idx].DistRaw, millis());
    _data[idx].Strenght = (res.numDistances > 0) ? res.peakStrength[0] : 0;
    _data[idx].isCon    = true;
    _data[idx].Time     = millis(); // Zeitstempel fuer die Altersbewertung, siehe giveAge()
}

void RadarArray::_measureFailed(uint8_t idx)
{
    _fails[idx]++;
    if (_fails[idx] < RADAR_MAX_CONSEC_FAILURES)
        return;

    // Sensor gilt als tot. Hier NICHT neu einrichten -- _setupSens() blockiert
    // bis zu ~2 s. Das uebernimmt _retrySetup() gedrosselt beim naechsten
    // Rundenstart.
    _fails[idx]      = 0;
    _ready[idx]      = false;
    _data[idx].isCon = false;
    // Letzte Messwerte nullen: eingefrorene Werte im PDS wirken sonst wie
    // lebende Daten ("es kommen Daten an"), obwohl der Sensor tot ist.
    _data[idx].Peaks    = 0;
    _data[idx].DistRaw  = 0;
    _data[idx].Dist     = 0;
    _data[idx].Strenght = 0;
}

void RadarArray::_retrySetup(uint8_t idx)
{
    // _setupSens() blockiert (wakeUp-Timeout + Kalibrierung, bis ~2 s).
    // Ein abgezogener Sensor wuerde damit jeden Zyklus ausbremsen, deshalb
    // hoechstens alle RADAR_REINIT_INTERVAL_MS ein Versuch.
    // Zusaetzlich entscheidet der SensorGuard: abgeschaltete Sensoren werden nur in wachsenden
    // Abstaenden (SG_RETRY_MS .. SG_RETRY_MAX_MS) versucht, nicht alle RADAR_REINIT_INTERVAL_MS.
    if (!_guard[idx].allow())
        return;
    if ((millis() - _lastSetupMs[idx]) < RADAR_REINIT_INTERVAL_MS)
        return;

    _lastSetupMs[idx] = millis();
    _guard[idx].begin();
    _ready[idx] = _setupSens(idx);
    _guard[idx].end(_ready[idx], true); // setup: Dauer egal, Fehlschlag schaltet den Sensor ab
}

bool RadarArray::_probe(uint8_t addr)
{
    _wire->beginTransmission(addr);
    return _wire->endTransmission() == 0;
}

void RadarArray::_markDead(uint8_t idx)
{
    _ready[idx]      = false;
    _pending[idx]    = false;
    _data[idx].isCon = false;
    _data[idx].Peaks    = 0;
    _data[idx].DistRaw  = 0;
    _data[idx].Dist     = 0;
    _data[idx].Strenght = 0;
}