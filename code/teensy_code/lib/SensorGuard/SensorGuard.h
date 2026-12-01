/**
 * SensorGuard.h  --  haengende / fehlende SENSOREN bei zu langem Zyklus automatisch abschalten
 * ----------------------------------------------------------------------------------------
 * Gleiche Datei auf Teensy und ESP32 (nur Arduino.h noetig, keine Abhaengigkeiten).
 *
 * PROBLEM
 *   Ein nicht angeschlossener oder haengender Sensor (Radar, BNO055, IR-Ring, I2C-Expander, ...)
 *   laesst einen Bus-Zugriff laenger dauern (Timeout, blockierende Neu-Einrichtung). Dadurch wird
 *   der GANZE Zyklus lang, und der Regler rechnet mit zu grossem dt.
 *
 * LOESUNG
 *   Jeder Sensor bekommt einen eigenen SensorGuard. Der Zugriff wird zeitlich vermessen:
 *
 *       if (g.allow()) {            // false, solange der Sensor abgeschaltet ist
 *           g.begin();
 *           bool ok = sensor.read();
 *           g.end(ok);              // misst die Dauer
 *       } else { ...Ersatzwerte...; }
 *
 *   Am Ende jedes Zyklus meldet man die Zykluszeit an den SensorGuardHub (endCycle()). Der Hub
 *   loest NUR DANN aus, wenn der Zyklus laenger als warnUs war:
 *     1. Hat ein Sensor sein eigenes Zeitbudget ueberschritten -> der bekommt einen Strike.
 *     2. Hat keiner sein Budget ueberschritten, bekommt der Sensor mit dem groessten Zeitanteil
 *        einen Strike, sofern er >= 25 % des Zyklus gebraucht hat (Verdacht).
 *     3. Ein normaler, schneller Zugriff setzt die Strikes des Sensors auf 0 zurueck.
 *   Nach `strikes` Strikes in Folge gilt NUR DIESER Sensor als abgeschaltet (allow() == false).
 *   Alle anderen laufen weiter (z.B. von 4 Radarsensoren nur der nicht gefundene).
 *
 * WIEDERANLAUF
 *   Ein abgeschalteter Sensor wird im Abstand retryMs, danach verdoppelt bis retryMaxMs, EINMAL
 *   erneut versucht (allow() liefert dann true). Klappt der Versuch (ok == true und schnell,
 *   bzw. bei setup == true nur ok), ist der Sensor wieder aktiv. Ein Versuch an einem
 *   weiterhin fehlenden Sensor kostet Zeit (Bus-Timeout): deshalb der wachsende Abstand und
 *   SensorGuardHub::setProbesAllowed(false), um Versuche waehrend des Spiels ganz zu sperren.
 *
 * WAS DAS NICHT TUT
 *   Es greift nie in Motoren ein. Es schaltet nur die Auswertung von Sensoren ab; die
 *   Anwendung entscheidet, welche Ersatzwerte sie dann nutzt.
 *   Es erkennt nur Sensoren, die ZEIT kosten (Bus-Timeout, blockierende Einrichtung). Ein Sensor,
 *   der sofort Muell liefert (z.B. SPI-ADC ohne Platine), ist damit nicht zu erkennen.
 */
#pragma once

#include <Arduino.h>
#include <stdint.h>

class SensorGuardHub;

class SensorGuard
{
public:
    explicit SensorGuard(const char *name = "?", uint32_t budgetUs = 2000, uint8_t strikes = 3,
                         uint32_t retryMs = 2000, uint32_t retryMaxMs = 30000)
        : _name(name), _budgetUs(budgetUs), _needed(strikes ? strikes : 1), _retryMs(retryMs),
          _retryMaxMs(retryMaxMs), _backoff(retryMs)
    {
    }

    void configure(const char *name, uint32_t budgetUs, uint8_t strikes = 3,
                   uint32_t retryMs = 2000, uint32_t retryMaxMs = 30000)
    {
        _name = name;
        _budgetUs = budgetUs;
        _needed = strikes ? strikes : 1;
        _retryMs = retryMs;
        _retryMaxMs = retryMaxMs;
        _backoff = retryMs;
    }

    /// Darf der Sensor jetzt angesprochen werden? Aktiv: immer. Abgeschaltet: nur, wenn ein
    /// Wiederanlauf-Versuch faellig ist (und Versuche erlaubt sind).
    bool allow()
    {
        if (!_disabled)
            return true;
        if (!SensorGuard::probesAllowed())
            return false;
        return (int32_t)(millis() - _nextProbeMs) >= 0;
    }

    /// Zugriff beginnt.
    void begin()
    {
        _t0 = micros();
        _inCall = true;
    }

    /**
     * Zugriff beendet.
     * @param ok     Zugriff war erfolgreich (Sensor hat geantwortet)
     * @param setup  true = blockierende Einrichtung: Dauer wird nicht bewertet, aber ein
     *               Fehlschlag (ok == false) schaltet den Sensor sofort ab.
     */
    void end(bool ok = true, bool setup = false)
    {
        if (!_inCall)
            return;
        _inCall = false;
        const uint32_t dur = micros() - _t0;
        _lastUs = dur;
        _durCycle += dur;
        _ranCycle = true;
        if (dur > _maxUs)
            _maxUs = dur;

        if (_disabled)
        { // das war ein Wiederanlauf-Versuch
            if (ok && (setup || dur <= _budgetUs))
                _enable();
            else
                _scheduleProbe();
            return;
        }
        if (!setup && dur > _budgetUs)
            _overCycle = true;
        if (!ok && setup)
            disable(); // Einrichtung fehlgeschlagen: Sensor fehlt
    }

    /// Sofort abschalten (z.B. wenn begin() beim Hochfahren keinen Sensor findet).
    void disable()
    {
        if (_disabled)
            return;
        _disabled = true;
        _disabledCount++;
        _scheduleProbe();
    }

    bool active() const { return !_disabled; }
    bool disabled() const { return _disabled; }
    const char *name() const { return _name; }
    uint32_t lastUs() const { return _lastUs; }
    uint32_t maxUs() const { return _maxUs; }
    uint32_t budgetUs() const { return _budgetUs; }
    uint16_t disabledCount() const { return _disabledCount; }
    uint16_t strikeTotal() const { return _strikeTotal; }

    /// Versuche zum Wiederanlauf global sperren (z.B. waehrend des Spiels). Gilt fuer alle Guards.
    static bool &probesAllowed()
    {
        static bool v = true;
        return v;
    }

private:
    friend class SensorGuardHub;

    const char *_name;
    uint32_t _budgetUs;
    uint8_t _needed;
    uint32_t _retryMs, _retryMaxMs, _backoff;

    bool _disabled = false;
    bool _inCall = false;
    bool _ranCycle = false;   // in diesem Zyklus angesprochen
    bool _overCycle = false;  // dabei Budget ueberschritten
    bool _logged = false;     // letzter dem Log gemeldeter Zustand (disabled)
    uint8_t _strikes = 0;
    uint8_t _bit = 0;
    uint32_t _t0 = 0, _lastUs = 0, _maxUs = 0, _durCycle = 0;
    uint32_t _nextProbeMs = 0, _recoveredMs = 0;
    uint16_t _disabledCount = 0, _strikeTotal = 0;

    void _scheduleProbe()
    {
        _nextProbeMs = millis() + _backoff;
        _backoff = (_backoff * 2 > _retryMaxMs) ? _retryMaxMs : _backoff * 2;
    }

    void _enable()
    {
        _disabled = false;
        _strikes = 0;
        _recoveredMs = millis();
    }

    void _strike()
    {
        _strikeTotal++;
        if (++_strikes >= _needed)
            disable();
    }

    void _good(uint32_t nowMs)
    {
        _strikes = 0;
        // Erst nach 10 s Ruhe wieder den kurzen Wiederanlauf-Abstand erlauben (kein Flattern)
        if (_backoff != _retryMs && (nowMs - _recoveredMs) > 10000u)
            _backoff = _retryMs;
    }

    void _newCycle()
    {
        _ranCycle = false;
        _overCycle = false;
        _durCycle = 0;
    }
};

class SensorGuardHub
{
public:
    static const uint8_t MAX_GUARDS = 12;

    /// warnUs: Zyklus laenger als das loest die Suche nach dem Verursacher aus.
    explicit SensorGuardHub(uint32_t warnUs = 10000) : _warnUs(warnUs) {}

    void setWarnUs(uint32_t us) { _warnUs = us; }
    void setLog(Print *p) { _log = p; }
    static void setProbesAllowed(bool on) { SensorGuard::probesAllowed() = on; }

    /// Guard anmelden. bit = Position im Abschalt-Bitfeld (0..31), siehe mask().
    bool add(SensorGuard &g, uint8_t bit)
    {
        if (_n >= MAX_GUARDS || bit > 31)
            return false;
        g._bit = bit;
        _g[_n++] = &g;
        return true;
    }

    /// Bitfeld: Bit gesetzt = Sensor abgeschaltet.
    uint32_t mask() const
    {
        uint32_t m = 0;
        for (uint8_t i = 0; i < _n; i++)
            if (_g[i]->_disabled)
                m |= (1UL << _g[i]->_bit);
        return m;
    }

    /// Einmal je Zyklus mit der Dauer des gerade abgeschlossenen Zyklus [us] aufrufen.
    void endCycle(uint32_t cycleUs)
    {
        const uint32_t now = millis();
        const bool longCycle = cycleUs > _warnUs;

        SensorGuard *worst = nullptr;
        uint32_t worstDur = 0;
        bool anyOver = false;

        for (uint8_t i = 0; i < _n; i++)
        {
            SensorGuard *g = _g[i];
            if (!g->_disabled && g->_ranCycle)
            {
                if (g->_overCycle)
                {
                    anyOver = true;
                    if (longCycle)
                        g->_strike();
                }
                else
                {
                    g->_good(now);
                }
                if (g->_durCycle > worstDur)
                {
                    worstDur = g->_durCycle;
                    worst = g;
                }
            }
        }

        // Kein Sensor hat sein Budget gerissen, der Zyklus war trotzdem lang: Hauptverdaechtigen belasten
        if (longCycle && !anyOver && worst && !worst->_disabled && worstDur >= cycleUs / 4)
            worst->_strike();

        for (uint8_t i = 0; i < _n; i++)
        {
            SensorGuard *g = _g[i];
            if (_log && g->_disabled != g->_logged)
            {
                _log->print(g->_disabled ? "[SensorGuard] AUS: " : "[SensorGuard] wieder AN: ");
                _log->print(g->_name);
                if (g->_disabled)
                {
                    _log->print(" (max ");
                    _log->print(g->_maxUs);
                    _log->print(" us, Budget ");
                    _log->print(g->_budgetUs);
                    _log->print(" us)");
                }
                _log->println();
            }
            g->_logged = g->_disabled;
            g->_newCycle();
        }
    }

    /// Kurzstatus der abgeschalteten Sensoren, z.B. "AUS: Radar0 IR" (oder "alle aktiv").
    void printStatus(Print &out) const
    {
        bool any = false;
        for (uint8_t i = 0; i < _n; i++)
        {
            if (!_g[i]->_disabled)
                continue;
            out.print(any ? " " : "AUS: ");
            out.print(_g[i]->_name);
            any = true;
        }
        if (!any)
            out.print("alle aktiv");
    }

    uint8_t count() const { return _n; }
    SensorGuard *at(uint8_t i) const { return i < _n ? _g[i] : nullptr; }

private:
    SensorGuard *_g[MAX_GUARDS] = {};
    uint8_t _n = 0;
    uint32_t _warnUs;
    Print *_log = nullptr;
};
