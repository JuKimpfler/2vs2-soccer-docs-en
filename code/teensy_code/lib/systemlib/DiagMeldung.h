#pragma once
#include <stdint.h>

/// Entprellt eine Stoerung und entscheidet, wann sie (wieder) gemeldet wird.
/// `maske` ist ein Bitfeld der betroffenen Teile, 0 = alles in Ordnung.
/// Kein Arduino-Code, damit die Logik auch auf dem PC pruefbar ist.
class DiagMeldung
{
public:
    enum Ergebnis : uint8_t
    {
        NICHTS,    // nichts zu melden
        MELDEN,    // neu, geaendert oder Wiederholung faellig
        WIEDER_OK, // war gemeldet, ist jetzt weg
    };

    Ergebnis pruefe(uint8_t maske, uint32_t nowMs, uint32_t entprellMs, uint32_t wiederholMs)
    {
        if (maske != _kandidat)
        {
            _kandidat = maske;
            _seitMs = nowMs;
        }
        if (_kandidat != _gemeldet && (uint32_t)(nowMs - _seitMs) >= entprellMs)
        {
            _gemeldet = _kandidat;
            _letzteMs = nowMs;
            return _gemeldet ? MELDEN : WIEDER_OK;
        }
        if (_gemeldet && (uint32_t)(nowMs - _letzteMs) >= wiederholMs)
        {
            _letzteMs = nowMs;
            return MELDEN;
        }
        return NICHTS;
    }

    uint8_t gemeldet() const { return _gemeldet; }

private:
    uint8_t _kandidat = 0;
    uint8_t _gemeldet = 0;
    uint32_t _seitMs = 0;
    uint32_t _letzteMs = 0;
};
