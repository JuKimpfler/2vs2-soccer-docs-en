/*
 * SerialSync.h - Variablen (bool, int32, float) zwischen zwei Mikrocontrollern
 *                (Teensy <-> ESP32) per UART synchronisieren.
 *
 * Richtung pro Variable (aus Sicht des jeweiligen Geraets):
 *   SYNC_SEND    -> diese Seite besitzt die Variable und sendet Aenderungen
 *   SYNC_RECEIVE -> die Gegenseite besitzt sie, hier wird nur empfangen
 *   SYNC_BOTH    -> beide duerfen schreiben (beim Start gilt der Wert des Masters)
 *
 * ID und Typ muessen auf beiden Seiten gleich sein, die Richtung ist gespiegelt.
 * Beide Seiten senden alle 500 ms einen Heartbeat -> connected() zeigt die Verbindung.
 * Wiederanlauf: Sobald die Gegenseite (neu) auftaucht, werden alle eigenen Werte erneut
 * gesendet. Zusaetzlich werden SEND-Variablen alle REFRESH_MS wiederholt, damit verlorene
 * Pakete (Start, Stoerungen) sich selbst heilen, auch wenn sich der Wert nicht aendert.
 *
 * Paketformat (8 Byte): [0xAA][ID][TYP][4 Byte Wert LE][CRC8 ueber ID..Wert]
 * Das Format ist unveraendert - die Priorisierung ist reine Senderlogik.
 *
 * ── Priorisierung / Lastbegrenzung ────────────────────────────────────────────
 * Frueher wurde jede Aenderung sofort geschrieben. Bei schnellem loop() hat das
 * zwei Probleme erzeugt:
 *   1. write() blockiert, wenn der TX-Puffer voll ist -> der loop() haengt.
 *   2. Der Empfaenger (ESP) bekommt mehr Bytes, als er zwischen zwei update()
 *      abholen kann -> RX-Puffer laeuft ueber, Pakete gehen verloren (rxBad).
 *
 * Jetzt wird jede Aenderung nur eingereiht (queueVar) und ein Scheduler schickt
 * die Pakete raus:
 *   - Pro Wert eine Prioritaet (SyncPrio). Sie legt zwei Zeiten fest:
 *       deadlineMs    = wie lange der Wert maximal warten darf
 *       minIntervalMs = Mindestabstand zwischen zwei Paketen desselben Werts
 *                       (bremst einen dauernd zappelnden Wert aus; gesendet wird
 *                       immer der NEUESTE Wert, es geht also nichts verloren)
 *   - Auswahl per "earliest deadline first": der dringendste Wert geht zuerst.
 *     Weil jeder Wert eine Deadline hat, kann ein Dauerzappler keinen anderen
 *     Wert dauerhaft verhungern lassen.
 *   - Sendebudget (Token-Bucket, setTxRate): im Mittel nie mehr Bytes/s als
 *     eingestellt, Burst begrenzt. Damit kann der RX-Puffer der Gegenseite
 *     nicht mehr ueberlaufen, solange gilt:
 *       Rate * laengste Pause zwischen zwei update() < RX-Puffergroesse
 *   - Vor jedem Schreiben wird availableForWrite() geprueft -> write() blockiert nie.
 *   - Der Refresh schickt nicht mehr alle Werte in einem Rutsch, sondern reiht sie
 *     mit langer Deadline ein; der Scheduler tropft sie zwischen den Nutzdaten raus.
 */
#pragma once
#include <Arduino.h>
#include <string.h>
#include <math.h>

enum SyncDir : uint8_t { SYNC_SEND = 0, SYNC_RECEIVE = 1, SYNC_BOTH = 2 };

// Prioritaet = wie dringend ein geaenderter Wert auf die Leitung muss.
//   CRITICAL  Regelgroessen (Position, Heading, Motor-Rpm fuer die Odometrie)
//   HIGH      Zustand, auf den sofort reagiert wird (Schalter, Freigaben, Ballpos)
//   NORMAL    Werte, die ohnehin nur alle paar 10 ms neu sind (Partnerdaten)
//   LOW       Diagnose (Zykluszeiten, Akkuspannung)
enum SyncPrio : uint8_t {
  SYNC_PRIO_CRITICAL = 0,
  SYNC_PRIO_HIGH     = 1,
  SYNC_PRIO_NORMAL   = 2,
  SYNC_PRIO_LOW      = 3,
  SYNC_PRIO_COUNT    = 4
};

class SerialSync {
public:
  // Muss >= der Zahl der add*()-Aufrufe sein (Stand 12/26: 49 -- IDs 1..49).
  // Frueher 40: die Radar-Werte ab der 41. Anmeldung (Re-OK, Hi, Li) wurden
  // stillschweigend verworfen. Ueberzaehlige Anmeldungen zaehlt regFailed().
  static const uint8_t  MAX_VARS     = 64;
  static const uint32_t HEARTBEAT_MS = 500;
  static const uint32_t TIMEOUT_MS   = 1500;
  static const uint32_t REFRESH_MS   = 1000;   // 0 = Refresh aus (setRefreshInterval)

  // Standardbudget: 40 000 B/s = 40 B/ms = 5000 Pakete/s (bei 2 MBaud ca. 20 % der Leitung).
  // Burst 80 B = 10 Pakete, passt in den 128-B-TX-FIFO des ESP32 -> write() blockiert nicht.
  static const uint32_t TX_RATE_DEFAULT  = 40000;
  static const uint16_t TX_BURST_DEFAULT = 80;

  SerialSync(Stream &port, bool isMaster) : _s(port), _master(isMaster) {}

  bool addBool(uint8_t id, bool &v, SyncDir dir, SyncPrio prio = SYNC_PRIO_NORMAL)    { return reg(id, T_BOOL,  &v, dir, 0.0f, prio); }
  bool addInt(uint8_t id, int32_t &v, SyncDir dir, SyncPrio prio = SYNC_PRIO_NORMAL)  { return reg(id, T_INT,   &v, dir, 0.0f, prio); }
  bool addFloat(uint8_t id, float &v, SyncDir dir, float threshold = 0, SyncPrio prio = SYNC_PRIO_NORMAL)
                                                                                      { return reg(id, T_FLOAT, &v, dir, threshold, prio); }

  // Serial-Port muss vorher mit begin() initialisiert sein
  void begin() {
    for (uint8_t i = 0; i < _count; i++) _vars[i].shadow = readRaw(_vars[i]);
    // Einmal pruefen, ob der Port availableForWrite() ueberhaupt beantwortet.
    // Der Puffer ist hier noch leer, 0 heisst also "nicht unterstuetzt".
    _hasAfw   = (_s.availableForWrite() > 0);
    _txLastUs = micros();
    _txTokens = _txBurst;
    _started  = false;
    tryStart();
  }

  // im loop() moeglichst oft aufrufen: Werte abtasten, empfangen, senden
  void update() {
    receive();
    if (!_started) {
      tryStart();
      if (!_started) return;          // Startverzoegerung laeuft: nichts senden
    }
    markChanges();

    const uint32_t now = millis();
    const uint32_t interval = (_burstMs && (now - _startedAt) < _burstMs) ? 100 : _refreshMs;
    if (interval && (uint32_t)(now - _lastRefresh) >= interval) {
      _lastRefresh = now;
      markRefresh();
    }
    pump();
  }

  // Link bedienen, ohne die Variablen neu abzutasten: empfangen + Warteschlange abarbeiten.
  // Billig und blockiert nicht - in langen Abschnitten (I2C-Sensoren, Funk) zwischendurch
  // aufrufen, damit der RX-Puffer nicht volllaeuft und der Heartbeat puenktlich bleibt.
  void poll() {
    receive();
    if (!_started) { tryStart(); return; }
    pump();
  }

  void setRefreshInterval(uint32_t ms) { _refreshMs = ms; }

  // Wie lange ein Refresh-Paket warten darf. Gross halten: Refresh ist nur Selbstheilung
  // und soll den Nutzdaten nicht die Leitung wegnehmen.
  void setRefreshLatency(uint16_t ms) { _refreshLatencyMs = ms; }

  // Zeiten einer Prioritaetsklasse anpassen (vor oder nach dem Registrieren moeglich).
  void setPrioTiming(SyncPrio p, uint16_t minIntervalMs, uint16_t deadlineMs) {
    if (p >= SYNC_PRIO_COUNT) return;
    _minIntervalMs[p] = minIntervalMs;
    _deadlineMs[p]    = deadlineMs;
  }

  // Prioritaet eines bereits registrierten Werts aendern
  bool setVarPrio(uint8_t id, SyncPrio prio) {
    Var *v = find(id);
    if (!v || prio >= SYNC_PRIO_COUNT) return false;
    v->prio = prio;
    return true;
  }

  // Sendebudget. bytesPerSec = 0 schaltet die Begrenzung ab (altes Verhalten).
  // Richtwert: bytesPerSec * (laengste Pause zwischen zwei update() der Gegenseite)
  //            muss kleiner sein als deren RX-Puffer.
  void setTxRate(uint32_t bytesPerSec, uint16_t burstBytes = TX_BURST_DEFAULT) {
    _txRate      = bytesPerSec;
    _txUsPerByte = bytesPerSec ? (1000000UL / bytesPerSec) : 0;
    if (_txRate && _txUsPerByte == 0) _txUsPerByte = 1;   // Division durch 0 vermeiden
    _txBurst  = (burstBytes < PKT) ? PKT : burstBytes;
    _txTokens = _txBurst;
    _txAccUs  = 0;
    _txLastUs = micros();
  }

  // Sende-Start verzoegern: Es wird NICHTS gesendet, bis millis() >= ms (Zeit seit Prozessorstart,
  // die Dauer von setup() zaehlt also mit). Empfangen laeuft normal. Danach: alle eigenen Werte + Request.
  // Vor begin() aufrufen. 0 = sofort (Standard).
  void setStartupDelay(uint32_t ms) { _startDelayMs = ms; }

  // Nach dem Start fuer 'ms' Millisekunden alle 100 ms alle SEND-Werte wiederholen (Start entzerren).
  void setStartupBurst(uint32_t ms) { _burstMs = ms; }

  bool started() const { return _started; }

  // Anmeldungen, die add*() abgelehnt hat (MAX_VARS voll, ID 0, ungueltige Prioritaet).
  // Muss 0 sein -- sonst fehlen Werte auf der Leitung, ohne dass es sonst auffaellt.
  uint8_t regFailed() const { return _regFailed; }

  // Diagnose: kommen Bytes an? Sind die Pakete gueltig?
  uint32_t rxBytes() const { return _rxBytes; }   // alle empfangenen Bytes
  uint32_t rxOk()    const { return _rxOk; }      // Pakete mit richtiger Pruefsumme
  uint32_t rxBad()   const { return _rxBad; }     // Pakete mit falscher Pruefsumme

  // Diagnose der Lastbegrenzung
  uint32_t txPackets()  const { return _txPackets; }   // gesendete Pakete
  uint32_t txStalled()  const { return _txStalled; }   // TX-Puffer war voll (sonst haette write() blockiert)
  uint32_t txNoBudget() const { return _txNoBudget; }  // Budget erschoepft, Rest wartet auf den naechsten Aufruf
  uint8_t  txQueued()   const { return _queued; }      // Werte, die gerade in der Warteschlange stehen
  // Hoechststand des RX-Puffers: naehert sich der Wert der Puffergroesse, ist die
  // Gegenseite zu schnell oder dieser loop() zu langsam.
  uint32_t rxPeak()     const { return _rxPeak; }
  void     resetPeak()        { _rxPeak = 0; }

  bool connected() const { return _gotRx && (millis() - _lastRx) < TIMEOUT_MS; }

  // alle eigenen Werte neu einreihen (gehen budgetiert raus, nicht als Block)
  void sendAll() { queueOwned(); }

private:
  enum : uint8_t { T_BOOL = 1, T_INT = 2, T_FLOAT = 3, T_REQUEST = 0xF0, T_HEARTBEAT = 0xF1 };
  static const uint8_t SYNC_BYTE = 0xAA;
  static const uint8_t PKT       = 8;

  struct Var {
    uint8_t  id, type;
    SyncDir  dir;
    uint8_t  prio;
    void    *ptr;
    float    threshold;
    uint32_t shadow;
    uint32_t due;        // Soll-Sendezeitpunkt (millis), nur gueltig wenn queued
    uint32_t lastSent;
    bool     queued;
    bool     everSent;
  };

  Stream  &_s;
  bool     _master;
  Var      _vars[MAX_VARS];
  uint8_t  _count  = 0;
  uint8_t  _regFailed = 0;
  uint8_t  _queued = 0;
  uint8_t  _buf[PKT];
  uint8_t  _n = 0;
  uint32_t _lastHb = 0, _lastRx = 0, _lastRefresh = 0;
  uint32_t _refreshMs = REFRESH_MS;
  uint16_t _refreshLatencyMs = 500;
  uint32_t _rxBytes = 0, _rxOk = 0, _rxBad = 0, _rxPeak = 0;
  uint32_t _startDelayMs = 0, _burstMs = 0, _startedAt = 0;
  bool     _started = false;
  bool     _gotRx = false;
  bool     _hasAfw = false;
  bool     _reqPending = false;

  // Token-Bucket
  uint32_t _txRate      = TX_RATE_DEFAULT;
  uint32_t _txUsPerByte = 1000000UL / TX_RATE_DEFAULT;
  uint16_t _txBurst     = TX_BURST_DEFAULT;
  uint32_t _txTokens    = TX_BURST_DEFAULT;
  uint32_t _txAccUs = 0, _txLastUs = 0;
  uint32_t _txPackets = 0, _txStalled = 0, _txNoBudget = 0;

  // Standardzeiten pro Prioritaet [ms]: Mindestabstand und erlaubte Wartezeit
  uint16_t _minIntervalMs[SYNC_PRIO_COUNT] = {   2,   5,  20, 100 };
  uint16_t _deadlineMs[SYNC_PRIO_COUNT]    = {   3,  15,  60, 400 };

  bool reg(uint8_t id, uint8_t type, void *ptr, SyncDir dir, float thr, SyncPrio prio) {
    if (_count >= MAX_VARS || id == 0 || prio >= SYNC_PRIO_COUNT) {
      if (_regFailed < 255) _regFailed++;
      return false;
    }
    Var &v = _vars[_count++];
    v.id = id; v.type = type; v.dir = dir; v.prio = (uint8_t)prio;
    v.ptr = ptr; v.threshold = thr;
    v.shadow = 0; v.due = 0; v.lastSent = 0;
    v.queued = false; v.everSent = false;
    return true;
  }

  Var *find(uint8_t id) {
    for (uint8_t i = 0; i < _count; i++) if (_vars[i].id == id) return &_vars[i];
    return nullptr;
  }

  static uint8_t crc8(const uint8_t *d, uint8_t len) {
    uint8_t c = 0;
    while (len--) {
      c ^= *d++;
      for (uint8_t i = 0; i < 8; i++) c = (c & 0x80) ? (c << 1) ^ 0x07 : (c << 1);
    }
    return c;
  }

  static uint32_t readRaw(const Var &v) {
    uint32_t raw = 0;
    if (v.type == T_BOOL) raw = *(bool *)v.ptr ? 1 : 0;
    else                  memcpy(&raw, v.ptr, 4);
    return raw;
  }

  static void writeRaw(Var &v, uint32_t raw) {
    if (v.type == T_BOOL) *(bool *)v.ptr = (raw != 0);
    else                  memcpy(v.ptr, &raw, 4);
    v.shadow = raw;
  }

  static bool changed(const Var &v, uint32_t now) {
    if (v.type == T_FLOAT && v.threshold > 0) {
      float a, b;
      memcpy(&a, &now, 4);
      memcpy(&b, &v.shadow, 4);
      return fabsf(a - b) >= v.threshold;
    }
    return now != v.shadow;
  }

  bool mayWrite(const Var &v) const { return v.dir != SYNC_RECEIVE; }
  bool isOwned(const Var &v) const  { return v.dir == SYNC_SEND || (v.dir == SYNC_BOTH && _master); }

  void tryStart() {
    if (_started || millis() < _startDelayMs) return;
    _started   = true;
    _startedAt = millis();
    _lastHb = _lastRefresh = _startedAt;
    _txLastUs = micros();
    queueOwned();
    _reqPending = true;
  }

  // ── Warteschlange ──────────────────────────────────────────────────────────

  // Wert einreihen. latencyMs = wie lange er warten darf.
  void queueVar(Var &v, uint32_t latencyMs) {
    const uint32_t due = millis() + latencyMs;
    if (v.queued) {
      if ((int32_t)(due - v.due) < 0) v.due = due;   // ist dringender geworden
      return;
    }
    v.queued = true;
    v.due    = due;
    _queued++;
  }

  // Geaenderte eigene Werte einreihen (Dringlichkeit nach Prioritaet).
  // Auch schon eingereihte Werte pruefen: steht ein Wert mit der langen Refresh-Deadline
  // in der Schlange und aendert sich dann wirklich, muss er auf seine echte Deadline
  // vorgezogen werden (queueVar zieht nur vor, nie nach hinten).
  void markChanges() {
    for (uint8_t i = 0; i < _count; i++) {
      Var &v = _vars[i];
      if (!mayWrite(v)) continue;
      if (changed(v, readRaw(v))) queueVar(v, _deadlineMs[v.prio]);
    }
  }

  // Nur SEND-Variablen wiederholen (BOTH nicht, sonst koennte ein Refresh eine
  // gerade geaenderte Variable der Gegenseite ueberschreiben).
  void markRefresh() {
    for (uint8_t i = 0; i < _count; i++) {
      if (_vars[i].dir != SYNC_SEND) continue;
      queueVar(_vars[i], _refreshLatencyMs);
    }
  }

  void queueOwned() {
    for (uint8_t i = 0; i < _count; i++)
      if (isOwned(_vars[i])) queueVar(_vars[i], _deadlineMs[_vars[i].prio]);
  }

  // Dringendsten sendebereiten Wert waehlen (earliest deadline first).
  // Werte, die ihren Mindestabstand noch nicht erreicht haben, bleiben liegen.
  Var *pickNext() {
    const uint32_t now = millis();
    Var *best = nullptr;
    for (uint8_t i = 0; i < _count; i++) {
      Var &v = _vars[i];
      if (!v.queued) continue;
      if (v.everSent && (int32_t)(now - v.lastSent) < (int32_t)_minIntervalMs[v.prio]) continue;
      if (!best || (int32_t)(v.due - best->due) < 0) best = &v;
    }
    return best;
  }

  // Immer den aktuellen Wert senden, nicht den von der Einreihung:
  // Zwischenwerte gehen beim Zusammenfassen also nicht "falsch" raus.
  bool emit(Var &v) {
    const uint32_t raw = readRaw(v);
    if (!sendPacket(v.id, v.type, raw)) return false;   // TX voll: bleibt eingereiht
    v.shadow   = raw;
    v.lastSent = millis();
    v.everSent = true;
    v.queued   = false;
    if (_queued) _queued--;
    return true;
  }

  // ── Senden ─────────────────────────────────────────────────────────────────

  void refillTokens() {
    if (!_txRate) return;
    const uint32_t now = micros();
    _txAccUs += (now - _txLastUs);
    _txLastUs = now;
    if (_txAccUs >= _txUsPerByte) {
      const uint32_t add = _txAccUs / _txUsPerByte;
      _txAccUs -= add * _txUsPerByte;
      _txTokens = (add > _txBurst || _txTokens + add > _txBurst) ? _txBurst : _txTokens + add;
    }
  }

  bool txReady(uint8_t n) const {
    if (!_hasAfw) return true;                       // Port kennt availableForWrite() nicht
    return _s.availableForWrite() >= (int)n;
  }

  bool sendPacket(uint8_t id, uint8_t type, uint32_t raw) {
    if (!_started) return false;      // waehrend der Startverzoegerung bleibt die Leitung still
    if (!txReady(PKT)) { _txStalled++; return false; }
    uint8_t p[PKT];
    p[0] = SYNC_BYTE; p[1] = id; p[2] = type;
    memcpy(&p[3], &raw, 4);
    p[7] = crc8(&p[1], 6);
    _s.write(p, PKT);
    _txPackets++;
    _txTokens = (_txTokens > PKT) ? (_txTokens - PKT) : 0;
    return true;
  }

  // Warteschlange abarbeiten, solange Budget und TX-Puffer es zulassen.
  void pump() {
    refillTokens();

    // Heartbeat und Request gehen vor: ohne sie bricht die Verbindung ab bzw.
    // bleibt die Gegenseite ohne Startwerte. Sie kosten 8 B / 500 ms und duerfen
    // daher auch bei leerem Budget raus.
    const uint32_t now = millis();
    if ((uint32_t)(now - _lastHb) >= HEARTBEAT_MS) {
      if (sendPacket(0, T_HEARTBEAT, 0)) _lastHb = now;
    }
    if (_reqPending && sendPacket(0, T_REQUEST, 0)) _reqPending = false;

    while (_queued) {
      Var *v = pickNext();
      if (!v) break;                       // alles Wartende haengt noch am Mindestabstand
      if (_txRate && _txTokens < PKT) {    // Budget leer: der Rest kommt im naechsten Aufruf.
        // Nur zaehlen, wenn dadurch ein Wert seine Deadline reisst - sonst ist das
        // der normale Fall "noch nicht faellig" und keine Ueberlast.
        if ((int32_t)(millis() - v->due) >= 0) _txNoBudget++;
        break;
      }
      if (!emit(*v)) break;                // TX-Puffer voll, emit hat _txStalled gezaehlt
    }
  }

  // ── Empfangen ──────────────────────────────────────────────────────────────

  void handlePacket(const uint8_t *p) {
    uint8_t id = p[1], type = p[2];
    const bool wasConnected = connected();
    _lastRx = millis();
    _gotRx  = true;
    _rxOk++;
    // Anfrage oder Gegenseite taucht (wieder) auf -> alle eigenen Werte neu einreihen
    if (type == T_REQUEST || !wasConnected) queueOwned();
    if (type == T_HEARTBEAT || type == T_REQUEST) return;
    uint32_t raw;
    memcpy(&raw, &p[3], 4);
    for (uint8_t i = 0; i < _count; i++) {
      if (_vars[i].id == id && _vars[i].type == type) {
        if (_vars[i].dir != SYNC_SEND) writeRaw(_vars[i], raw);
        return;
      }
    }
  }

  void receive() {
    const int waiting = _s.available();
    if (waiting > (int)_rxPeak) _rxPeak = (uint32_t)waiting;
    while (_s.available()) {
      uint8_t b = _s.read();
      _rxBytes++;
      if (_n == 0 && b != SYNC_BYTE) continue;
      _buf[_n++] = b;
      if (_n == PKT) {
        if (crc8(&_buf[1], 6) == _buf[7]) {
          handlePacket(_buf);
          _n = 0;
        } else {
          _rxBad++;
          uint8_t k = 1;
          while (k < PKT && _buf[k] != SYNC_BYTE) k++;
          memmove(_buf, _buf + k, PKT - k);
          _n = PKT - k;
        }
      }
    }
  }
};
