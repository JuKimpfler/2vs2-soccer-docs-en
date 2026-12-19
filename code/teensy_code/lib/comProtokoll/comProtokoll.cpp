// Teensy = MASTER
#include "comProtokoll.h"

#define LINK_SERIAL Serial6
#define LINK_BAUD 2000000

// RX-Puffer. Muss groesser sein als das Sendebudget des ESP mal der laengsten Pause
// zwischen zwei update() hier: 40 B/ms * 100 ms = 4000 B.
#define LINK_RX_BUFFER 4096
// TX-Puffer (Standard sind nur 64 B): der Scheduler darf bis LINK_TX_BURST Byte
// auf einmal nachlegen, ohne dass write() zurueckgewiesen wird.
#define LINK_TX_BUFFER 256

// Sendebudget in Byte/s (0 = aus). 40 000 B/s = 40 B/ms = 5000 Pakete/s, also ca. 20 %
// der Leitung bei 2 MBaud. Damit kann der RX-Puffer des ESP nicht mehr ueberlaufen,
// auch wenn dessen loop() durch Radar/BNO/ESP-NOW mal 100 ms braucht.
#define LINK_TX_RATE_BPS 40000
#define LINK_TX_BURST    80

// 1 = jede Sekunde den Link-Status ueber USB-Serial ausgeben
#define LINK_DEBUG 0

static uint8_t rxBuf[LINK_RX_BUFFER];
static uint8_t txBuf[LINK_TX_BUFFER];

static SerialSync serialLink(LINK_SERIAL, /*isMaster=*/true);

// Serial6 = LPUART1 (Teensy 4.x). Der Teensy-Core loescht die Fehlerflags nie.
// Ist OR (Overrun) einmal gesetzt, nimmt der Empfaenger laut Reference Manual keine
// Daten mehr an, bis das Flag geloescht wird (-> bleibt bis zum naechsten begin() tot).
#define LINK_LPUART IMXRT_LPUART1
static const uint32_t UART_ERR_FLAGS = LPUART_STAT_OR | LPUART_STAT_NF | LPUART_STAT_FE | LPUART_STAT_PF;
static uint32_t uartErrCount = 0, uartOrCount = 0;

void DataSync::begin() {
  LINK_SERIAL.addMemoryForRead(rxBuf, sizeof(rxBuf));     // fuer hohe Baudraten
  LINK_SERIAL.addMemoryForWrite(txBuf, sizeof(txBuf));
  LINK_SERIAL.begin(LINK_BAUD);

  // Prioritaet = wie lange ein geaenderter Wert warten darf, bis er auf der Leitung ist.
  // CRITICAL: der ESP rechnet damit weiter (Odometrie). HIGH: Zustand/Kommandos, auf die
  // sofort reagiert wird. NORMAL: unkritische Werte. LOW: Diagnose.
  serialLink.addFloat(1, PositionX,   SYNC_RECEIVE);
  serialLink.addFloat(2, PositionY,   SYNC_RECEIVE);
  serialLink.addFloat(3, Position_Cert,   SYNC_RECEIVE);
  serialLink.addBool (4, Position_XVal,   SYNC_RECEIVE);
  serialLink.addBool (5, Position_YVal,   SYNC_RECEIVE);
  serialLink.addBool (6, Position_AtGoal,  SYNC_RECEIVE);
  serialLink.addFloat(7, BNO_Heading,   SYNC_RECEIVE);        // Grad (ID 7 ist jetzt FLOAT, siehe ESP)
  serialLink.addBool (8, BNO_Calib,  SYNC_SEND, SYNC_PRIO_HIGH);   // Kommando: soll prompt wirken
  // Motor-Rpm gehen in die Odometrie des ESP ein: veraltete Werte lassen die Position driften.
  // Schwelle 0,5 rpm haelt das Rauschen draussen, der Mindestabstand der Klasse CRITICAL
  // (2 ms) fasst schnelle Aenderungen zusammen - gesendet wird immer der neueste Wert.
  serialLink.addFloat (9, Motor_SpeedVL,  SYNC_SEND, 0.5f, SYNC_PRIO_CRITICAL);
  serialLink.addFloat (10, Motor_SpeedVR,  SYNC_SEND, 0.5f, SYNC_PRIO_CRITICAL);
  serialLink.addFloat (11, Motor_SpeedHL,  SYNC_SEND, 0.5f, SYNC_PRIO_CRITICAL);
  serialLink.addFloat (12, Motor_SpeedHR,  SYNC_SEND, 0.5f, SYNC_PRIO_CRITICAL);
  serialLink.addInt  (13, cycle_esp,   SYNC_RECEIVE);
  serialLink.addInt  (14, SW_Bits,   SYNC_RECEIVE);
  serialLink.addInt  (15, cycle_esp_min, SYNC_RECEIVE);
  serialLink.addInt  (16, cycle_esp_avg, SYNC_RECEIVE);
  serialLink.addInt  (17, cycle_esp_max, SYNC_RECEIVE);
  serialLink.addInt  (18, sensorMaskEsp, SYNC_RECEIVE);   // SensorGuard: abgeschaltete Sensoren auf dem ESP
  // Gehen auf dem ESP direkt per ESP-NOW an den Partner weiter
  serialLink.addBool  (19, hasBall, SYNC_SEND, SYNC_PRIO_HIGH);
  serialLink.addInt  (20, Strategie, SYNC_SEND, SYNC_PRIO_HIGH);
  // Schwelle 0,1 cm: vorher hat schon Float-Rauschen in jedem Zyklus ein Paket erzeugt
  serialLink.addFloat(21,BallPositionX, SYNC_SEND, 0.1f, SYNC_PRIO_HIGH);
  serialLink.addFloat(22,BallPositionY, SYNC_SEND, 0.1f, SYNC_PRIO_HIGH);
  serialLink.addInt(23,Strategie2,SYNC_RECEIVE);
  serialLink.addBool(24,hasBall2,SYNC_RECEIVE);
  serialLink.addFloat(25,BallPositionX2,SYNC_RECEIVE);
  serialLink.addFloat(26,BallPositionY2,SYNC_RECEIVE);
  serialLink.addBool(27,espCon,SYNC_RECEIVE);
  serialLink.addFloat(28,PositionX2,SYNC_RECEIVE);
  serialLink.addFloat(29,PositionY2,SYNC_RECEIVE);
  serialLink.addFloat(30,BatteryVoltage, SYNC_SEND, 0.05f, SYNC_PRIO_LOW);    // Schwelle 50 mV
  serialLink.addFloat(31,BatteryVoltage2,SYNC_RECEIVE);
  serialLink.addFloat(32,BallPath, SYNC_SEND, 1.0f, SYNC_PRIO_NORMAL);        // Schwelle 1 cm
  serialLink.addFloat(33,BallPath2,SYNC_RECEIVE);
  // Radar-Messwerte vom ESP (IDs 34..49): je Sensor Dist, Staerke, Peaks, OK.
  // Index = RadarPos: 0 = Vo (vorne), 1 = Re (rechts), 2 = Hi (hinten), 3 = Li (links).
  for (uint8_t i = 0; i < 4; i++) {
    serialLink.addInt  (34 + i, Radar_Dist[i],     SYNC_RECEIVE);
    serialLink.addInt  (38 + i, Radar_Strenght[i], SYNC_RECEIVE);
    serialLink.addInt  (42 + i, Radar_Peaks[i],    SYNC_RECEIVE);
    serialLink.addBool (46 + i, Radar_Con[i],      SYNC_RECEIVE);
  }
  serialLink.setTxRate(LINK_TX_RATE_BPS, LINK_TX_BURST);
  serialLink.begin();
}

bool DataSync::isConnected() { return serialLink.connected(); }
uint32_t DataSync::rxBytes()      { return serialLink.rxBytes(); }
uint32_t DataSync::rxOk()         { return serialLink.rxOk(); }
uint32_t DataSync::rxBad()        { return serialLink.rxBad(); }
uint32_t DataSync::rxPeak()       { return serialLink.rxPeak(); }
uint32_t DataSync::txStalled()    { return serialLink.txStalled(); }
uint32_t DataSync::txNoBudget()   { return serialLink.txNoBudget(); }
uint8_t  DataSync::txQueued()     { return serialLink.txQueued(); }
uint8_t  DataSync::regFailed()  { return serialLink.regFailed(); }
uint32_t DataSync::uartErrors()   { return uartErrCount; }
uint32_t DataSync::uartOverruns() { return uartOrCount; }

void DataSync::update() {
  clearUartErrors();
  serialLink.update();

  #if LINK_DEBUG
  static uint32_t dbgT = 0;
  if (millis() - dbgT >= 1000) {
    dbgT = millis();
    Serial.printf("[Teensy] conn=%d bytes=%lu ok=%lu bad=%lu uartErr=%lu OR=%lu tx=%lu q=%u stall=%lu nobud=%lu rxPeak=%lu/%d\n",
                  serialLink.connected(),
                  (unsigned long)serialLink.rxBytes(), (unsigned long)serialLink.rxOk(), (unsigned long)serialLink.rxBad(),
                  (unsigned long)uartErrCount, (unsigned long)uartOrCount,
                  (unsigned long)serialLink.txPackets(), (unsigned)serialLink.txQueued(),
                  (unsigned long)serialLink.txStalled(), (unsigned long)serialLink.txNoBudget(),
                  (unsigned long)serialLink.rxPeak(), LINK_RX_BUFFER);
  }
  #endif
}

// Link zwischendurch bedienen, ohne die Variablen neu abzutasten.
void DataSync::poll() {
  clearUartErrors();
  serialLink.poll();
}

// Fehlerflags loeschen, sonst kann ein einziger Overrun den Empfang dauerhaft sperren
void DataSync::clearUartErrors() {
  const uint32_t st = LINK_LPUART.STAT;
  if (st & UART_ERR_FLAGS) {
    uartErrCount++;
    if (st & LPUART_STAT_OR) uartOrCount++;
    LINK_LPUART.STAT |= UART_ERR_FLAGS;   // write-1-to-clear (gleiche Schreibweise wie der Core bei IDLE)
  }
}
