// ESP32 = SLAVE
#include "comProtokoll.h"

#define LINK_SERIAL Serial1
#define RX_PIN D7
#define TX_PIN D6
#define LINK_BAUD 2000000

// RX-Puffer. Muss groesser sein als das Sendebudget der Gegenseite mal der laengsten
// Pause zwischen zwei update(): 40 B/ms * 100 ms = 4000 B.
#define LINK_RX_BUFFER 4096

// Sendebudget in Byte/s (0 = aus). 40 000 B/s = 40 B/ms = 5000 Pakete/s, also ca. 20 %
// der Leitung bei 2 MBaud. Damit kann der RX-Puffer des Teensys nicht ueberlaufen und
// der TX-FIFO des ESP bleibt leer -> write() blockiert den loop() nicht.
#define LINK_TX_RATE_BPS 40000
#define LINK_TX_BURST    80

// Start entzerren: 5 s nach Prozessorstart beginnt erst das Senden, danach 2 s lang
// alle 100 ms alle Werte. Zum Abschalten beide auf 0 setzen.
#define LINK_START_DELAY_MS 5000
#define LINK_START_BURST_MS 2000

// 1 = jede Sekunde den Link-Status ueber USB-Serial ausgeben (Monitor waehrend des Tests offen lassen).
// NIE im Spiel auf 1 lassen: mit serieller Ausgabe laeuft der XIAO ESP32-S3 erst los,
// wenn am PC ein serieller Monitor offen ist.
#define LINK_DEBUG 0


static SerialSync serialLink(LINK_SERIAL, /*isMaster=*/false);

void DataSync::begin() {
  #if LINK_DEBUG
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);   // nie blockieren, wenn kein PC mitliest
  #endif
  LINK_SERIAL.setRxBufferSize(LINK_RX_BUFFER);
  LINK_SERIAL.begin(LINK_BAUD, SERIAL_8N1, RX_PIN, TX_PIN);

  // Prioritaet = wie lange ein geaenderter Wert warten darf, bis er auf der Leitung ist.
  // CRITICAL: Regelgroessen des Teensys. HIGH: Zustand, auf den sofort reagiert wird.
  // NORMAL: Partnerdaten (kommen per ESP-NOW ohnehin nur alle 10 ms). LOW: Diagnose.
  serialLink.addFloat(1, PositionX,   SYNC_SEND, 0.1f, SYNC_PRIO_CRITICAL);   // cm
  serialLink.addFloat(2, PositionY,   SYNC_SEND, 0.1f, SYNC_PRIO_CRITICAL);   // cm
  serialLink.addFloat(3, Position_Cert,   SYNC_SEND, 0.01f, SYNC_PRIO_HIGH);
  serialLink.addBool (4, Position_XVal,   SYNC_SEND, SYNC_PRIO_HIGH);
  serialLink.addBool (5, Position_YVal,   SYNC_SEND, SYNC_PRIO_HIGH);
  serialLink.addBool (6, Position_AtGoal,  SYNC_SEND, SYNC_PRIO_HIGH);
  // Schwelle 0,03 Grad < 1 LSB des BNO055 (1/16 Grad): jede echte Aenderung wird gesendet.
  // ACHTUNG: Typ von ID 7 ist jetzt FLOAT - beide Controller muessen zusammen geflasht werden,
  // sonst wird das Paket auf der Gegenseite (id+typ passen nicht) stillschweigend verworfen.
  serialLink.addFloat(7, BNO_Heading,   SYNC_SEND, 0.03f, SYNC_PRIO_CRITICAL);   // Grad
  serialLink.addBool (8, BNO_Calib,  SYNC_RECEIVE);
  serialLink.addFloat (9, Motor_SpeedVL,  SYNC_RECEIVE);
  serialLink.addFloat (10, Motor_SpeedVR,  SYNC_RECEIVE);
  serialLink.addFloat (11, Motor_SpeedHL,  SYNC_RECEIVE);
  serialLink.addFloat (12, Motor_SpeedHR,  SYNC_RECEIVE);
  serialLink.addInt  (13, Cycle_time,   SYNC_SEND, SYNC_PRIO_LOW);
  serialLink.addInt  (14, SW_Bits,   SYNC_SEND, SYNC_PRIO_HIGH);           // Schalter/Taster
  serialLink.addInt  (15, Cycle_min, SYNC_SEND, SYNC_PRIO_LOW);
  serialLink.addInt  (16, Cycle_avg, SYNC_SEND, SYNC_PRIO_LOW);
  serialLink.addInt  (17, Cycle_max, SYNC_SEND, SYNC_PRIO_LOW);
  // Sensor_Mask ist sicherheitsrelevant: der Teensy haelt den Heading-Regler an, wenn der BNO fehlt
  serialLink.addInt  (18, Sensor_Mask, SYNC_SEND, SYNC_PRIO_HIGH);
  // Roboter-zu-Roboter: eigene Daten vom Teensy, Partnerdaten an den Teensy (IDs wie Teensy MainProgramm)
  serialLink.addBool (19, hasBall,        SYNC_RECEIVE);
  serialLink.addInt  (20, Strategie,      SYNC_RECEIVE);
  serialLink.addFloat(21, BallPositionX,  SYNC_RECEIVE);
  serialLink.addFloat(22, BallPositionY,  SYNC_RECEIVE);
  serialLink.addInt  (23, Strategie2,     SYNC_SEND, SYNC_PRIO_NORMAL);
  serialLink.addBool (24, hasBall2,       SYNC_SEND, SYNC_PRIO_NORMAL);
  serialLink.addFloat(25, BallPositionX2, SYNC_SEND, 0.1f, SYNC_PRIO_NORMAL);   // cm
  serialLink.addFloat(26, BallPositionY2, SYNC_SEND, 0.1f, SYNC_PRIO_NORMAL);
  serialLink.addBool (27, espCon,         SYNC_SEND, SYNC_PRIO_HIGH);           // Partner-Link weg -> Teensy muss reagieren
  serialLink.addFloat(28, PositionX2,     SYNC_SEND, 0.1f, SYNC_PRIO_NORMAL);
  serialLink.addFloat(29, PositionY2,     SYNC_SEND, 0.1f, SYNC_PRIO_NORMAL);
  serialLink.addFloat(30, BatteryVoltage, SYNC_RECEIVE);
  serialLink.addFloat(31, BatteryVoltage2,SYNC_SEND, 0.05f, SYNC_PRIO_LOW);     // 50 mV
  serialLink.addFloat(32, BallPath,       SYNC_RECEIVE);
  serialLink.addFloat(33, BallPath2,      SYNC_SEND, 1.0f, SYNC_PRIO_NORMAL);   // 1 cm
  // Radar-Messwerte an den Teensy (IDs 34..49): je Sensor Dist, Staerke,
  // Peaks, OK. Index = RadarPos: 0 = Vo, 1 = Re, 2 = Hi, 3 = Li.
  for (uint8_t i = 0; i < 4; i++) {
    serialLink.addInt  (34 + i, Radar_Dist[i],     SYNC_SEND, SYNC_PRIO_NORMAL);
    serialLink.addInt  (38 + i, Radar_Strenght[i], SYNC_SEND, SYNC_PRIO_LOW);
    serialLink.addInt  (42 + i, Radar_Peaks[i],    SYNC_SEND, SYNC_PRIO_LOW);
    serialLink.addBool (46 + i, Radar_Con[i],      SYNC_SEND, SYNC_PRIO_HIGH);
  }
  serialLink.setTxRate(LINK_TX_RATE_BPS, LINK_TX_BURST);
  serialLink.setStartupDelay(LINK_START_DELAY_MS);
  serialLink.setStartupBurst(LINK_START_BURST_MS);
  serialLink.begin();
}

bool DataSync::isConnected() { return serialLink.connected(); }
uint32_t DataSync::rxBytes() { return serialLink.rxBytes(); }
uint32_t DataSync::rxOk()    { return serialLink.rxOk(); }
uint32_t DataSync::rxBad()   { return serialLink.rxBad(); }
uint32_t DataSync::rxPeak()  { return serialLink.rxPeak(); }
uint32_t DataSync::txStalled()  { return serialLink.txStalled(); }
uint32_t DataSync::txNoBudget() { return serialLink.txNoBudget(); }
uint8_t  DataSync::txQueued()   { return serialLink.txQueued(); }
uint8_t  DataSync::regFailed()  { return serialLink.regFailed(); }

void DataSync::update() {
  serialLink.update();

  #if LINK_DEBUG
  static uint32_t dbgT = 0;
  if (millis() - dbgT >= 1000) {
    dbgT = millis();
    if (Serial.availableForWrite() >= 140)
      Serial.printf("[ESP] conn=%d started=%d bytes=%lu ok=%lu bad=%lu tx=%lu q=%u stall=%lu nobud=%lu rxPeak=%lu/%d\n",
                    serialLink.connected(), serialLink.started(),
                    (unsigned long)serialLink.rxBytes(), (unsigned long)serialLink.rxOk(), (unsigned long)serialLink.rxBad(),
                    (unsigned long)serialLink.txPackets(), (unsigned)serialLink.txQueued(),
                    (unsigned long)serialLink.txStalled(), (unsigned long)serialLink.txNoBudget(),
                    (unsigned long)serialLink.rxPeak(), LINK_RX_BUFFER);
  }
  #endif
}

// Link zwischendurch bedienen, ohne die Variablen neu abzutasten.
void DataSync::poll() { serialLink.poll(); }
