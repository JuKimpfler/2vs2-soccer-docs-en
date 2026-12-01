// ESP32 = SLAVE
#include "comProtokoll.h"

#define LINK_SERIAL Serial1
#define RX_PIN D7
#define TX_PIN D6

// Start entzerren: 5 s nach Prozessorstart beginnt erst das Senden, danach 2 s lang
// alle 100 ms alle Werte. Zum Abschalten beide auf 0 setzen.
#define LINK_START_DELAY_MS 5000
#define LINK_START_BURST_MS 2000

// 1 = jede Sekunde den Link-Status ueber USB-Serial ausgeben (Monitor waehrend des Tests offen lassen)
#define LINK_DEBUG 0


static SerialSync serialLink(LINK_SERIAL, /*isMaster=*/false);

void DataSync::begin() {
  #if LINK_DEBUG
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);   // nie blockieren, wenn kein PC mitliest
  #endif
  LINK_SERIAL.setRxBufferSize(1024);         
  LINK_SERIAL.begin(4000000, SERIAL_8N1, RX_PIN, TX_PIN);

  serialLink.addFloat(1, PositionX,   SYNC_SEND, 0.1f);    // cm
  serialLink.addFloat(2, PositionY,   SYNC_SEND, 0.1f);    // cm
  serialLink.addFloat(3, Position_Cert,   SYNC_SEND, 0.01f);
  serialLink.addBool (4, Position_XVal,   SYNC_SEND);
  serialLink.addBool (5, Position_YVal,   SYNC_SEND);
  serialLink.addBool (6, Position_AtGoal,  SYNC_SEND);
  // Schwelle 0,03 Grad < 1 LSB des BNO055 (1/16 Grad): jede echte Aenderung wird gesendet.
  // ACHTUNG: Typ von ID 7 ist jetzt FLOAT - beide Controller muessen zusammen geflasht werden,
  // sonst wird das Paket auf der Gegenseite (id+typ passen nicht) stillschweigend verworfen.
  serialLink.addFloat(7, BNO_Heading,   SYNC_SEND, 0.03f);   // Grad
  serialLink.addBool (8, BNO_Calib,  SYNC_RECEIVE);
  serialLink.addFloat (9, Motor_SpeedVL,  SYNC_RECEIVE);
  serialLink.addFloat (10, Motor_SpeedVR,  SYNC_RECEIVE);
  serialLink.addFloat (11, Motor_SpeedHL,  SYNC_RECEIVE);
  serialLink.addFloat (12, Motor_SpeedHR,  SYNC_RECEIVE);
  serialLink.addInt  (13, Cycle_time,   SYNC_SEND);
  serialLink.addInt  (14, SW_Bits,   SYNC_SEND);
  serialLink.addInt  (15, Cycle_min, SYNC_SEND);
  serialLink.addInt  (16, Cycle_avg, SYNC_SEND);
  serialLink.addInt  (17, Cycle_max, SYNC_SEND);
  serialLink.addInt  (18, Sensor_Mask, SYNC_SEND);   // SensorGuard: abgeschaltete Sensoren
  // Roboter-zu-Roboter: eigene Daten vom Teensy, Partnerdaten an den Teensy (IDs wie Teensy MainProgramm)
  serialLink.addBool (19, hasBall,        SYNC_RECEIVE);
  serialLink.addInt  (20, Strategie,      SYNC_RECEIVE);
  serialLink.addFloat(21, BallPositionX,  SYNC_RECEIVE);
  serialLink.addFloat(22, BallPositionY,  SYNC_RECEIVE);
  serialLink.addInt  (23, Strategie2,     SYNC_SEND);
  serialLink.addBool (24, hasBall2,       SYNC_SEND);
  serialLink.addFloat(25, BallPositionX2, SYNC_SEND, 0.1f);   // cm
  serialLink.addFloat(26, BallPositionY2, SYNC_SEND, 0.1f);
  serialLink.addBool (27, espCon,         SYNC_SEND);
  serialLink.addFloat(28, PositionX2,     SYNC_SEND, 0.1f);
  serialLink.addFloat(29, PositionY2,     SYNC_SEND, 0.1f);
  serialLink.addFloat(30, BatteryVoltage, SYNC_RECEIVE);
  serialLink.addFloat(31, BatteryVoltage2,SYNC_SEND, 0.05f);  // 50 mV
  serialLink.addFloat(32, BallPath,       SYNC_RECEIVE);
  serialLink.addFloat(33, BallPath2,      SYNC_SEND, 1.0f);   // 1 cm
  serialLink.setStartupDelay(LINK_START_DELAY_MS);
  serialLink.setStartupBurst(LINK_START_BURST_MS);
  serialLink.begin();
}

bool DataSync::isConnected() { return serialLink.connected(); }
uint32_t DataSync::rxBytes() { return serialLink.rxBytes(); }
uint32_t DataSync::rxOk()    { return serialLink.rxOk(); }
uint32_t DataSync::rxBad()   { return serialLink.rxBad(); }

void DataSync::update() {
  serialLink.update();

  #if LINK_DEBUG
  static uint32_t dbgT = 0;
  if (millis() - dbgT >= 1000) {
    dbgT = millis();
    if (Serial.availableForWrite() >= 100)
      Serial.printf("[ESP] conn=%d started=%d bytes=%lu ok=%lu bad=%lu\n",
                    serialLink.connected(), serialLink.started(),
                    (unsigned long)serialLink.rxBytes(), (unsigned long)serialLink.rxOk(), (unsigned long)serialLink.rxBad());
  }
  #endif
}