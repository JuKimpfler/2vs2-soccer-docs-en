#pragma once
#include <Arduino.h>
#include "Serialsync.h"   // Dateiname exakt so schreiben (Gross-/Kleinschreibung, wichtig fuer Linux/CI)

// Gleiche Schnittstelle auf ESP32 und Teensy.
// Die Implementierung liegt je Geraet in einer eigenen .cpp
class DataSync {
public:
  void begin();
  void update();
  // Link zwischendurch bedienen (empfangen + Warteschlange abarbeiten), ohne die Variablen
  // neu abzutasten. Billig und blockiert nicht: in langen Abschnitten (I2C-Sensoren, Funk)
  // aufrufen, damit der RX-Puffer nicht volllaeuft und der Heartbeat puenktlich bleibt.
  void poll();
  bool isConnected();

  // Diagnose
  uint32_t rxBytes();
  uint32_t rxOk();
  uint32_t rxBad();
  uint32_t rxPeak();      // Hoechststand des RX-Puffers in Byte (naehe Puffergroesse = Ueberlast)
  uint32_t txStalled();   // TX-Puffer war voll, Paket wurde zurueckgestellt
  uint32_t txNoBudget();  // Sendebudget erschoepft, Rest wartet auf den naechsten Aufruf
  uint8_t  txQueued();    // Werte, die gerade auf einen Sendeplatz warten
  uint8_t  regFailed();      // von SerialSync abgelehnte Anmeldungen (muss 0 sein)


  int32_t Cycle_time;
  int32_t Cycle_min; // us, Fenster 1 s
  int32_t Cycle_avg;
  int32_t Cycle_max;
  // SwitchBoard-Zustand (ESP liest, Teensy wertet aus): Bit 0..7 = IC1 (0x26), Bit 8..15 = IC2 (0x27), Bit 16 = Lesen ok
  int32_t SW_Bits;
  int32_t Sensor_Mask;   // Bitfeld SensorBitEsp: Bit gesetzt = Sensor auf dem ESP abgeschaltet (SensorGuard)
  bool Position_AtGoal;
  bool Position_YVal;
  bool Position_XVal;
  float Position_Cert;
  float PositionY;
  float PositionX;
  bool BNO_Calib;
  float BNO_Heading;   // Grad, +-180, mit Nachkommastellen (vorher int32 = 1 Grad Quantisierung)
  float Motor_SpeedVL;
  float Motor_SpeedVR;
  float Motor_SpeedHL;
  float Motor_SpeedHR;

  // ── Roboter-zu-Roboter (ESP-NOW) ──────────────────────────────────────────
  // Eigener Roboter: vom Teensy empfangen, per ESP-NOW an den Partner weitergegeben
  float BallPositionX;
  float BallPositionY;
  bool hasBall;
  int32_t Strategie;
  float BatteryVoltage;  // V, Akkuspannung des eigenen Roboters
  float BallPath;        // cm, A*-Pfadlaenge zum Ball, -1 = unbekannt

  // Partner-Roboter: per ESP-NOW empfangen, an den Teensy gesendet
  bool espCon;           // ESP-NOW-Verbindung zum Partner steht
  float PositionX2 = -1; // -1 = unbekannt
  float PositionY2 = -1;
  float BallPositionX2 = -1;
  float BallPositionY2 = -1;
  bool hasBall2;
  int32_t Strategie2;
  float BatteryVoltage2; // V
  float BallPath2 = -1;  // cm, -1 = unbekannt

  // ── Radar (XM125) an den Teensy: Index = RadarPos (RadarVo=0, RadarRe=1, RadarHi=2, RadarLi=3) ──
  int32_t Radar_Dist[4];     // Peak 0, Counts (KEIN mm, siehe lib/XM125), alpha-beta-gefiltert
  int32_t Radar_Strenght[4]; // Signalstaerke von Peak 0 [mdB]
  int32_t Radar_Peaks[4];    // Anzahl erkannter Peaks (0 = nichts gesehen)
  bool Radar_Con[4];         // true = Sensor antwortet und ist konfiguriert
};
