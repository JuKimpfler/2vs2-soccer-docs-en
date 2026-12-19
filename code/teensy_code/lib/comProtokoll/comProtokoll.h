#pragma once
#include <Arduino.h>
#include "Serialsync.h"   // Dateiname exakt so schreiben (Gross-/Kleinschreibung, Linux/CI)

// Gleiche Schnittstelle auf ESP32 und Teensy.
// Die Implementierung liegt je Geraet in einer eigenen .cpp
class DataSync {
public:
  void begin();
  void update();
  // Link zwischendurch bedienen (empfangen + Warteschlange abarbeiten), ohne die Variablen
  // neu abzutasten. Billig und blockiert nicht: in langen Abschnitten des Zyklus aufrufen,
  // damit der RX-Puffer nicht volllaeuft und der Heartbeat puenktlich bleibt.
  void poll();
  bool isConnected();

  // Diagnose
  uint32_t rxBytes();
  uint32_t rxOk();
  uint32_t rxBad();
  uint32_t rxPeak();         // Hoechststand des RX-Puffers in Byte (nahe Puffergroesse = Ueberlast)
  uint32_t txStalled();      // TX-Puffer war voll, Paket wurde zurueckgestellt
  uint32_t txNoBudget();     // Sendebudget erschoepft, Rest wartet auf den naechsten Aufruf
  uint8_t  txQueued();       // Werte, die gerade auf einen Sendeplatz warten
  uint8_t  regFailed();      // von SerialSync abgelehnte Anmeldungen (muss 0 sein)
  uint32_t uartErrors();     // UART-Fehlerflags (Overrun/Framing/Noise), vom Treiber nie geloescht
  uint32_t uartOverruns();   // davon Overruns (Empfaenger ist danach gesperrt, bis das Flag geloescht wird)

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
  int32_t cycle_esp;
  int32_t cycle_esp_min; // us, Fenster 1 s, auf dem ESP berechnet
  int32_t cycle_esp_avg;
  int32_t cycle_esp_max;
  // SwitchBoard-Zustand vom ESP: Bit 0..7 = IC1 (0x26), Bit 8..15 = IC2 (0x27), Bit 16 = Lesen ok
  int32_t SW_Bits;
  int32_t sensorMaskEsp; // Bitfeld SensorBitEsp vom ESP: Bit gesetzt = Sensor dort abgeschaltet
  float BallPositionX;
  float BallPositionY;
  bool hasBall;
  int32_t Strategie;
  float BatteryVoltage;  // V, eigene Akkuspannung (INA219 Main), geht an den anderen Roboter
  float BallPath;        // cm, eigene A*-Pfadlaenge zum Ball, -1 = unbekannt

  bool espCon;
  float PositionX2;
  float PositionY2;
  float BallPositionX2;
  float BallPositionY2;
  bool hasBall2;
  int32_t Strategie2;
  float BatteryVoltage2; // V, Akkuspannung des anderen Roboters
  float BallPath2 = -1.0f; // cm, Pfadlaenge des anderen Roboters zum Ball, -1 = unbekannt (auch: noch nie empfangen)

  // ── Radar (XM125) vom ESP: Index = RadarPos (RadarVo=0, RadarRe=1, RadarHi=2, RadarLi=3) ──
  int32_t Radar_Dist[4];     // Peak 0, Counts (KEIN mm, siehe lib/XM125 auf dem ESP), alpha-beta-gefiltert
  int32_t Radar_Strenght[4]; // Signalstaerke von Peak 0 [mdB]
  int32_t Radar_Peaks[4];    // Anzahl erkannter Peaks (0 = nichts gesehen)
  bool Radar_Con[4];         // true = Sensor antwortet und ist konfiguriert

private:
  void clearUartErrors();
};
