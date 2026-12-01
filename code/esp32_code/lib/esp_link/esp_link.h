// ESP-ESP-Wifi-Bridge
#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <elapsedMillis.h>

#define DEVICE_NAME "ESP2"   // pro Board anpassen

#define LINK_MAGIC               0xA5
#define LINK_HELLO_INTERVAL_MS   200    // Suchintervall (Broadcast)
#define LINK_SEND_INTERVAL_MS    10    // Datenintervall bei bestehender Verbindung
#define LINK_TIMEOUT_MS          1000   // Verbindung gilt als getrennt
#define LINK_CHANNEL             1      // muss auf beiden Boards gleich sein

#ifndef LINK_LED_PIN
  #ifdef LED_BUILTIN
    #define LINK_LED_PIN LED_BUILTIN
  #else
    #define LINK_LED_PIN 21          // XIAO ESP32S3 User-LED
  #endif
#endif
#define LINK_LED_ACTIVE_LOW      1     // XIAO: LOW = LED an
#define LINK_LED_BLINK_MS        250   // Blinkintervall bei fehlender Verbindung

enum LinkMsgType : uint8_t {
  MSG_HELLO = 1,   // Suche per Broadcast
  MSG_ACK   = 2,   // Antwort auf HELLO (unicast)
  MSG_DATA  = 3    // Nutzdaten
};

// Beide ESPs muessen mit derselben Paketversion geflasht sein (falsche Laenge wird verworfen)
typedef struct __attribute__((packed)) {
  uint8_t magic;
  uint8_t type;
  float   x, y;             // cm, -1 = unbekannt
  float   ball_x, ball_y;   // cm
  float   battery;          // V
  float   ballPath;         // cm, -1 = unbekannt
  int32_t strategie;
  uint8_t hasBall;
} LinkPacket;

class esp_link {
    private:
        void setLed(bool on);
        void updateLed();
        elapsedMillis last_led;
        bool ledState = false;

        static void recvCallback(const uint8_t *mac, const uint8_t *data, int len);
        static esp_link *instance;

        void sendPacket(const uint8_t *dest, uint8_t type);
        bool addPeer(const uint8_t *mac);
        void handlePacket(const uint8_t *mac, const LinkPacket &p);
        void disconnect();

        uint8_t peerMac[6] = {0};
        bool havePeer = false;

        // Empfangspuffer (Callback -> update)
        portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
        volatile bool rxPending = false;
        uint8_t rxMac[6];
        LinkPacket rxPacket;

        elapsedMillis last_rx;
        elapsedMillis last_hello;
        elapsedMillis last_send;
        elapsedMillis mac_reading;

    public:
        float x2 = -1;           // Feldposition anderer Roboter [cm], -1 = unbekannt
        float y2 = -1;
        float Ball_x2 = -1;      // Ballposition laut anderem Roboter [cm]
        float Ball_y2 = -1;
        float Battery2 = 0;      // Akkuspannung anderer Roboter [V]
        float BallPath2 = -1;    // Pfadlaenge anderer Roboter zum Ball [cm], -1 = unbekannt

        float x = -1;            // Feldposition eigener Roboter [cm]
        float y = -1;
        float Ball_x = -1;       // Ballposition eigener Roboter [cm]
        float Ball_y = -1;
        float Battery = 0;       // Akkuspannung eigener Roboter [V]
        float BallPath = -1;     // Pfadlaenge eigener Roboter zum Ball [cm]

        bool hasBall = false;    // LDR eigener Roboter
        bool hasBall2 = false;   // LDR anderer Roboter

        int32_t Strategie = 0;   // Strategie eigener Roboter
        int32_t Strategie2 = 0;  // Strategie anderer Roboter

        bool Connected = false;        // Status
        uint16_t lastConnectionMs = 0; // Zeit seit letzter empfangener Nachricht

        void update();
        void begin();
        void send();                   // sendet DATA (nur bei Verbindung)
        void reset() { disconnect(); } // Verbindung verwerfen (SensorGuard: ESP-NOW abgeschaltet)
};