#include <Arduino.h>
#include "comProtokoll.h"
#include "elapsedMillis.h"
#include "systemlib.h"
#include "esp_link.h"
#include <SensorGuard.h>

systemlib sys;
esp_link esplink;
elapsedMillis Debug_tim;
elapsedMicros cycle_tim;
SensorGuard gLink("ESP-NOW", SG_BUDGET_LINK_US, 3, SG_RETRY_MS, SG_RETRY_MAX_MS);

int cycle;

void setup() {
    //Serial.begin(115200);
    //Serial.setTxTimeoutMs(0);   // nicht warten, Ausgabe verwerfen wenn kein PC mitliest

    sys.initialize();
    sys.guards.add(gLink, SB_ESP_LINK);
    esplink.begin();

    pinMode(2,OUTPUT); // Buzzer
    pinMode(3,INPUT); // Schalter

    delay(200);
    digitalWrite(2, HIGH);
    delay(100);
    digitalWrite(2, LOW); // init is done
}

void loop() {
    cycle_tim = 0;
    sys.readSensors();
    // Eigene Daten (Position vom ESP, Rest vom Teensy) -> ESP-NOW
    DataSync &ds = sys.datasync;
    esplink.x         = ds.PositionX;
    esplink.y         = ds.PositionY;
    esplink.Ball_x    = ds.BallPositionX;
    esplink.Ball_y    = ds.BallPositionY;
    esplink.hasBall   = ds.hasBall;
    esplink.Strategie = ds.Strategie;
    esplink.Battery   = ds.BatteryVoltage;
    esplink.BallPath  = ds.BallPath;

    // ESP-NOW-Link: vom SensorGuard abgeschaltet -> nicht mehr bedienen, Verbindung verwerfen
    if (gLink.allow()) {
        gLink.begin();
        esplink.update();
        gLink.end();
        ds.poll();   // ESP-NOW darf bis zu SG_BUDGET_LINK_US dauern: Link nicht verhungern lassen
    } else if (esplink.Connected) {
        esplink.reset();
    }

    // Partnerdaten ESP-NOW -> Teensy
    ds.espCon          = esplink.Connected;
    ds.PositionX2      = esplink.x2;
    ds.PositionY2      = esplink.y2;
    ds.BallPositionX2  = esplink.Ball_x2;
    ds.BallPositionY2  = esplink.Ball_y2;
    ds.hasBall2        = esplink.hasBall2;
    ds.Strategie2      = esplink.Strategie2;
    ds.BatteryVoltage2 = esplink.Battery2;
    ds.BallPath2       = esplink.BallPath2;

    sys.datasync.Cycle_time = cycle;

    /*Serial.print("RadarVo : ");
    Serial.println(sys.giveRadar(RadarVo).DistRaw);
    Serial.print("RadarRe : ");
    Serial.println(sys.giveRadar(RadarRe).DistRaw);
    Serial.print("RadarLi : ");
    Serial.println(sys.giveRadar(RadarLi).DistRaw);
    Serial.print("RadarHi : ");
    Serial.println(sys.giveRadar(RadarHi).DistRaw);*/

    //delay(10);

    cycle = cycle_tim;
    sys.guards.endCycle((uint32_t)cycle); // bei Zyklus > CYCLE_WARN_US: Verursacher unter den Sensoren abschalten

    // Min/Mittel/Max der loop()-Dauer ueber 1 s -> an den Teensy (der gibt sie aus)
    static uint32_t wMin = 0xFFFFFFFFu, wMax = 0, wN = 0, wStartMs = 0;
    static uint64_t wSum = 0;
    const uint32_t c = (uint32_t)cycle;
    if (c < wMin) wMin = c;
    if (c > wMax) wMax = c;
    wSum += c;
    wN++;
    if (millis() - wStartMs >= 1000) {
        sys.datasync.Cycle_min = (int32_t)wMin;
        sys.datasync.Cycle_avg = (int32_t)(wSum / wN);
        sys.datasync.Cycle_max = (int32_t)wMax;
        wMin = 0xFFFFFFFFu; wMax = 0; wSum = 0; wN = 0;
        wStartMs = millis();
    }
}