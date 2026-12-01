#include <Arduino.h>
#include "esp_link.h"
#include "AmazingMusic.h"
#include "comProtokol.h"

esp_link espLink;   // "link" kollidiert mit POSIX link() aus unistd.h

amazingMusic music;

void setup() {
  Serial.begin(115200);
  comProtokol::init();
  music.connect(2);
  music.loadSongs();
  espLink.begin();

  analogWrite(2, 440); 
  delay(150);
  analogWrite(2, 0);

  do {
    comProtokol::connect();
  } while (!comProtokol::isConnected());

  delay(100);

  analogWrite(2, 440); 
  delay(150);
  analogWrite(2, 0);
  delay(50);
  analogWrite(2, 554); 
  delay(150);
  analogWrite(2, 0);
  delay(50);
  analogWrite(2, 659); 
  delay(150);
  analogWrite(2, 0);  
}

void loop() {
  espLink.update();
  music.update();

  uint8_t data[10] = {espLink.x2, espLink.y2, espLink.Ball_x2, espLink.Ball_y2, espLink.hasBall2, espLink.Strategie2, 0, 0, 0, 0};
  comProtokol::sendData(data, sizeof(data));
  uint8_t rxdata[10] = {0};
  comProtokol::receiveData(rxdata, sizeof(rxdata));

  
}