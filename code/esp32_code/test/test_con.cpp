#include <Arduino.h>
#include <esp_link.h>

esp_link espLink;   // "link" kollidiert mit POSIX link() aus unistd.h


void setup()
{
  Serial.begin(115200);
  delay(1000);       // Zeit, damit der Serial-Monitor sich verbinden kann
  espLink.begin();
}

void loop()
{
  espLink.update();

  espLink.Ball_x = 33;

  //Serial.println(espLink.Ball_x2);
}