#include <Arduino.h>
#include <AmazingMusic.h>

amazingMusic Music;

elapsedMillis mytime;

void setup()
{
    pinMode(2, OUTPUT);
    digitalWrite(2, LOW);
    pinMode(3, INPUT);

    Serial.begin(115200);
    Music.connect(2);
    amazingSongs[0] = AlleMeineEntchen;
    Music.loadSongs();
    
    analogWrite(2, Music.getFrequency(NOTE_C4));
    delay(1000);
    analogWrite(2, Music.getFrequency(NOTE_D4));
    delay(1000);
    analogWrite(2, Music.getFrequency(NOTE_C5));
    delay(1000);
    analogWrite(2, 0);

    
    
    mytime = 0;



}

void loop()
{
    Music.update();
    if (digitalRead(3) == LOW)
    {
        analogWrite(2, 0);
    }

    if (millis() % 100 < 2)
    {
        Serial.print("Time: ");
        Serial.println(mytime);
    }

    if (mytime >= 10000 && mytime < 10005)
    {
        Music.startSong(0);
        Serial.println("Starting song: Alle Meine Entchen");
    }

    delay(2);
}