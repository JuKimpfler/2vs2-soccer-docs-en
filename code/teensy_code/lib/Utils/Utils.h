#pragma once
#include <Arduino.h>
#include "elapsedMillis.h"

class Timer{
    public:
        elapsedMillis cycle;
        elapsedMillis power;   // drosselt die INA219-Abfrage fuer die PDS-Kanaele
        elapsedMicros cycle_us;
        elapsedMillis BNOCalib;
        elapsedMillis debug;
};

class Utilslib
{
    public:
        bool Range(float Value , float min , float max); // is in Range
        float AMap( float Angle ); // Angle maping to +- 180°
        float DirOf( float dx , float dy ); // Richtung des Vektors (dx, dy) [Grad, +-180]: 0 = +Y, positiv = links
};

extern Utilslib Util;