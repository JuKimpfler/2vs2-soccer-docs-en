#include "Utils.h"
#include <math.h>

Utilslib Util;

bool Utilslib::Range(float Value , float min , float max){
    return (Value >= min && Value <= max);
}

float Utilslib::AMap( float Angle ){
    //switch to 0, 360 for modulo operation, then back to +- 180
    return 180.0f - fmodf(fmodf(180.0f - Angle, 360.0f) + 360.0f, 360.0f);
}

float Utilslib::DirOf( float dx , float dy ){
    // gleiche Konvention wie Heading und Ballwinkel: 0° = Spielrichtung (+Y),
    // positiv = gegen den Uhrzeigersinn (nach links, -X). Ergebnis in +-180°.
    // (0, 0) liefert 0.
    return atan2f(-dx, dy) * (180.0f / (float)M_PI);
}