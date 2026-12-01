#pragma once
#include <Arduino.h>
class elapsedMillis { uint32_t t0; public: elapsedMillis():t0(millis()){} operator uint32_t() const {return millis()-t0;} elapsedMillis& operator=(uint32_t v){t0=millis()-v;return *this;} };
class elapsedMicros { uint32_t t0; public: elapsedMicros():t0(micros()){} operator uint32_t() const {return micros()-t0;} elapsedMicros& operator=(uint32_t v){t0=micros()-v;return *this;} };
