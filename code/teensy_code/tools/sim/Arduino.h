#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cstdio>
#include <cstdarg>
#include <algorithm>
#define PI 3.14159265358979f
#define DEG_TO_RAD 0.017453292519943295f
#define RAD_TO_DEG 57.29577951308232f
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0
uint32_t millis();
uint32_t micros();
void digitalWrite(int pin, int v);
int digitalRead(int pin);
int analogRead(int pin);
inline void pinMode(int, int) {}
inline void delay(int) {}
#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
#ifndef min
#define min(a, b) ((a) < (b) ? (a) : (b))
#endif
#ifndef max
#define max(a, b) ((a) > (b) ? (a) : (b))
#endif
struct SerialMock
{
    void begin(int) {}
    void printf(const char *f, ...)
    {
        va_list ap;
        va_start(ap, f);
        vprintf(f, ap);
        va_end(ap);
    }
};
extern SerialMock Serial;
