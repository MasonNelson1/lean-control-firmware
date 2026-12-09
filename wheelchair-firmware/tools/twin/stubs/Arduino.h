#pragma once
// Twin stand-in for the Teensy core: just enough of Arduino.h for src/main.cpp
// to compile unchanged on the laptop. The twin sets twinMillis and the four
// seat channels (twinAnalog[pin]); everything else does nothing.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

inline uint32_t twinMillis = 0;
inline uint32_t millis() { return twinMillis; }
inline uint32_t micros() { return twinMillis * 1000u; }
inline void delay(unsigned long) {}
inline void delayMicroseconds(unsigned int) {}

constexpr uint8_t A0 = 14, A1 = 15, A14 = 38, A15 = 39, A16 = 40, A17 = 41;
constexpr int LOW = 0, HIGH = 1;
constexpr int INPUT = 0, OUTPUT = 1, INPUT_PULLUP = 2, CHANGE = 4;
inline int twinAnalog[64]{};
inline int analogRead(uint8_t pin) { return twinAnalog[pin]; }
inline void analogReadResolution(int) {}
inline void analogReadAveraging(int) {}
inline void pinMode(uint8_t, int) {}
inline void digitalWrite(uint8_t, int) {}
inline int digitalRead(uint8_t) { return HIGH; } // buttons pull low: HIGH = not pressed
inline int digitalReadFast(uint8_t) { return HIGH; }
inline int digitalPinToInterrupt(uint8_t pin) { return pin; }
inline void attachInterrupt(int, void (*)(), int) {}
inline void noInterrupts() {}
inline void interrupts() {}

template <class T> inline T constrain(T value, T low, T high) { return std::min(high, std::max(low, value)); }
using std::max;
using std::min;

// Serial / Serial1: writes are thrown away, the TX buffer always has room.
struct TwinSerial
{
    void begin(unsigned long) {}
    void addMemoryForWrite(void *, size_t) {}
    void addMemoryForRead(void *, size_t) {}
    int availableForWrite() const { return 4096; }
    int available() const { return 0; }
    int read() { return -1; }
    size_t write(uint8_t) { return 1; }
    size_t write(const uint8_t *, size_t n) { return n; }
    size_t write(const char *s) { return strlen(s); }
    void flush() {}
    explicit operator bool() const { return true; }
};
inline TwinSerial Serial, Serial1;

// Teensy 4.1 registers main.cpp reads for its DBG SYS line.
inline uint32_t FLEXCAN1_ECR = 0;
inline float tempmonGetTemp() { return 40.0f; }
