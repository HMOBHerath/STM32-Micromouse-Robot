#pragma once
#include <stdint.h>
#include <stddef.h>
#include <algorithm>
#include <cmath>
#include <string>
using std::min;
using std::max;
using std::isfinite;
#define constrain(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))
#define PB1 1
#define PB15 15
#define PC13 13
#define HIGH 1
#define LOW 0
#define INPUT_PULLUP 2
#define OUTPUT 1
uint32_t millis();
uint32_t micros();
void pinMode(uint32_t, uint32_t);
int digitalRead(uint32_t);
void digitalWrite(uint32_t, uint32_t);

struct FakeSerial {
    std::string rx;
    std::string tx;
    int capacity = 64;
    void begin(unsigned long) {}
    int available() { return (int)rx.size(); }
    int availableForWrite() { return capacity; }
    int read() { unsigned char c = rx.front(); rx.erase(0, 1); return c; }
    size_t write(const uint8_t* data, size_t size) { tx.append((const char*)data, size); return size; }
    template <typename T> void print(T) {}
    template <typename T> void println(T) {}
    void println(float, int) {}
};
extern FakeSerial Serial;
