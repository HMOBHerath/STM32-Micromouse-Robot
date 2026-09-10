#pragma once
#include <stdint.h>
#include <cstdlib>
#include <algorithm>
using std::min;
using std::max;
using std::abs;
#define constrain(value, low, high) ((value) < (low) ? (low) : ((value) > (high) ? (high) : (value)))
uint32_t millis();
uint32_t micros();
void delay(uint32_t ms);
#define PB1 1
#define PB15 15
#define PC13 13
#define OUTPUT 1
#define INPUT_PULLUP 2
#define LOW 0
#define HIGH 1
void pinMode(uint32_t pin, uint32_t mode);
int digitalRead(uint32_t pin);
void digitalWrite(uint32_t pin, uint32_t value);
