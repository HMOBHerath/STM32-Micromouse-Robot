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
