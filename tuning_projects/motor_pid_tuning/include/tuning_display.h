#pragma once
#include <Arduino.h>

void TuningDisplay_Init();
void TuningDisplay_Update(const char* title, const char* state, const char* reason,
                          float distance, float targetDistance, float leftSpeed,
                          float rightSpeed, uint16_t front, uint16_t left, uint16_t right);

