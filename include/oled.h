#ifndef OLED_H
#define OLED_H

#include <Arduino.h>

// Function prototypes
void OLED_Init();
void OLED_PrintPIDTelemetry(float Kp, float Kd, float targetSpeed, float speedL, float speedR, float currentPwmL, float currentPwmR, float distance, bool isMoving);
void OLED_PrintStateTelemetry(const char* title, float progress, float target, float speedL, float speedR);

#endif