#ifndef OLED_H
#define OLED_H

#include <Arduino.h>

void OLED_Init(void);
void OLED_PrintPIDTelemetry(float kp, float kd, float target, float speedL, float speedR, float pwmL, float pwmR);

#endif // OLED_H