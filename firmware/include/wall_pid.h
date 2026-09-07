#ifndef WALL_PID_H
#define WALL_PID_H

#include <Arduino.h>

void WallPID_Init(float kp, float kd);
void WallPID_Reset();
float WallPID_CalculateFromError(float error);

#endif
