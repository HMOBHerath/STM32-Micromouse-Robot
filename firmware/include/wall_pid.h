#ifndef WALL_PID_H
#define WALL_PID_H

#include <Arduino.h>

void WallPID_Init(float kp, float kd);
float WallPID_Calculate(float lateralLeftMM, float lateralRightMM);

#endif