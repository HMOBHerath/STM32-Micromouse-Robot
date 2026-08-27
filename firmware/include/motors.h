#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>

void Motors_Init(void);
void Motor_SetLeftSpeed(int16_t speed);
void Motor_SetRightSpeed(int16_t speed);
void Motors_StopAll(void);

#endif