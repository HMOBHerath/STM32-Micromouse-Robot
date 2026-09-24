#ifndef ENCODERS_H
#define ENCODERS_H

#include <Arduino.h>

void Encoders_Init(void);
int32_t Encoder_GetLeftTicks(void);
int32_t Encoder_GetRightTicks(void);
void Encoders_Reset(void);

#endif