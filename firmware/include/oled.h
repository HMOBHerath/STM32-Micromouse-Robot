#ifndef OLED_H
#define OLED_H

#include <Arduino.h>

// Function prototypes
void OLED_Init();
void OLED_PrintFrontStatus(uint8_t robotX, uint8_t robotY, const char* status,
                          uint16_t frontMM, bool frontValid, bool frontRecent);
void OLED_PrintPIDTelemetry(float Kp, float Kd, float targetSpeedMMps, float speedLeftMMps, float speedRightMMps, float currentPwmL, float currentPwmR, float distance, bool isMoving);
void OLED_PrintStateTelemetry(const char* title, float progress, float target, float speedLeftMMps, float speedRightMMps);
void OLED_PrintToFTelemetry(uint16_t front, uint16_t left, uint16_t right);
void OLED_PrintTOFTime(uint32_t timeUs);
void OLED_PrintTOFSensorTimes(uint32_t timeFrontUs, uint32_t timeLeftUs, uint32_t timeRightUs);
void OLED_PrintPosition(uint8_t robotX, uint8_t robotY, uint8_t heading, const char* status,
                        float distanceMM, int32_t leftTicks, int32_t rightTicks);
void OLED_PrintMaze(uint8_t robotX, uint8_t robotY, uint8_t heading);

#endif
