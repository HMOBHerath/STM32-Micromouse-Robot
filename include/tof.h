#ifndef TOF_H
#define TOF_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include "config.h"

// Struct to hold sensor readings
// Front: Points forward
// Left: Points perpendicular to left side
// Right: Points perpendicular to right side
struct ToFSensorData {
    uint16_t frontMM;
    uint16_t leftMM;
    uint16_t rightMM;
};

void ToF_Init();
void ToF_ReadDistances(ToFSensorData &data);

#endif