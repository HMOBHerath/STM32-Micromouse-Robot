#ifndef TOF_H
#define TOF_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include "config.h"

// Struct to hold sensor readings
struct ToFSensorData {
    uint16_t frontMM;
    uint16_t leftMM;
    uint16_t rightMM;
};

void ToF_Init();
void ToF_ReadDistances(ToFSensorData &data);

#endif