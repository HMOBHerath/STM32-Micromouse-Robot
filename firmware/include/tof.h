#ifndef TOF_H
#define TOF_H

#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include "config.h"

const uint16_t TOF_TIMEOUT_MM = 8190;

// Struct to hold sensor readings
struct ToFSensorData {
    uint16_t frontMM;
    uint16_t leftMM;
    uint16_t rightMM;
    bool frontValid;       // Latest read had no timeout/I2C error, including no target.
    bool leftValid;
    bool rightValid;
    uint32_t timeFrontUs;   // Time for front sensor reading in microseconds
    uint32_t timeLeftUs;    // Time for left sensor reading in microseconds
    uint32_t timeRightUs;   // Time for right sensor reading in microseconds
    uint32_t lastValidFrontMs; // Last successful front response, including no target.
};

void ToF_Init();
void ToF_ReadDistances(ToFSensorData &data);

#endif
