#ifndef BMI160_GYRO_H
#define BMI160_GYRO_H

#include <Arduino.h>

// Gyro state retained from the separately tested BMI160 program.
extern float gyroBiasZ;
extern float correctedGyroZ;
extern float currentHeading;

// Initializes the BMI160 and calibrates its stationary Z-axis bias.
// The robot must remain still while this function runs.
bool BMI160Gyro_Init();

// Reads the gyro when its 100 Hz sample interval is due and integrates heading.
// Returns false only when a due BMI160 read fails.
bool BMI160Gyro_Update();

#endif
