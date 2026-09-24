#include "tof.h"
#include <Wire.h>
#include "config.h"

// Secondary I2C bus for TOF sensors (STM32 syntax)
TwoWire I2C_ToF(TOF_SDA_PIN, TOF_SCL_PIN);

// Pololu VL53L0X sensor objects
VL53L0X tofFront;
VL53L0X tofLeft;
VL53L0X tofRight;

void ToF_Init() {
    I2C_ToF.begin();
    I2C_ToF.setClock(400000); // 400kHz fast mode

    // 1. Set all XSHUT pins to output and pull them LOW to reset all sensors
    pinMode(XSHUT_FRONT, OUTPUT);
    pinMode(XSHUT_LEFT, OUTPUT);
    pinMode(XSHUT_RIGHT, OUTPUT);

    digitalWrite(XSHUT_FRONT, LOW);
    digitalWrite(XSHUT_LEFT, LOW);
    digitalWrite(XSHUT_RIGHT, LOW);
    delay(10); // Give them time to reset

    // 2. Wake up and assign address to FRONT sensor
    digitalWrite(XSHUT_FRONT, HIGH);
    delay(10);
    tofFront.setBus(&I2C_ToF);
    tofFront.init();
    tofFront.setTimeout(30);
    tofFront.setAddress(TOF_ADDR_FRONT);

    // 3. Wake up and assign address to LEFT sensor
    digitalWrite(XSHUT_LEFT, HIGH);
    delay(10);
    tofLeft.setBus(&I2C_ToF);
    tofLeft.init();
    tofLeft.setTimeout(30);
    tofLeft.setAddress(TOF_ADDR_LEFT);

    // 4. Wake up and assign address to RIGHT sensor
    digitalWrite(XSHUT_RIGHT, HIGH);
    delay(10);
    tofRight.setBus(&I2C_ToF);
    tofRight.init();
    tofRight.setTimeout(30);
    tofRight.setAddress(TOF_ADDR_RIGHT);

    // 5. Use a 20 ms timing budget and timed continuous ranging.
    tofFront.setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);
    tofLeft.setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);
    tofRight.setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);

    tofFront.startContinuous(TOF_INTERMEASUREMENT_PERIOD_MS);
    tofLeft.startContinuous(TOF_INTERMEASUREMENT_PERIOD_MS);
    tofRight.startContinuous(TOF_INTERMEASUREMENT_PERIOD_MS);
}

void ToF_ReadDistances(ToFSensorData &data) {
    // Read Front sensor (continuous mode)
    uint32_t t1 = micros();
    uint16_t frontRange = tofFront.readRangeContinuousMillimeters();
    data.timeFrontUs = micros() - t1;
    bool frontTimedOut = tofFront.timeoutOccurred();
    data.frontValid = !frontTimedOut && tofFront.last_status == 0;
    if (data.frontValid) {
        // A completed no-target measurement is fresh, but is not a wall distance.
        // Apply the 15 mm offset only to in-range readings; clamp at zero.
        data.frontMM = frontRange < TOF_TIMEOUT_MM
            ? (frontRange > 15 ? frontRange - 15 : 0)
            : TOF_TIMEOUT_MM;
        data.lastValidFrontMs = millis();
    }

    // Read Left sensor → assign to rightMM (appears right when viewing from back)
    uint32_t t2 = micros();
    uint16_t leftRange = tofLeft.readRangeContinuousMillimeters();
    data.timeLeftUs = micros() - t2;
    data.leftValid = !tofLeft.timeoutOccurred() && leftRange < TOF_TIMEOUT_MM;
    if (data.leftValid) {
        data.leftMM = leftRange > 5 ? leftRange - 5 : 0;
    }

    // Read Right sensor → assign to rightMM (appears right when viewing from back)
    uint32_t t3 = micros();
    uint16_t rightRange = tofRight.readRangeContinuousMillimeters();
    data.timeRightUs = micros() - t3;
    data.rightValid = !tofRight.timeoutOccurred() && rightRange < TOF_TIMEOUT_MM;
    if (data.rightValid) {
        data.rightMM = rightRange;
    }
}
