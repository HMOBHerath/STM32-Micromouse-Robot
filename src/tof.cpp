#include "tof.h"
#include <Wire.h>
#include "config.h" // (Assuming your TOF_SDA_PIN etc. are here)

// FIX 1: Pass the pins directly to the TwoWire constructor (STM32 syntax)
TwoWire I2C_ToF(TOF_SDA_PIN, TOF_SCL_PIN);

// Instantiate sensor objects
Adafruit_VL53L0X tofFront = Adafruit_VL53L0X();
Adafruit_VL53L0X tofLeft = Adafruit_VL53L0X();
Adafruit_VL53L0X tofRight = Adafruit_VL53L0X();

void ToF_Init() {
    // FIX 2: Call begin() empty. 
    I2C_ToF.begin();
    I2C_ToF.setClock(400000); // Optional: matching your original fast clock speed

    // 2. Set all XSHUT pins to output and pull them LOW to reset all sensors
    pinMode(XSHUT_FRONT, OUTPUT);
    pinMode(XSHUT_LEFT, OUTPUT);
    pinMode(XSHUT_RIGHT, OUTPUT);
    
    digitalWrite(XSHUT_FRONT, LOW);
    digitalWrite(XSHUT_LEFT, LOW);
    digitalWrite(XSHUT_RIGHT, LOW);
    delay(10); // Give them time to reset

    // 3. Wake up and assign address to FRONT sensor
    digitalWrite(XSHUT_FRONT, HIGH);
    delay(10);
    tofFront.begin(TOF_ADDR_FRONT, false, &I2C_ToF);

    // 4. Wake up and assign address to LEFT sensor
    digitalWrite(XSHUT_LEFT, HIGH);
    delay(10);
    tofLeft.begin(TOF_ADDR_LEFT, false, &I2C_ToF);

    // 5. Wake up and assign address to RIGHT sensor
    digitalWrite(XSHUT_RIGHT, HIGH);
    delay(10);
    tofRight.begin(TOF_ADDR_RIGHT, false, &I2C_ToF);
}

void ToF_ReadDistances(ToFSensorData &data) {
    VL53L0X_RangingMeasurementData_t measure;

    // Read Front
    tofFront.rangingTest(&measure, false);
    data.frontMM = (measure.RangeStatus != 4) ? measure.RangeMilliMeter : 8190; 

    // Read Left sensor → assign to rightMM (appears right when viewing from back)
    tofLeft.rangingTest(&measure, false);
    data.rightMM = (measure.RangeStatus != 4) ? measure.RangeMilliMeter : 8190;

    // Read Right sensor → assign to leftMM (appears left when viewing from back)
    tofRight.rangingTest(&measure, false);
    data.leftMM = (measure.RangeStatus != 4) ? measure.RangeMilliMeter : 8190;
}