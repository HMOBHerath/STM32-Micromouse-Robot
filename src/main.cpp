#include <Arduino.h>
#include "config.h"
#include "motors.h"
#include "encoders.h"
#include "pid.h"
#include "oled.h"
#include "tof.h"

PID_Controller leftPID;
PID_Controller rightPID;

// ==========================================
// 🛠️ PID TUNING CONSTANTS
// ==========================================
float Kp = 1.0;
float Ki = 0.0;
float Kd = 0.1;
float targetSpeed = 30.0;      

// ==========================================
// 📍 ODOMETRY & MAZE CONSTANTS
// ==========================================
const float WHEEL_CIRC_MM = 150.0;
const float CELL_SIZE_MM = 180.0;   // One cell = 180mm

// ==========================================
// 🔄 STATE MACHINE
// ==========================================
enum RobotState {
    STATE_MOVING_FORWARD, // Driving 18cm
    STATE_READING_SENSORS,// Stopped, reading ToF, updating OLED
    STATE_PAUSING         // Waiting before the next move
};

RobotState currentState = STATE_MOVING_FORWARD;

// --- Odometry ---
float distanceTraveledInCell = 0.0;

// --- Timing ---
unsigned long lastPIDTime = 0;
unsigned long stateChangeTime = 0;
const int PID_INTERVAL = 30;
const unsigned long PAUSE_DURATION = 2000; // 2-second pause to read screen

// --- Encoder & Motor State ---
int32_t prevLeftTicks = 0;
int32_t prevRightTicks = 0;
float speedL = 0;
float speedR = 0;
float currentPwmL = 0;
float currentPwmR = 0;

// --- Sensor Data ---
ToFSensorData tofData;

// ==========================================
// 🔧 HELPER: Reset PID & motor state
// ==========================================
void resetMotorState() {
    Motors_StopAll();
    currentPwmL = 0;
    currentPwmR = 0;
    speedL = 0;
    speedR = 0;
    PID_Init(&leftPID, Kp, Ki, Kd);
    PID_Init(&rightPID, Kp, Ki, Kd);
    prevLeftTicks = Encoder_GetLeftTicks();
    prevRightTicks = Encoder_GetRightTicks();
    distanceTraveledInCell = 0.0;
}

// ==========================================
// 🚀 SETUP
// ==========================================
void setup() {
    delay(500);
    
    // NOTE: Removed Wire.begin() from here! 
    // OLED_Init() handles the primary I2C bus setup, 
    // and ToF_Init() handles the secondary I2C bus setup.

    Motors_Init();
    Encoders_Init();
    
    // 1. Initialize OLED first (Primary I2C)
    OLED_Init();
    
    // 2. Initialize Sensors (Secondary I2C)
    ToF_Init();

    PID_Init(&leftPID, Kp, Ki, Kd);
    PID_Init(&rightPID, Kp, Ki, Kd);

    // Initial OLED message before starting
    OLED_PrintToFTelemetry(0, 0, 0); 

    // 3-second delay to place the mouse on the floor
    delay(3000);

    resetMotorState();
    currentState = STATE_MOVING_FORWARD;
}

// ==========================================
// ♾️ MAIN LOOP
// ==========================================
void loop() {
    unsigned long currentMillis = millis();

    // =============================================
    // PID & MOVEMENT LOOP
    // =============================================
    if (currentMillis - lastPIDTime >= PID_INTERVAL) {
        lastPIDTime = currentMillis;

        // Read Encoders
        int32_t currentLeftTicks = Encoder_GetLeftTicks();
        int32_t currentRightTicks = Encoder_GetRightTicks();

        speedL = currentLeftTicks - prevLeftTicks;
        speedR = currentRightTicks - prevRightTicks;

        prevLeftTicks = currentLeftTicks;
        prevRightTicks = currentRightTicks;

        if (currentState == STATE_MOVING_FORWARD) {
            float mmMovedLeft = (speedL / TICKS_PER_REV_LEFT) * WHEEL_CIRC_MM;
            float mmMovedRight = (speedR / TICKS_PER_REV_RIGHT) * WHEEL_CIRC_MM;
            float mmMoved = (mmMovedLeft + mmMovedRight) / 2.0;
            distanceTraveledInCell += mmMoved;

            if (distanceTraveledInCell >= CELL_SIZE_MM) {
                // We reached 18cm. Stop and switch to reading state.
                resetMotorState();
                currentState = STATE_READING_SENSORS;
            } else {
                // Keep moving and applying PID
                float pidOutL = PID_Calculate(&leftPID, targetSpeed, speedL);
                float pidOutR = PID_Calculate(&rightPID, targetSpeed, speedR);

                currentPwmL += pidOutL;
                currentPwmR += pidOutR;

                // Straight-line correction
                float straightKp = 0.5;
                float correction = straightKp * (speedL - speedR);
                currentPwmL -= correction;
                currentPwmR += correction;

                currentPwmL = constrain(currentPwmL, -255, 255);
                currentPwmR = constrain(currentPwmR, -255, 255);

                Motor_SetLeftSpeed((int16_t)currentPwmL);
                Motor_SetRightSpeed((int16_t)currentPwmR);
            }
        }
    }

    // =============================================
    // STATE: READING SENSORS
    // =============================================
    if (currentState == STATE_READING_SENSORS) {
        
        uint32_t sumFront = 0, sumLeft = 0, sumRight = 0;
        const int NUM_SAMPLES = 5; // Take 5 quick readings

        for (int i = 0; i < NUM_SAMPLES; i++) {
            ToF_ReadDistances(tofData);
            
            // Ignore completely out-of-bounds spikes
            if (tofData.frontMM < 8000) sumFront += tofData.frontMM;
            if (tofData.leftMM < 8000) sumLeft += tofData.leftMM;
            if (tofData.rightMM < 8000) sumRight += tofData.rightMM;
            
            delay(10); // Tiny delay between samples to allow sensor to pulse
        }

        // Get the standard average
        uint16_t avgFront = sumFront / NUM_SAMPLES;
        uint16_t avgLeft = sumLeft / NUM_SAMPLES;
        uint16_t avgRight = sumRight / NUM_SAMPLES;
        
        // Print strictly to OLED
        OLED_PrintToFTelemetry(avgFront, avgLeft, avgRight);
        
        // Move to Pause state
        currentState = STATE_PAUSING;
        stateChangeTime = millis();
    }

    // =============================================
    // STATE: PAUSING
    // =============================================
    if (currentState == STATE_PAUSING) {
        if (millis() - stateChangeTime >= PAUSE_DURATION) {
            // Pause is over, restart the forward movement
            resetMotorState();
            currentState = STATE_MOVING_FORWARD;
        }
    }
}