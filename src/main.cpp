#include <Arduino.h>
#include "config.h"
#include "motors.h"
#include "encoders.h"
#include "pid.h"
#include "oled.h"
#include "tof.h"
#include "wall_pid.h" 

PID_Controller leftPID;
PID_Controller rightPID;

// ==========================================
// 🛠️ PID TUNING CONSTANTS
// ==========================================
float Kp = 1.0;
float Ki = 0.0;
float Kd = 0.1;
float targetSpeed = 30.0;      

float wall_Kp = 2.0; // Wall follow Proportional
float wall_Kd = 0.2; // Wall follow Derivative

// ==========================================
// 📍 ODOMETRY & MAZE CONSTANTS
// ==========================================
const float WHEEL_CIRC_MM = 150.0;
const float CELL_SIZE_MM = 180.0;   

enum RobotState {
    STATE_MOVING_FORWARD, 
    STATE_READING_SENSORS,
    STATE_PAUSING         
};

RobotState currentState = STATE_MOVING_FORWARD;

// --- Tracking Variables ---
float distanceTraveledInCell = 0.0;
unsigned long lastPIDTime = 0;
unsigned long stateChangeTime = 0;
const int PID_INTERVAL = 30;
const unsigned long PAUSE_DURATION = 2000; 

int32_t prevLeftTicks = 0;
int32_t prevRightTicks = 0;
float speedL = 0, speedR = 0;
float currentPwmL = 0, currentPwmR = 0;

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
    WallPID_Init(wall_Kp, wall_Kd); // Reset Wall PID memory
    prevLeftTicks = Encoder_GetLeftTicks();
    prevRightTicks = Encoder_GetRightTicks();
    distanceTraveledInCell = 0.0;
}

// ==========================================
// 🚀 SETUP
// ==========================================
void setup() {
    delay(500);
    
    Motors_Init();
    Encoders_Init();
    OLED_Init();
    ToF_Init();

    PID_Init(&leftPID, Kp, Ki, Kd);
    PID_Init(&rightPID, Kp, Ki, Kd);
    WallPID_Init(wall_Kp, wall_Kd);

    OLED_PrintToFTelemetry(0, 0, 0); 
    delay(3000);

    resetMotorState();
    currentState = STATE_MOVING_FORWARD;
}

// ==========================================
// ♾️ MAIN LOOP
// ==========================================
void loop() {
    unsigned long currentMillis = millis();

    if (currentMillis - lastPIDTime >= PID_INTERVAL) {
        lastPIDTime = currentMillis;

        // 1. Update Encoders
        int32_t currentLeftTicks = Encoder_GetLeftTicks();
        int32_t currentRightTicks = Encoder_GetRightTicks();

        speedL = currentLeftTicks - prevLeftTicks;
        speedR = currentRightTicks - prevRightTicks;

        prevLeftTicks = currentLeftTicks;
        prevRightTicks = currentRightTicks;

        if (currentState == STATE_MOVING_FORWARD) {
            // 2. Odometry Math
            float mmMovedLeft = (speedL / TICKS_PER_REV_LEFT) * WHEEL_CIRC_MM;
            float mmMovedRight = (speedR / TICKS_PER_REV_RIGHT) * WHEEL_CIRC_MM;
            float mmMoved = (mmMovedLeft + mmMovedRight) / 2.0;
            
            // Absolute value ensures distance strictly increases
            distanceTraveledInCell += abs(mmMoved);

            if (distanceTraveledInCell >= CELL_SIZE_MM) {
                resetMotorState();
                currentState = STATE_READING_SENSORS;
            } else {
                // 3. Read Sensors On-The-Fly for Wall PID
                ToF_ReadDistances(tofData);
                
                // SENSORS POINT STRAIGHT: Raw data IS the true lateral distance
                // Apply 25mm offset correction for left side only
                float lateralLeft = tofData.rightMM + 25.0;
                float lateralRight = tofData.leftMM;
                
                // 4. Calculate Base Speed PID
                float pidOutL = PID_Calculate(&leftPID, targetSpeed, speedL);
                float pidOutR = PID_Calculate(&rightPID, targetSpeed, speedR);

                // Update the persistent base speed (Do NOT add steering here)
                currentPwmL += pidOutL;
                currentPwmR += pidOutR;

                // 5. Apply Encoder Straight-Line Correction
                float straightKp = 0.5;
                float encoderCorrection = straightKp * (speedL - speedR);
                
                // 6. Apply Wall Distance Correction 
                float wallCorrection = WallPID_Calculate(lateralLeft, lateralRight);

                // FIXED: Create temporary variables for the final output
                // so the steering correction does not accumulate infinitely!
                float finalPwmL = currentPwmL - (encoderCorrection + wallCorrection);
                float finalPwmR = currentPwmR + (encoderCorrection + wallCorrection);

                finalPwmL = constrain(finalPwmL, -255, 255);
                finalPwmR = constrain(finalPwmR, -255, 255);

                Motor_SetLeftSpeed((int16_t)finalPwmL);
                Motor_SetRightSpeed((int16_t)finalPwmR);
            }
        }
    }

    if (currentState == STATE_READING_SENSORS) {
        // Just take one solid average to print to OLED when stopped
        ToF_ReadDistances(tofData);
        
        // Pass the RAW distances to the OLED as requested
        OLED_PrintToFTelemetry(tofData.frontMM, tofData.leftMM, tofData.rightMM);
        
        currentState = STATE_PAUSING;
        stateChangeTime = millis();
    }

    if (currentState == STATE_PAUSING) {
        if (millis() - stateChangeTime >= PAUSE_DURATION) {
            resetMotorState();
            currentState = STATE_MOVING_FORWARD;
        }
    }
}