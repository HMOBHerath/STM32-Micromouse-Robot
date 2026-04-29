#include <Arduino.h>
#include "config.h"
#include "motors.h"
#include "encoders.h"
#include "pid.h"
#include "oled.h"

PID_Controller leftPID;
PID_Controller rightPID;

// ==========================================
// 🛠️ PID TUNING CONSTANTS
// ==========================================
float Kp = 1.0;
float Ki = 0.0;
float Kd = 0.1;
float targetSpeed = 30.0; // Goal: 50 ticks every 50ms

// ==========================================
// 📍 ODOMETRY & MAZE CONSTANTS
// ==========================================
const float WHEEL_CIRC_MM = 150;  // Update this to your exact wheel circumference!
// TICKS_PER_REV_LEFT and TICKS_PER_REV_RIGHT are now in config.h
const float CELL_SIZE_MM = 180.0;   // One micromouse cell is 180mm (18cm)

float distanceTraveledInCell = 0.0; 

// --- The State Machine Flag ---
bool isMoving = true; 
unsigned long stopTime = 0;            // Timestamp when we stopped
const unsigned long STOP_DURATION = 2000; // Pause for 2 seconds between cells

// --- Timing Variables ---
unsigned long lastPIDTime = 0;
unsigned long lastOLEDTime = 0;
const int PID_INTERVAL = 30;   
const int OLED_INTERVAL = 200; 

// --- State Variables ---
int32_t prevLeftTicks = 0;
int32_t prevRightTicks = 0;
float speedL = 0;
float speedR = 0;
float currentPwmL = 0;
float currentPwmR = 0;

void setup() {
    Motors_Init();
    Encoders_Init();
    
    // Initialize serial for debugging
    Serial.begin(115200);
    delay(500);
    Serial.println("\n\n=== Micromouse Startup ===");
    
    OLED_Init();
    // Show an initial telemetry screen to verify OLED is working
    OLED_PrintPIDTelemetry(Kp, Kd, targetSpeed, 0, 0, 0, 0, 0.0, false);

    PID_Init(&leftPID, Kp, Ki, Kd);
    PID_Init(&rightPID, Kp, Ki, Kd);

    // 3-second delay to set the mouse on the floor
    delay(3000); 
}

void loop() {
    unsigned long currentMillis = millis();

    // --- 1. The PID Loop (Every 50ms) ---
    if (currentMillis - lastPIDTime >= PID_INTERVAL) {
        lastPIDTime = currentMillis;

        int32_t currentLeftTicks = Encoder_GetLeftTicks();
        int32_t currentRightTicks = Encoder_GetRightTicks();

        speedL = currentLeftTicks - prevLeftTicks;
        speedR = currentRightTicks - prevRightTicks;

        prevLeftTicks = currentLeftTicks;
        prevRightTicks = currentRightTicks;

        // --- ODOMETRY MATH ---
        // Calculate how many millimeters we moved in the last 50ms
        // Using separate encoder resolutions for left and right motors
        float mmMovedLeft = (speedL / TICKS_PER_REV_LEFT) * WHEEL_CIRC_MM;
        float mmMovedRight = (speedR / TICKS_PER_REV_RIGHT) * WHEEL_CIRC_MM;
        float mmMoved = (mmMovedLeft + mmMovedRight) / 2.0;
        
        // Add to our running total ONLY if we are supposed to be moving
        if (isMoving) {
            distanceTraveledInCell += mmMoved;
        }

        // --- CHECK DESTINATION ---
        if (distanceTraveledInCell >= CELL_SIZE_MM && isMoving == true) {
            // We hit 180mm! Time to stop.
            isMoving = false;
            stopTime = currentMillis;  // Record when we stopped
            
            // Stop the motors instantly
            Motors_StopAll();
            currentPwmL = 0;
            currentPwmR = 0;
            
            // Reset the PID memory so it doesn't wind up while we are stopped
            PID_Init(&leftPID, Kp, Ki, Kd);
            PID_Init(&rightPID, Kp, Ki, Kd);
        }

        // --- RESUME AFTER 2-SECOND PAUSE ---
        if (!isMoving && (currentMillis - stopTime >= STOP_DURATION)) {
            // Reset distance and start moving again
            distanceTraveledInCell = 0.0;
            isMoving = true;
            
            // Snap encoder baselines so the first speed reading is clean
            prevLeftTicks = Encoder_GetLeftTicks();
            prevRightTicks = Encoder_GetRightTicks();
        }

        // --- MOTOR CONTROL ---
        // Only run the PID math and drive the wheels if our state flag says we are moving
        if (isMoving) {
            float pidOutL = PID_Calculate(&leftPID, targetSpeed, speedL);
            float pidOutR = PID_Calculate(&rightPID, targetSpeed, speedR);

            currentPwmL += pidOutL;
            currentPwmR += pidOutR;

            currentPwmL = constrain(currentPwmL, -255, 255);
            currentPwmR = constrain(currentPwmR, -255, 255);

            Motor_SetLeftSpeed((int16_t)currentPwmL);
            Motor_SetRightSpeed((int16_t)currentPwmR);
        }
    }
// --- 2. The Telemetry Loop (Every 200ms) ---
    if (currentMillis - lastOLEDTime >= OLED_INTERVAL) {
        lastOLEDTime = currentMillis;
        
        // Pass the new variables at the end of the function call!
        OLED_PrintPIDTelemetry(Kp, Kd, targetSpeed, speedL, speedR, currentPwmL, currentPwmR, distanceTraveledInCell, isMoving);
    }
}