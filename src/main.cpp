#include <Arduino.h>
#include "config.h"
#include "motors.h"
#include "encoders.h"
#include "pid.h"
#include "oled.h"
#include "tof.h"
#include "wall_pid.h"
#include "floodfill.h" 

PID_Controller leftPID;
PID_Controller rightPID;

// ==========================================
// 🛠️ PID TUNING CONSTANTS
// ==========================================
float Kp = 1.0;
float Ki = 0.0;
float Kd = 0.1;
float targetSpeed = 30.0;      

float wall_Kp = 0.8; // Wall follow Proportional
float wall_Kd = 0.2; // Wall follow Derivative

// ==========================================
// 📍 ODOMETRY & MAZE CONSTANTS
// ==========================================
const float WHEEL_CIRC_MM = 150.0;
const float CELL_SIZE_MM = 180.0;   

enum RobotState {
    STATE_MOVING_FORWARD, 
    STATE_WALL_DETECTED,
    STATE_ROTATING,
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
// 🗺️ FLOODFILL MAZE TRACKING
// ==========================================
uint8_t robotX = 0;           // Current X position (0 to MAZE_SIZE-1)
uint8_t robotY = 0;           // Current Y position (0 to MAZE_SIZE-1)
uint8_t robotHeading = 0;     // 0=North, 1=East, 2=South, 3=West
bool targetReached = false;
uint8_t nextMoveX = 0;
uint8_t nextMoveY = 0;

// ==========================================
// 🔄 ROTATION & WALL AVOIDANCE TRACKING
// ==========================================
const float WALL_FRONT_THRESHOLD = 70.0;  // Stop if wall < 70mm in front
unsigned long rotationStartTime = 0;
const unsigned long ROTATION_TIMEOUT = 3000; // Max rotation time
uint8_t wallAvoidanceDirection = 0; // Direction to move after rotation

// ==========================================
// 🧭 HELPER: Detect walls and update floodfill
// ==========================================
void updateMazeWithSensors() {
    // Thresholds for wall detection
    const float WALL_DETECT_THRESHOLD = 100.0;
    
    bool wallFront = (tofData.frontMM < WALL_DETECT_THRESHOLD) && (tofData.frontMM < 8000);
    bool wallLeft = (tofData.leftMM + 25.0 < WALL_DETECT_THRESHOLD) && (tofData.leftMM < 8000);
    bool wallRight = (tofData.rightMM < WALL_DETECT_THRESHOLD) && (tofData.rightMM < 8000);
    
    // Update the maze with detected walls
    FloodFill_UpdateWalls(robotX, robotY, robotHeading, wallFront, wallLeft, wallRight);
    
    // Recalculate distances from this cell to target
    FloodFill_CalculateDistances();
}

// ==========================================
// 🧭 HELPER: Determine next move direction
// ==========================================
void determineNextMove() {
    extern uint8_t distances[MAZE_SIZE][MAZE_SIZE];  // Defined in floodfill.cpp
    extern uint8_t walls[MAZE_SIZE][MAZE_SIZE];      // Defined in floodfill.cpp
    
    uint8_t minDist = 255;
    nextMoveX = robotX;
    nextMoveY = robotY;
    uint8_t nextHeading = robotHeading;
    
    // Check all 4 directions and find the one with minimum distance to target
    // North
    if (!(walls[robotX][robotY] & WALL_NORTH) && robotY < MAZE_SIZE - 1) {
        if (distances[robotX][robotY + 1] < minDist) {
            minDist = distances[robotX][robotY + 1];
            nextMoveX = robotX;
            nextMoveY = robotY + 1;
            nextHeading = DIR_NORTH;
        }
    }
    // East
    if (!(walls[robotX][robotY] & WALL_EAST) && robotX < MAZE_SIZE - 1) {
        if (distances[robotX + 1][robotY] < minDist) {
            minDist = distances[robotX + 1][robotY];
            nextMoveX = robotX + 1;
            nextMoveY = robotY;
            nextHeading = DIR_EAST;
        }
    }
    // South
    if (!(walls[robotX][robotY] & WALL_SOUTH) && robotY > 0) {
        if (distances[robotX][robotY - 1] < minDist) {
            minDist = distances[robotX][robotY - 1];
            nextMoveX = robotX;
            nextMoveY = robotY - 1;
            nextHeading = DIR_SOUTH;
        }
    }
    // West
    if (!(walls[robotX][robotY] & WALL_WEST) && robotX > 0) {
        if (distances[robotX - 1][robotY] < minDist) {
            minDist = distances[robotX - 1][robotY];
            nextMoveX = robotX - 1;
            nextMoveY = robotY;
            nextHeading = DIR_WEST;
        }
    }
    
    robotHeading = nextHeading;
}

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
    
    // Initialize maze and floodfill algorithm
    FloodFill_Init();
    robotX = 0;
    robotY = 0;
    robotHeading = DIR_NORTH;
    determineNextMove();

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

            // 3. Read Sensors for wall detection and wall PID
            ToF_ReadDistances(tofData);
            
            // Check for wall in front
            if (tofData.frontMM < WALL_FRONT_THRESHOLD && tofData.frontMM < 8000) {
                // Wall detected! Stop and enter wall avoidance
                Motors_StopAll();
                currentState = STATE_WALL_DETECTED;
            }
            else if (distanceTraveledInCell >= CELL_SIZE_MM) {
                resetMotorState();
                currentState = STATE_READING_SENSORS;
            } else {
                // Sensors are perpendicular (90 degrees): Left and Right point at right angles
                // Apply 25mm offset correction for left side only
                float lateralRight = tofData.rightMM ;
                float lateralLeft = tofData.leftMM+25;
                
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

    if (currentState == STATE_WALL_DETECTED) {
        // Check left and right sensors to find open path
        ToF_ReadDistances(tofData);
        
        bool wallLeft = (tofData.leftMM + 25.0 < WALL_FRONT_THRESHOLD) && (tofData.leftMM < 8000);
        bool wallRight = (tofData.rightMM < WALL_FRONT_THRESHOLD) && (tofData.rightMM < 8000);
        
        if (!wallLeft && !wallRight) {
            // Both sides open - prefer right
            wallAvoidanceDirection = DIR_EAST;
        } else if (!wallRight) {
            // Right side open
            wallAvoidanceDirection = DIR_EAST;
        } else if (!wallLeft) {
            // Left side open
            wallAvoidanceDirection = DIR_WEST;
        } else {
            // All sides blocked - rotate 180 degrees
            wallAvoidanceDirection = (robotHeading + 2) % 4;
        }
        
        // Start rotation
        currentState = STATE_ROTATING;
        rotationStartTime = millis();
    }

    if (currentState == STATE_ROTATING) {
        // Rotate towards the open direction
        unsigned long rotationElapsed = millis() - rotationStartTime;
        
        // Simple rotation: turn at a fixed speed until aligned
        float rotationSpeed = 100.0; // PWM value for rotation
        
        if (wallAvoidanceDirection == DIR_EAST) {
            // Turn right
            Motor_SetLeftSpeed((int16_t)rotationSpeed);
            Motor_SetRightSpeed((int16_t)-rotationSpeed);
        } else if (wallAvoidanceDirection == DIR_WEST) {
            // Turn left
            Motor_SetLeftSpeed((int16_t)-rotationSpeed);
            Motor_SetRightSpeed((int16_t)rotationSpeed);
        } else if (wallAvoidanceDirection == DIR_NORTH) {
            // Already facing north
            currentState = STATE_MOVING_FORWARD;
            resetMotorState();
        } else if (wallAvoidanceDirection == DIR_SOUTH) {
            // Turn around (180 degrees)
            Motor_SetLeftSpeed((int16_t)rotationSpeed);
            Motor_SetRightSpeed((int16_t)-rotationSpeed);
        }
        
        // Timeout check or heading match check
        if (rotationElapsed > ROTATION_TIMEOUT) {
            Motors_StopAll();
            robotHeading = wallAvoidanceDirection;
            currentState = STATE_MOVING_FORWARD;
            resetMotorState();
        }
    }

    if (currentState == STATE_READING_SENSORS) {
        // Just take one solid average to print to OLED when stopped
        ToF_ReadDistances(tofData);
        
        // Update maze with sensor readings and determine next move
        updateMazeWithSensors();
        determineNextMove();
        
        // Check if we reached the target
        if (robotX == TARGET_X && robotY == TARGET_Y) {
            targetReached = true;
            Motors_StopAll();
        }
        
        // Display the maze on OLED
        OLED_DisplayMaze(robotX, robotY);
        
        currentState = STATE_PAUSING;
        stateChangeTime = millis();
    }

    if (currentState == STATE_PAUSING) {
        if (millis() - stateChangeTime >= PAUSE_DURATION) {
            if (!targetReached) {
                // Move to next cell
                robotX = nextMoveX;
                robotY = nextMoveY;
                resetMotorState();
                currentState = STATE_MOVING_FORWARD;
            } else {
                // Target reached, stop and wait
                Motors_StopAll();
            }
        }
    }
}