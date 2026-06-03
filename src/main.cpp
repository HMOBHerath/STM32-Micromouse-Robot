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
float targetSpeed = 60.0;      

float wall_Kp = 1.0; // Wall follow Proportional
float wall_Kd = 0.2; // Wall follow Derivative

// ==========================================
// 📍 ODOMETRY & MAZE CONSTANTS
// ==========================================
const float WHEEL_CIRC_MM = 150.0;
const float CELL_SIZE_MM = 180.0;

// ==========================================
// 🗺️ FLOOD FILL & POSITION TRACKING
// ==========================================
uint8_t robotX = 0;  // Robot's current X position in maze
uint8_t robotY = 0;  // Robot's current Y position in maze
uint8_t robotHeading = DIR_NORTH;  // Robot's facing direction

// ==========================================
// 🧭 WALL DETECTION & NAVIGATION
// ==========================================
const uint16_t WALL_DETECT_THRESHOLD = 50;  // mm - distance to detect front wall
const float TURN_SPEED = 60.0;              // PWM speed for turning
// Distance each wheel travels during 90° turn: (π × WHEEL_BASE) / 4
const float TURN_DISTANCE_MM = (3.14159f * WHEEL_BASE_MM) / 4.0f;
const float TURN_TICKS_NEEDED = (TURN_DISTANCE_MM / WHEEL_CIRC_MM) * TICKS_PER_REV_LEFT;   

enum RobotState {
    STATE_MOVING_FORWARD, 
    STATE_READING_SENSORS,
    STATE_TURNING_LEFT,      // State for turning left 90 degrees
    STATE_TURNING_RIGHT,     // State for turning right 90 degrees
    STATE_REACHED_GOAL       // Robot has reached the target cell — stop!
};

RobotState currentState = STATE_READING_SENSORS;  // FIX: Start by reading sensors, not moving

// --- Tracking Variables ---
float distanceTraveledInCell = 0.0;
unsigned long lastPIDTime = 0;
unsigned long stateChangeTime = 0;
const int PID_INTERVAL = 30; 

int32_t prevLeftTicks = 0;
int32_t prevRightTicks = 0;
float speedL = 0, speedR = 0;
float currentPwmL = 0, currentPwmR = 0;

ToFSensorData tofData;

// ==========================================
// 🔄 TURNING VARIABLES
// ==========================================
int32_t turnStartLeftTicks = 0;
int32_t turnStartRightTicks = 0;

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
    Encoders_Reset();  // Reset encoder counters to prevent accumulation
    prevLeftTicks = 0;
    prevRightTicks = 0;
    distanceTraveledInCell = 0.0;
}

// ==========================================
// 🗺️ HELPER: Update Flood Fill Map
// ==========================================
void updateFloodFillMap(const ToFSensorData &data) {
    bool wallFront = (data.frontMM < WALL_DETECT_THRESHOLD);
    bool wallLeft = (data.leftMM < 100);
    bool wallRight = (data.rightMM < 100);
    
    // Update walls in the flood fill map
    FloodFill_UpdateWalls(robotX, robotY, robotHeading, wallFront, wallLeft, wallRight);
    // Recalculate distances based on new wall information
    FloodFill_CalculateDistances();
}

// ==========================================
// 🧭 HELPER: Navigation Decision Logic (Flood Fill Based)
// ==========================================
void makeNavigationDecision(uint8_t nextX, uint8_t nextY) {
    // Determine which direction nextCell is relative to current position
    uint8_t targetHeading = DIR_NORTH;  // Default
    
    if (nextX == robotX && nextY > robotY) {
        // Target is NORTH
        targetHeading = DIR_NORTH;
    } 
    else if (nextX > robotX && nextY == robotY) {
        // Target is EAST
        targetHeading = DIR_EAST;
    } 
    else if (nextX == robotX && nextY < robotY) {
        // Target is SOUTH
        targetHeading = DIR_SOUTH;
    } 
    else if (nextX < robotX && nextY == robotY) {
        // Target is WEST
        targetHeading = DIR_WEST;
    }
    
    // Calculate turns needed to face target heading
    uint8_t headingDiff = (targetHeading - robotHeading + 4) % 4;
    
    if (headingDiff == 0) {
        // Already facing target - move forward
        resetMotorState();
        currentState = STATE_MOVING_FORWARD;
    }
    else if (headingDiff == 1) {
        // Need to turn RIGHT 90°
        resetMotorState();
        delay(200);  // Let robot settle before turning
        currentState = STATE_TURNING_RIGHT;
        turnStartLeftTicks = Encoder_GetLeftTicks();
        turnStartRightTicks = Encoder_GetRightTicks();
    }
    else if (headingDiff == 3) {
        // Need to turn LEFT 90°
        resetMotorState();
        delay(200);  // Let robot settle before turning
        currentState = STATE_TURNING_LEFT;
        turnStartLeftTicks = Encoder_GetLeftTicks();
        turnStartRightTicks = Encoder_GetRightTicks();
    }
    else if (headingDiff == 2) {
        // Need to U-turn (180°) — do a right turn first;
        // after it completes, STATE_READING_SENSORS will re-evaluate
        // and trigger another right turn to complete the 180°
        resetMotorState();
        delay(200);  // Let robot settle before turning
        currentState = STATE_TURNING_RIGHT;
        turnStartLeftTicks = Encoder_GetLeftTicks();
        turnStartRightTicks = Encoder_GetRightTicks();
    }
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
    
    // Initialize Flood Fill Algorithm
    FloodFill_Init();
    robotX = 0;  // Starting position
    robotY = 0;
    robotHeading = DIR_NORTH;  // Facing north

    // NOTE: We do NOT scan walls here — sensors need time to stabilize.
    // The first real wall scan happens in STATE_READING_SENSORS after this delay.
    delay(3000);

    resetMotorState();
    // Start in STATE_READING_SENSORS so the robot makes its first navigation decision
    currentState = STATE_READING_SENSORS;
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

        // Calculate raw differences
        int32_t deltaLeft = currentLeftTicks - prevLeftTicks;
        int32_t deltaRight = currentRightTicks - prevRightTicks;

        // FIXED: Handle Encoder Wrap-Around. 
        // If the library resets at 1 revolution, this smooths the massive spike back into a normal speed step.
        if (deltaLeft < -(TICKS_PER_REV_LEFT / 2)) deltaLeft += TICKS_PER_REV_LEFT;
        else if (deltaLeft > (TICKS_PER_REV_LEFT / 2)) deltaLeft -= TICKS_PER_REV_LEFT;

        if (deltaRight < -(TICKS_PER_REV_RIGHT / 2)) deltaRight += TICKS_PER_REV_RIGHT;
        else if (deltaRight > (TICKS_PER_REV_RIGHT / 2)) deltaRight -= TICKS_PER_REV_RIGHT;

        speedL = deltaLeft;
        speedR = deltaRight;

        prevLeftTicks = currentLeftTicks;
        prevRightTicks = currentRightTicks;

        if (currentState == STATE_MOVING_FORWARD) {
            // 2. Odometry Math
            float mmMovedLeft = ((float)speedL / TICKS_PER_REV_LEFT) * WHEEL_CIRC_MM;
            float mmMovedRight = ((float)speedR / TICKS_PER_REV_RIGHT) * WHEEL_CIRC_MM;
            float mmMoved = (mmMovedLeft + mmMovedRight) / 2.0;
            
            // FIXED: Removed abs(). 
            // If the PID causes the wheels to vibrate backward slightly, abs() will falsely add that 
            // as forward progress, causing the robot to think it reached 180mm way too early.
            distanceTraveledInCell += mmMoved;

            if (distanceTraveledInCell >= CELL_SIZE_MM) {
                // Update robot position based on heading
                if (robotHeading == DIR_NORTH && robotY < MAZE_SIZE - 1) robotY++;
                else if (robotHeading == DIR_EAST && robotX < MAZE_SIZE - 1) robotX++;
                else if (robotHeading == DIR_SOUTH && robotY > 0) robotY--;
                else if (robotHeading == DIR_WEST && robotX > 0) robotX--;
                
                resetMotorState();

                // FIX: Check if we've reached the goal BEFORE doing anything else
                if (FloodFill_IsGoalReached(robotX, robotY)) {
                    currentState = STATE_REACHED_GOAL;
                } else {
                    currentState = STATE_READING_SENSORS;
                }
            } else {
                // 3. Read Sensors On-The-Fly for Wall PID
                ToF_ReadDistances(tofData);
                
                // EMERGENCY STOP: If front wall detected, stop immediately!
                if (tofData.frontMM < WALL_DETECT_THRESHOLD) {
                    // Update position — we've entered this cell even if not full 180mm
                    if (robotHeading == DIR_NORTH && robotY < MAZE_SIZE - 1) robotY++;
                    else if (robotHeading == DIR_EAST && robotX < MAZE_SIZE - 1) robotX++;
                    else if (robotHeading == DIR_SOUTH && robotY > 0) robotY--;
                    else if (robotHeading == DIR_WEST && robotX > 0) robotX--;
                    
                    resetMotorState();
                    
                    if (FloodFill_IsGoalReached(robotX, robotY)) {
                        currentState = STATE_REACHED_GOAL;
                    } else {
                        currentState = STATE_READING_SENSORS;
                    }
                    return;  // Skip the rest of this PID cycle
                }
                
                float lateralRight = tofData.rightMM;
                float lateralLeft = tofData.leftMM;
                
                // 4. Calculate Base Speed PID
                float pidOutL = PID_Calculate(&leftPID, targetSpeed, speedL);
                float pidOutR = PID_Calculate(&rightPID, targetSpeed, speedR);

                currentPwmL += pidOutL;
                currentPwmR += pidOutR;

                // FIXED: Prevent Integral Windup on the base speeds
                currentPwmL = constrain(currentPwmL, -255, 255);
                currentPwmR = constrain(currentPwmR, -255, 255);

                // 5. Apply Encoder Straight-Line Correction
                float straightKp = 0.5;
                float encoderCorrection = straightKp * (speedL - speedR);
                
                // 6. Apply Wall Distance Correction 
                float wallCorrection = WallPID_Calculate(lateralLeft, lateralRight);

                float finalPwmL = currentPwmL - (encoderCorrection + wallCorrection);
                float finalPwmR = currentPwmR + (encoderCorrection + wallCorrection);

                finalPwmL = constrain(finalPwmL, -255, 255);
                finalPwmR = constrain(finalPwmR, -255, 255);

                Motor_SetLeftSpeed((int16_t)finalPwmL);
                Motor_SetRightSpeed((int16_t)finalPwmR);
            }
        }
    }

    // ==========================================
    // 📡 STATE: READ SENSORS & DECIDE NEXT MOVE
    // ==========================================
    if (currentState == STATE_READING_SENSORS) {
        ToF_ReadDistances(tofData);
        
        // Update Flood Fill Map with wall information
        updateFloodFillMap(tofData);
        
        // FIX: Check goal AFTER updating walls (in case we started on the goal)
        if (FloodFill_IsGoalReached(robotX, robotY)) {
            resetMotorState();
            currentState = STATE_REACHED_GOAL;
            return;
        }
        
        // Use the centralized FloodFill_GetNextCell instead of inline logic
        uint8_t nextX = robotX;
        uint8_t nextY = robotY;
        
        if (FloodFill_GetNextCell(robotX, robotY, nextX, nextY)) {
            // Display visual maze on OLED
            OLED_PrintMaze(robotX, robotY, robotHeading);
            
            // Make navigation decision based on flood fill target
            makeNavigationDecision(nextX, nextY);
        } else {
            // No valid neighbor found — robot is stuck (shouldn't happen in a valid maze)
            // Stay in place and display error
            resetMotorState();
            OLED_PrintMaze(robotX, robotY, robotHeading);
        }
        
        stateChangeTime = millis();
    }

    // ==========================================
    // ↩️ STATE: TURNING RIGHT 90°
    // ==========================================
    if (currentState == STATE_TURNING_RIGHT) {
        // Execute 90-degree right turn
        // Left motor forward, right motor backward
        Motor_SetLeftSpeed((int16_t)TURN_SPEED);
        Motor_SetRightSpeed(-(int16_t)TURN_SPEED);
        
        // Check if turn is complete using encoder ticks
        int32_t currentLeftTicks = Encoder_GetLeftTicks();
        int32_t currentRightTicks = Encoder_GetRightTicks();
        
        int32_t leftTicksTurned = abs(currentLeftTicks - turnStartLeftTicks);
        int32_t rightTicksTurned = abs(currentRightTicks - turnStartRightTicks);
        
        float avgTicksTurned = (leftTicksTurned + rightTicksTurned) / 2.0f;
        
        if (avgTicksTurned >= TURN_TICKS_NEEDED) {
            // Update heading: right turn = +1
            robotHeading = (robotHeading + 1) % 4;
            
            resetMotorState();
            delay(200);  // Brief pause to let robot settle after turn
            currentState = STATE_READING_SENSORS;
        }
    }

    // ==========================================
    // ↪️ STATE: TURNING LEFT 90°
    // ==========================================
    if (currentState == STATE_TURNING_LEFT) {
        // Execute 90-degree left turn
        // Left motor backward, right motor forward
        Motor_SetLeftSpeed(-(int16_t)TURN_SPEED);
        Motor_SetRightSpeed((int16_t)TURN_SPEED);
        
        // Check if turn is complete using encoder ticks
        int32_t currentLeftTicks = Encoder_GetLeftTicks();
        int32_t currentRightTicks = Encoder_GetRightTicks();
        
        int32_t leftTicksTurned = abs(currentLeftTicks - turnStartLeftTicks);
        int32_t rightTicksTurned = abs(currentRightTicks - turnStartRightTicks);
        
        float avgTicksTurned = (leftTicksTurned + rightTicksTurned) / 2.0f;
        
        if (avgTicksTurned >= TURN_TICKS_NEEDED) {
            // Update heading: left turn = -1 (equivalent to +3 mod 4)
            robotHeading = (robotHeading + 3) % 4;
            
            resetMotorState();
            delay(200);  // Brief pause to let robot settle after turn
            currentState = STATE_READING_SENSORS;
        }
    }

    // ==========================================
    // 🏆 STATE: GOAL REACHED — STOP
    // ==========================================
    if (currentState == STATE_REACHED_GOAL) {
        Motors_StopAll();
        
        // Display final maze with all discovered walls
        OLED_PrintMaze(robotX, robotY, robotHeading);
        
        // Do nothing — robot stays stopped at the goal
    }
}