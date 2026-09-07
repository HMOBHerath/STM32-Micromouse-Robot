#include <Arduino.h>
#include "config.h"
#include "motors.h"
#include "encoders.h"
#include "pid.h"
#include "oled.h"
#include "tof.h"
#include "wall_pid.h"
#include "floodfill.h" 
#include "front_approach.h"

#define ENABLE_TIMING_DEBUG 0

PID_Controller leftPID;
PID_Controller rightPID;

// ==========================================
// 🛠️ PID TUNING CONSTANTS
// ==========================================
float Kp = 0.05f;
float Ki = 0.0f;
float Kd = 0.0f;
float targetSpeedMMps = 280.0f;
float minimumProfileSpeedMMps = 80.0f;
float straightEncoderKp = 0.003f; // PWM correction per mm/s wheel-speed difference
float speedFilterAlpha = 0.10f;
float minMovingPwmLeft = 60.0f;
float minMovingPwmRight = 60.0f;
float baseForwardPwm = 80.0f;
float targetForwardPwm = 180.0f;
float maxSpeedPidTrimPwm = 18.0f;
float maxForwardPwmStep = 5.0f;

float wall_Kp = 0.2; // Wall follow Proportional
float wall_Kd = 0.0; // Wall follow Derivative

// ==========================================
// 📍 ODOMETRY & MAZE CONSTANTS
// ==========================================
const float WHEEL_CIRC_MM = 103.673;
const float CELL_SIZE_MM = 180.0;
const float CELL_COMPLETION_TOLERANCE_MM = 20.0;
const float CELL_COMPLETION_DISTANCE_MM = CELL_SIZE_MM - CELL_COMPLETION_TOLERANCE_MM;
const float ACCEL_DISTANCE_MM = 30.0;
const float BRAKE_DISTANCE_MM = 60.0;
const float EMERGENCY_CELL_COUNT_RATIO = 0.5;

// ==========================================
// 🗺️ FLOOD FILL & POSITION TRACKING
// ==========================================
uint8_t robotX = 0;  // Robot's current X position in maze
uint8_t robotY = 0;  // Robot's current Y position in maze
uint8_t robotHeading = DIR_NORTH;  // Robot's facing direction

// ==========================================
// 🧭 WALL DETECTION & NAVIGATION
// ==========================================
const uint16_t WALL_DETECT_THRESHOLD = 100;  // mm - distance to detect front wall
const uint16_t EMERGENCY_FRONT_STOP_DISTANCE_MM = 60;
// Distances use the front sensor reading after its 15 mm calibration offset.
const uint16_t FRONT_SLOWDOWN_DISTANCE_MM = 180;
static_assert(FRONT_SLOWDOWN_DISTANCE_MM > EMERGENCY_FRONT_STOP_DISTANCE_MM,
              "Front slowdown must start before the stop distance");
const float SIDE_WALL_DETECT_THRESHOLD_MM = 120.0f;
const float SIDE_WALL_TARGET_DISTANCE_MM = 55.5f;
const float MIN_VALID_SIDE_TOF_MM = 5.0f;
const uint32_t FRONT_TOF_STALE_TIMEOUT_MS = 200;
const float TURN_SPEED = 60.0;              // PWM speed for turning
const uint32_t POST_TURN_SETTLE_MS = 80;
const float POST_TURN_ALIGNMENT_DISTANCE_MM = 30.0f;
const float POST_UTURN_BACKUP_MM = 27.0;
const float POST_UTURN_BACKUP_SPEED = 35.0;
// Distance each wheel travels during 90° turn: (π × WHEEL_BASE) / 4
const float TURN_DISTANCE_MM = (3.14159f * WHEEL_BASE_MM) / 4.0f;
const float POST_UTURN_BACKUP_TICKS = (POST_UTURN_BACKUP_MM / WHEEL_CIRC_MM) * TICKS_PER_REV_LEFT;

enum RobotState {
    STATE_MOVING_FORWARD, 
    STATE_READING_SENSORS,
    STATE_TURNING_LEFT,      // State for turning left 90 degrees
    STATE_TURNING_RIGHT,     // State for turning right 90 degrees
    STATE_BACKING_AFTER_UTURN,
    STATE_SENSOR_STALE_STOP,
    STATE_REACHED_GOAL       // Robot has reached the target cell — stop!
};

RobotState currentState = STATE_READING_SENSORS;  // FIX: Start by reading sensors, not moving

// --- Tracking Variables ---
float distanceTraveledInCell = 0.0;
uint32_t lastControlTime = 0;
uint32_t lastControlSampleTime = 0;
uint32_t lastToFTime = 0;
uint32_t lastOLEDTime = 0;
uint32_t lastTimingDebugPrintMs = 0;
unsigned long stateChangeTime = 0;
const uint32_t CONTROL_INTERVAL_MS = 10;
const uint32_t TOF_INTERVAL_MS = 20;
const uint32_t OLED_INTERVAL_MS = 200;
const uint32_t TIMING_DEBUG_PRINT_INTERVAL_MS = 500;
const float CONTROL_INTERVAL_SECONDS = CONTROL_INTERVAL_MS / 1000.0f;

uint32_t actualMotorControlIntervalMs = 0;
uint32_t motorControlExecutionTimeUs = 0;
uint32_t tofReadExecutionTimeUs = 0;
uint32_t lastValidFrontMeasurementAgeMs = 0;
uint32_t maxObservedControlLoopDelayMs = 0;

int32_t prevLeftTicks = 0;
int32_t prevRightTicks = 0;
float speedLeftMMps = 0.0f;
float speedRightMMps = 0.0f;
float currentPwmL = 0, currentPwmR = 0;

ToFSensorData tofData = {TOF_TIMEOUT_MM, TOF_TIMEOUT_MM, TOF_TIMEOUT_MM, false, false, false, 0, 0, 0, 0};

// ==========================================
// ⏱️ TIMING VARIABLES
// ==========================================

// ==========================================
// 🔄 TURNING VARIABLES
// ==========================================
int32_t turnStartLeftTicks = 0;
int32_t turnStartRightTicks = 0;
int32_t backupStartLeftTicks = 0;
int32_t backupStartRightTicks = 0;
uint8_t pendingUturnRightTurns = 0;
bool postTurnAlignmentPending = false;
bool postTurnForwardMove = false;
bool discardNextToFRead = false;

const char* getStateLabel() {
    switch (currentState) {
        case STATE_MOVING_FORWARD:
            return postTurnForwardMove && distanceTraveledInCell < POST_TURN_ALIGNMENT_DISTANCE_MM
                ? "ALIGN" : "MOVE";
        case STATE_READING_SENSORS: return "SCAN";
        case STATE_TURNING_LEFT: return "TURN L";
        case STATE_TURNING_RIGHT: return "TURN R";
        case STATE_BACKING_AFTER_UTURN: return "BACK";
        case STATE_SENSOR_STALE_STOP: return "SAFE";
        case STATE_REACHED_GOAL: return "GOAL";
        default: return "STATE";
    }
}

bool isGoalCell(uint8_t x, uint8_t y) {
    return (x >= GOAL_MIN_COORD && x <= GOAL_MAX_COORD &&
            y >= GOAL_MIN_COORD && y <= GOAL_MAX_COORD);
}

void recordMotorControlExecutionTime(uint32_t startUs) {
    motorControlExecutionTimeUs = micros() - startUs;
}

void printTimingDiagnostics(uint32_t currentMillis) {
#if ENABLE_TIMING_DEBUG
    if (currentMillis - lastTimingDebugPrintMs >= TIMING_DEBUG_PRINT_INTERVAL_MS) {
        lastTimingDebugPrintMs = currentMillis;
        Serial.print("ctrlIntervalMs=");
        Serial.print(actualMotorControlIntervalMs);
        Serial.print(" ctrlExecUs=");
        Serial.print(motorControlExecutionTimeUs);
        Serial.print(" tofExecUs=");
        Serial.print(tofReadExecutionTimeUs);
        Serial.print(" frontAgeMs=");
        Serial.print(lastValidFrontMeasurementAgeMs);
        Serial.print(" maxCtrlDelayMs=");
        Serial.println(maxObservedControlLoopDelayMs);
    }
#else
    (void)currentMillis;
#endif
}

// ==========================================
// 🔧 HELPER: Reset PID & motor state
// ==========================================
void resetMotorState() {
    Motors_StopAll();
    currentPwmL = 0;
    currentPwmR = 0;
    speedLeftMMps = 0.0f;
    speedRightMMps = 0.0f;
    PID_Init(&leftPID, Kp, Ki, Kd);
    PID_Init(&rightPID, Kp, Ki, Kd);
    WallPID_Init(wall_Kp, wall_Kd); // Reset Wall PID memory
    Encoders_Reset();  // Reset encoder counters to prevent accumulation
    prevLeftTicks = 0;
    prevRightTicks = 0;
    distanceTraveledInCell = 0.0;
}

void preparePostTurnAlignment() {
    // Motors have already been braked by resetMotorState().
    delay(POST_TURN_SETTLE_MS);
    postTurnAlignmentPending = true;
    // A continuous sensor can still hold a sample captured during rotation.
    // Discard that read; navigation waits for the following scheduled measurement.
    discardNextToFRead = true;
    tofData.frontValid = tofData.leftValid = tofData.rightValid = false;
    tofData.lastValidFrontMs = 0;
    lastToFTime = millis() - TOF_INTERVAL_MS;
}

float calculateForwardProfileSpeedMMps(float distanceMM, float accelerationStartMM = 0.0f) {
    float remainingMM = CELL_COMPLETION_DISTANCE_MM - distanceMM;

    float accelRatio = constrain((distanceMM - accelerationStartMM) / ACCEL_DISTANCE_MM, 0.0f, 1.0f);
    float brakeRatio = constrain(remainingMM / BRAKE_DISTANCE_MM, 0.0f, 1.0f);
    float profileRatio = min(accelRatio, brakeRatio);

    float profiledSpeedMMps = minimumProfileSpeedMMps + ((targetSpeedMMps - minimumProfileSpeedMMps) * profileRatio);
    return constrain(profiledSpeedMMps, minimumProfileSpeedMMps, targetSpeedMMps);
}

float calculateForwardFeedForwardPwm(float desiredSpeedMMps) {
    float speedRatio = (desiredSpeedMMps - minimumProfileSpeedMMps) /
                       (targetSpeedMMps - minimumProfileSpeedMMps);
    speedRatio = constrain(speedRatio, 0.0f, 1.0f);
    return baseForwardPwm + ((targetForwardPwm - baseForwardPwm) * speedRatio);
}

float moveToward(float current, float target, float maximumStep) {
    if (target > current + maximumStep) return current + maximumStep;
    if (target < current - maximumStep) return current - maximumStep;
    return target;
}
 
// ==========================================
// 🗺️ HELPER: Update Flood Fill Map
// ==========================================
void updateFloodFillMap(const ToFSensorData &data) {
    bool wallFront = data.frontValid && data.frontMM < WALL_DETECT_THRESHOLD;
    bool wallLeft = data.leftValid &&
                    data.leftMM > MIN_VALID_SIDE_TOF_MM &&
                    data.leftMM < SIDE_WALL_DETECT_THRESHOLD_MM;
    bool wallRight = data.rightValid &&
                     data.rightMM > MIN_VALID_SIDE_TOF_MM &&
                     data.rightMM < SIDE_WALL_DETECT_THRESHOLD_MM;
    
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
        pendingUturnRightTurns = 0;
        resetMotorState();
        postTurnForwardMove = postTurnAlignmentPending;
        postTurnAlignmentPending = false;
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
        pendingUturnRightTurns = 0;
        // Need to turn LEFT 90°
        resetMotorState();
        delay(200);  // Let robot settle before turning
        currentState = STATE_TURNING_LEFT;
        turnStartLeftTicks = Encoder_GetLeftTicks();
        turnStartRightTicks = Encoder_GetRightTicks();
    }
    else if (headingDiff == 2) {
        pendingUturnRightTurns = 2;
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

#if ENABLE_TIMING_DEBUG
    Serial.begin(115200);
#endif
    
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
    lastControlTime = millis();
    lastControlSampleTime = lastControlTime;
    lastToFTime = lastControlTime - TOF_INTERVAL_MS;
    lastOLEDTime = lastControlTime;
    lastTimingDebugPrintMs = lastControlTime;
    // Start in STATE_READING_SENSORS so the robot makes its first navigation decision
    currentState = STATE_READING_SENSORS;
}

// ==========================================
// ♾️ MAIN LOOP
// ==========================================
void loop() {
    uint32_t currentMillis = millis();
    lastValidFrontMeasurementAgeMs = tofData.lastValidFrontMs != 0
        ? currentMillis - tofData.lastValidFrontMs
        : UINT32_MAX;

    if (currentMillis - lastControlTime >= CONTROL_INTERVAL_MS) {
        uint32_t controlStartUs = micros();
        uint32_t controlScheduleDelayMs = currentMillis - lastControlTime;
        uint32_t controlDelayMs = controlScheduleDelayMs > CONTROL_INTERVAL_MS
            ? controlScheduleDelayMs - CONTROL_INTERVAL_MS
            : 0;
        if (controlDelayMs > maxObservedControlLoopDelayMs) {
            maxObservedControlLoopDelayMs = controlDelayMs;
        }

        uint32_t elapsedControlMs = currentMillis - lastControlSampleTime;
        actualMotorControlIntervalMs = elapsedControlMs;
        float elapsedControlSeconds = elapsedControlMs > 0
            ? elapsedControlMs / 1000.0f
            : CONTROL_INTERVAL_SECONDS;
        lastControlSampleTime = currentMillis;
        lastControlTime += CONTROL_INTERVAL_MS;
        // Preserve scheduler phase but skip missed slots instead of running PID twice back-to-back.
        if (currentMillis - lastControlTime >= CONTROL_INTERVAL_MS) {
            uint32_t missedIntervals = (currentMillis - lastControlTime) / CONTROL_INTERVAL_MS;
            lastControlTime += missedIntervals * CONTROL_INTERVAL_MS;
        }

        // 10 ms motor-control section: encoders, odometry, profile, PID, corrections, PWM, cached ToF checks.
        int32_t currentLeftTicks = Encoder_GetLeftTicks();
        int32_t currentRightTicks = Encoder_GetRightTicks();

        // Calculate raw differences
        int32_t deltaLeft = currentLeftTicks - prevLeftTicks;
        int32_t deltaRight = currentRightTicks - prevRightTicks;

        // ISR counters accumulate across revolutions; do not wrap at ticks per revolution.

        float mmMovedLeft = ((float)deltaLeft / TICKS_PER_REV_LEFT) * WHEEL_CIRC_MM;
        float mmMovedRight = ((float)deltaRight / TICKS_PER_REV_RIGHT) * WHEEL_CIRC_MM;
        float rawSpeedLeftMMps = mmMovedLeft / elapsedControlSeconds;
        float rawSpeedRightMMps = mmMovedRight / elapsedControlSeconds;
        speedLeftMMps += speedFilterAlpha * (rawSpeedLeftMMps - speedLeftMMps);
        speedRightMMps += speedFilterAlpha * (rawSpeedRightMMps - speedRightMMps);

        prevLeftTicks = currentLeftTicks;
        prevRightTicks = currentRightTicks;

        if (currentState == STATE_MOVING_FORWARD) {
            // 2. Odometry Math
            float mmMoved = (mmMovedLeft + mmMovedRight) / 2.0;
            
            // FIXED: Removed abs(). 
            // If the PID causes the wheels to vibrate backward slightly, abs() will falsely add that 
            // as forward progress, causing the robot to think it reached 180mm way too early.
            distanceTraveledInCell += mmMoved;

            bool frontToFRecent = tofData.lastValidFrontMs != 0 &&
                                  (currentMillis - tofData.lastValidFrontMs <= FRONT_TOF_STALE_TIMEOUT_MS);
            bool frontToFUsable = frontToFRecent && tofData.frontMM < TOF_TIMEOUT_MM;

            if (frontToFUsable && tofData.frontMM <= EMERGENCY_FRONT_STOP_DISTANCE_MM) {
                if (distanceTraveledInCell >= CELL_SIZE_MM * EMERGENCY_CELL_COUNT_RATIO) {
                    if (robotHeading == DIR_NORTH && robotY < MAZE_SIZE - 1) robotY++;
                    else if (robotHeading == DIR_EAST && robotX < MAZE_SIZE - 1) robotX++;
                    else if (robotHeading == DIR_SOUTH && robotY > 0) robotY--;
                    else if (robotHeading == DIR_WEST && robotX > 0) robotX--;
                }

                resetMotorState();

                if (isGoalCell(robotX, robotY)) {
                    currentState = STATE_REACHED_GOAL;
                } else {
                    currentState = STATE_READING_SENSORS;
                }
                recordMotorControlExecutionTime(controlStartUs);
                return;
            }

            if (!frontToFRecent) {
                resetMotorState();
                currentState = STATE_SENSOR_STALE_STOP;
                recordMotorControlExecutionTime(controlStartUs);
                return;
            }

            if (distanceTraveledInCell >= CELL_COMPLETION_DISTANCE_MM) {
                // Update robot position based on heading
                if (robotHeading == DIR_NORTH && robotY < MAZE_SIZE - 1) robotY++;
                else if (robotHeading == DIR_EAST && robotX < MAZE_SIZE - 1) robotX++;
                else if (robotHeading == DIR_SOUTH && robotY > 0) robotY--;
                else if (robotHeading == DIR_WEST && robotX > 0) robotX--;
                
                resetMotorState();

                // FIX: Check if we've reached the goal BEFORE doing anything else
                if (isGoalCell(robotX, robotY)) {
                    currentState = STATE_REACHED_GOAL;
                } else {
                    currentState = STATE_READING_SENSORS;
                }
            } else {
                float lateralRight = tofData.rightMM;
                float lateralLeft = tofData.leftMM;
                bool leftSideValid = tofData.leftValid &&
                                     lateralLeft > MIN_VALID_SIDE_TOF_MM &&
                                     lateralLeft < TOF_TIMEOUT_MM;
                bool rightSideValid = tofData.rightValid &&
                                      lateralRight > MIN_VALID_SIDE_TOF_MM &&
                                      lateralRight < TOF_TIMEOUT_MM;
                bool leftWall = leftSideValid && lateralLeft < SIDE_WALL_DETECT_THRESHOLD_MM;
                bool rightWall = rightSideValid && lateralRight < SIDE_WALL_DETECT_THRESHOLD_MM;
                
                // 4. Calculate Base Speed PID with a cell motion profile
                // Give the existing wall controller a slow entry after a turn, then
                // accelerate over the next 30 mm. Braking still uses actual cell progress.
                float desiredSpeedMMps = calculateForwardProfileSpeedMMps(distanceTraveledInCell,
                    postTurnForwardMove ? POST_TURN_ALIGNMENT_DISTANCE_MM : 0.0f);
                // Front-wall slowdown works independently of encoder cell completion.
                float frontApproachScale = FrontApproachScale(tofData.frontMM,
                    EMERGENCY_FRONT_STOP_DISTANCE_MM, FRONT_SLOWDOWN_DISTANCE_MM);
                float frontSpeedLimitMMps = minimumProfileSpeedMMps +
                    (targetSpeedMMps - minimumProfileSpeedMMps) * frontApproachScale;
                desiredSpeedMMps = min(desiredSpeedMMps, frontSpeedLimitMMps);
                float feedForwardPwm = calculateForwardFeedForwardPwm(desiredSpeedMMps);

                // PID is a direct trim in PWM units. Accumulating it here causes stick-slip oscillation.
                float speedPidTrimL = PID_Calculate(&leftPID, desiredSpeedMMps, speedLeftMMps);
                float speedPidTrimR = PID_Calculate(&rightPID, desiredSpeedMMps, speedRightMMps);
                speedPidTrimL = constrain(speedPidTrimL, -maxSpeedPidTrimPwm, maxSpeedPidTrimPwm);
                speedPidTrimR = constrain(speedPidTrimR, -maxSpeedPidTrimPwm, maxSpeedPidTrimPwm);

                // 5. Apply Encoder Straight-Line Correction
                float encoderCorrection = straightEncoderKp * (speedLeftMMps - speedRightMMps);
                
                float wallCorrection = 0.0f;
                if (leftWall && rightWall) {
                    wallCorrection = WallPID_CalculateFromError((lateralLeft - lateralRight) / 2.0f);
                } else if (leftWall) {
                    wallCorrection = WallPID_CalculateFromError(lateralLeft - SIDE_WALL_TARGET_DISTANCE_MM);
                } else if (rightWall) {
                    wallCorrection = WallPID_CalculateFromError(SIDE_WALL_TARGET_DISTANCE_MM - lateralRight);
                } else {
                    WallPID_Reset();
                }

                float requestedPwmL = feedForwardPwm + speedPidTrimL - (encoderCorrection + wallCorrection);
                float requestedPwmR = feedForwardPwm + speedPidTrimR + (encoderCorrection + wallCorrection);
                requestedPwmL = constrain(requestedPwmL, minMovingPwmLeft, 255.0f);
                requestedPwmR = constrain(requestedPwmR, minMovingPwmRight, 255.0f);

                // Cap both motors even if incorrect encoder feedback requests more PWM.
                // Retain crawl PWM so the robot can reach the stop threshold without stalling.
                float frontPwmLimitL = minMovingPwmLeft +
                    (255.0f - minMovingPwmLeft) * frontApproachScale;
                float frontPwmLimitR = minMovingPwmRight +
                    (255.0f - minMovingPwmRight) * frontApproachScale;
                requestedPwmL = min(requestedPwmL, frontPwmLimitL);
                requestedPwmR = min(requestedPwmR, frontPwmLimitR);

                // Slew from zero as well, avoiding an abrupt 0-to-breakaway-PWM launch.
                currentPwmL = moveToward(currentPwmL, requestedPwmL, maxForwardPwmStep);
                currentPwmR = moveToward(currentPwmR, requestedPwmR, maxForwardPwmStep);

                // A closer wall must lower the PWM limit immediately, without slew delay.
                currentPwmL = min(currentPwmL, frontPwmLimitL);
                currentPwmR = min(currentPwmR, frontPwmLimitR);

                Motor_SetLeftSpeed((int16_t)currentPwmL);
                Motor_SetRightSpeed((int16_t)currentPwmR);
            }
        }
        recordMotorControlExecutionTime(controlStartUs);
    }

    if (currentState == STATE_SENSOR_STALE_STOP) {
        Motors_StopAll();
        bool frontToFRecovered = tofData.frontValid &&
                                 tofData.frontMM < TOF_TIMEOUT_MM &&
                                 tofData.lastValidFrontMs != 0 &&
                                 (currentMillis - tofData.lastValidFrontMs <= FRONT_TOF_STALE_TIMEOUT_MS);
        if (frontToFRecovered) {
            currentState = STATE_READING_SENSORS;
        }
    }

    // ==========================================
    // 📡 STATE: READ SENSORS & DECIDE NEXT MOVE
    // ==========================================
    if (currentMillis - lastToFTime >= TOF_INTERVAL_MS) {
        lastToFTime += TOF_INTERVAL_MS;
        if (currentMillis - lastToFTime >= TOF_INTERVAL_MS) {
            uint32_t missedIntervals = (currentMillis - lastToFTime) / TOF_INTERVAL_MS;
            lastToFTime += missedIntervals * TOF_INTERVAL_MS;
        }
        uint32_t tofReadStartUs = micros();
        ToF_ReadDistances(tofData);
        if (discardNextToFRead) {
            tofData.frontValid = tofData.leftValid = tofData.rightValid = false;
            tofData.lastValidFrontMs = 0;
            discardNextToFRead = false;
        }
        tofReadExecutionTimeUs = micros() - tofReadStartUs;
        currentMillis = millis();
        lastValidFrontMeasurementAgeMs = tofData.lastValidFrontMs != 0
            ? currentMillis - tofData.lastValidFrontMs
            : UINT32_MAX;
    }

    if (currentState == STATE_READING_SENSORS) {
        Motors_StopAll();
        bool frontToFReady = tofData.frontValid &&
                             tofData.frontMM < TOF_TIMEOUT_MM &&
                             tofData.lastValidFrontMs != 0 &&
                             (currentMillis - tofData.lastValidFrontMs <= FRONT_TOF_STALE_TIMEOUT_MS);
        if (!frontToFReady) {
            printTimingDiagnostics(currentMillis);
            return;
        }
        // Use the latest cached ToF measurements. Blocking I2C reads run only in the 20 ms ToF scheduler above.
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
            //OLED_PrintMaze(robotX, robotY, robotHeading);
            
            // Make navigation decision based on flood fill target
            makeNavigationDecision(nextX, nextY);
        } else {
            // No valid neighbor found — robot is stuck (shouldn't happen in a valid maze)
            // Stay in place and display error
            resetMotorState();
            //OLED_PrintMaze(robotX, robotY, robotHeading);
        }
        
        stateChangeTime = millis();
    }

    // ==========================================
    // ↩️ STATE: TURNING RIGHT 90°
    // ==========================================
    if (currentState == STATE_TURNING_RIGHT) {
        // Execute 90-degree right turn
        // Left motor forward, right motor backward
        
        // Check if turn is complete using encoder ticks
        int32_t currentLeftTicks = Encoder_GetLeftTicks();
        int32_t currentRightTicks = Encoder_GetRightTicks();
        
        int32_t leftTicksTurned = abs(currentLeftTicks - turnStartLeftTicks);
        int32_t rightTicksTurned = abs(currentRightTicks - turnStartRightTicks);
        
        bool leftTurnDone = leftTicksTurned * WHEEL_CIRC_MM / TICKS_PER_REV_LEFT >= TURN_DISTANCE_MM;
        bool rightTurnDone = rightTicksTurned * WHEEL_CIRC_MM / TICKS_PER_REV_RIGHT >= TURN_DISTANCE_MM;
        // Brake a wheel once it reaches its target; let the other finish its own travel.
        Motor_SetLeftSpeed(leftTurnDone ? 0 : (int16_t)TURN_SPEED);
        Motor_SetRightSpeed(rightTurnDone ? 0 : -(int16_t)TURN_SPEED);

        if (leftTurnDone && rightTurnDone) {
            // Update heading: right turn = +1
            robotHeading = (robotHeading + 1) % 4;

            bool finishedPostUturnTurn = false;
            if (pendingUturnRightTurns > 0) {
                pendingUturnRightTurns--;
                finishedPostUturnTurn = (pendingUturnRightTurns == 0);
            }

            resetMotorState();
            preparePostTurnAlignment();
            if (finishedPostUturnTurn) {
                backupStartLeftTicks = Encoder_GetLeftTicks();
                backupStartRightTicks = Encoder_GetRightTicks();
                currentState = STATE_BACKING_AFTER_UTURN;
            } else {
                currentState = STATE_READING_SENSORS;
            }
        }
    }

    // ==========================================
    // ↪️ STATE: TURNING LEFT 90°
    // ==========================================
    if (currentState == STATE_TURNING_LEFT) {
        // Execute 90-degree left turn
        // Left motor backward, right motor forward
        
        // Check if turn is complete using encoder ticks
        int32_t currentLeftTicks = Encoder_GetLeftTicks();
        int32_t currentRightTicks = Encoder_GetRightTicks();
        
        int32_t leftTicksTurned = abs(currentLeftTicks - turnStartLeftTicks);
        int32_t rightTicksTurned = abs(currentRightTicks - turnStartRightTicks);
        
        bool leftTurnDone = leftTicksTurned * WHEEL_CIRC_MM / TICKS_PER_REV_LEFT >= TURN_DISTANCE_MM;
        bool rightTurnDone = rightTicksTurned * WHEEL_CIRC_MM / TICKS_PER_REV_RIGHT >= TURN_DISTANCE_MM;
        Motor_SetLeftSpeed(leftTurnDone ? 0 : -(int16_t)TURN_SPEED);
        Motor_SetRightSpeed(rightTurnDone ? 0 : (int16_t)TURN_SPEED);

        if (leftTurnDone && rightTurnDone) {
            // Update heading: left turn = -1 (equivalent to +3 mod 4)
            robotHeading = (robotHeading + 3) % 4;
            
            resetMotorState();
            preparePostTurnAlignment();
            currentState = STATE_READING_SENSORS;
        }
    }

    // ==========================================
    // 🏆 STATE: GOAL REACHED — STOP
    // ==========================================
    // ==========================================
    // STATE: BACK UP 20 MM AFTER A 180 DEGREE TURN
    // ==========================================
    if (currentState == STATE_BACKING_AFTER_UTURN) {
        Motor_SetLeftSpeed(-(int16_t)POST_UTURN_BACKUP_SPEED);
        Motor_SetRightSpeed(-(int16_t)POST_UTURN_BACKUP_SPEED);

        int32_t currentLeftTicks = Encoder_GetLeftTicks();
        int32_t currentRightTicks = Encoder_GetRightTicks();

        int32_t leftTicksBacked = abs(currentLeftTicks - backupStartLeftTicks);
        int32_t rightTicksBacked = abs(currentRightTicks - backupStartRightTicks);
        float avgTicksBacked = (leftTicksBacked + rightTicksBacked) / 2.0f;

        if (avgTicksBacked >= POST_UTURN_BACKUP_TICKS) {
            resetMotorState();
            delay(20);
            currentState = STATE_READING_SENSORS;
        }
    }

    if (currentState == STATE_REACHED_GOAL) {
        Motors_StopAll();
        
        
        // Do nothing — robot stays stopped at the goal
    }

    // ==========================================
    // 📊 OLED DISPLAY UPDATE (200ms interval)
    // ==========================================
    printTimingDiagnostics(currentMillis);

    if (currentMillis - lastOLEDTime >= OLED_INTERVAL_MS) {
        lastOLEDTime += OLED_INTERVAL_MS;
        OLED_PrintPosition(robotX, robotY, robotHeading, getStateLabel(),
                           distanceTraveledInCell, prevLeftTicks, prevRightTicks);
    }
}
