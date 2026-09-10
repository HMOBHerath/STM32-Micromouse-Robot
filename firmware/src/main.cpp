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
#include "explore_return.h"
#include "route_replay.h"
#include "fast_run.h"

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

float wall_Kp = 1; // Wall follow Proportional
float wall_Kd = 0.05; // Wall follow Derivative

// ==========================================
// 📍 ODOMETRY & MAZE CONSTANTS
// ==========================================
const float WHEEL_CIRC_MM = 103.673;
const float CELL_SIZE_MM = 180.0;
const float CELL_COMPLETION_TOLERANCE_MM = 5;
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

enum RunMode { MODE_NORMAL = 0, MODE_EXPLORE_RETURN = 1, MODE_FAST_RUN = 2, MODE_SAME_PATH_RETURN = 3 };
enum RunPhase { PHASE_OUTBOUND, PHASE_RETURN, PHASE_FINISHED };
RunMode runMode = MODE_NORMAL;
RunPhase runPhase = PHASE_OUTBOUND;
RouteReplay outboundRoute;
RouteReplay fastRoute;
bool testRunCompleted = false;
bool fastSelectionArmed = false;
RunMode stoppedDipCandidate = MODE_FAST_RUN;
uint32_t stoppedDipSince = 0, fastStartTime = 0;
const uint32_t FAST_SELECTION_DEBOUNCE_MS = 100;
const uint32_t FAST_START_DELAY_MS = 3000;

RunMode readDipMode() {
    return static_cast<RunMode>((digitalRead(DIP_SWITCH_1_PIN) == LOW ? 1 : 0) |
                               (digitalRead(DIP_SWITCH_2_PIN) == LOW ? 2 : 0));
}

void readRunMode() {
    pinMode(DIP_SWITCH_1_PIN, INPUT_PULLUP);
    pinMode(DIP_SWITCH_2_PIN, INPUT_PULLUP);
    delay(20);
    runMode = readDipMode();
}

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
// Post-U-turn backup disabled.
// const float POST_UTURN_BACKUP_MM = 18.0;
// const float POST_UTURN_BACKUP_SPEED = 35.0;
// const uint32_t POST_UTURN_BACKUP_TIMEOUT_MS = 1000;
// Distance each wheel travels during 90° turn: (π × WHEEL_BASE) / 4
const float TURN_DISTANCE_MM = (3.14159f * WHEEL_BASE_MM) / 4.0f;
const float UTURN_DISTANCE_MM = 2.0f * TURN_DISTANCE_MM;

enum RobotState {
    STATE_MOVING_FORWARD, 
    STATE_READING_SENSORS,
    STATE_TURNING_LEFT,      // State for turning left 90 degrees
    STATE_TURNING_RIGHT,     // State for turning right 90 degrees
    STATE_UTURN_LEFT,        // Continuous 180-degree dead-end turn
    STATE_UTURN_RIGHT,
    // STATE_BACKING_AFTER_UTURN,
    // STATE_BACKUP_TIMEOUT_STOP,
    STATE_SENSOR_STALE_STOP,
    STATE_ROUTE_ERROR,
    STATE_WAIT_FAST,
    STATE_FAST_READY,
    STATE_REACHED_GOAL       // Robot has reached the target cell — stop!
};

RobotState currentState = STATE_READING_SENSORS;  // FIX: Start by reading sensors, not moving

void updateStatusLED() {
    bool finished = currentState == STATE_REACHED_GOAL;
    bool stopped = currentState == STATE_READING_SENSORS ||
                   currentState == STATE_SENSOR_STALE_STOP || currentState == STATE_ROUTE_ERROR;
    bool infinity = stopped && distances[robotX][robotY] == 255;
    digitalWrite(STATUS_LED_PIN, finished || (infinity && (millis() / 500U) % 2U) ? HIGH : LOW);
}

// --- Tracking Variables ---
float distanceTraveledInCell = 0.0;
uint16_t straightCellsRemaining = 1;
float straightDistanceTraveled = 0.0f;

bool isFastReturn() { return runMode == MODE_SAME_PATH_RETURN && runPhase == PHASE_RETURN; }
bool isContinuousRun() { return isFastReturn() || runMode == MODE_FAST_RUN; }
RouteReplay &activeRoute() { return runMode == MODE_FAST_RUN ? fastRoute : outboundRoute; }

void recordCellArrival() {
    ExploreReturn_RecordMove(robotX, robotY, robotHeading);
    if (runMode == MODE_SAME_PATH_RETURN) outboundRoute.recordMove(robotHeading);
    if (runMode == MODE_FAST_RUN) fastRoute.recordMove(robotHeading);
    if (robotHeading == DIR_NORTH && robotY < MAZE_SIZE - 1) robotY++;
    else if (robotHeading == DIR_EAST && robotX < MAZE_SIZE - 1) robotX++;
    else if (robotHeading == DIR_SOUTH && robotY > 0) robotY--;
    else if (robotHeading == DIR_WEST && robotX > 0) robotX--;
}
uint32_t lastControlTime = 0;
uint32_t lastControlSampleTime = 0;
uint32_t lastToFTime = 0;
bool goalOLEDDisplayed = false;
uint32_t lastTimingDebugPrintMs = 0;
unsigned long stateChangeTime = 0;
const uint32_t CONTROL_INTERVAL_MS = 1;
const uint32_t TOF_INTERVAL_MS = 20;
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
// int32_t backupStartLeftTicks = 0;
// int32_t backupStartRightTicks = 0;
// uint32_t backupStartTimeMs = 0;
// bool backupLeftDone = false;
// bool backupRightDone = false;
uint8_t pendingUturnRightTurns = 0;
bool postTurnAlignmentPending = false;
bool postTurnForwardMove = false;
bool discardNextToFRead = false;

const char* getStateLabel() {
    switch (currentState) {
        case STATE_MOVING_FORWARD:
            return postTurnForwardMove && distanceTraveledInCell < POST_TURN_ALIGNMENT_DISTANCE_MM
                ? "ALIGN" : "MOVE";
        case STATE_READING_SENSORS: return runPhase == PHASE_RETURN ? "RETURN" : "SCAN";
        case STATE_TURNING_LEFT: return "TURN L";
        case STATE_TURNING_RIGHT: return "TURN R";
        case STATE_UTURN_LEFT: return "180 L";
        case STATE_UTURN_RIGHT: return "180 R";
        // case STATE_BACKING_AFTER_UTURN: return "BACK";
        // case STATE_BACKUP_TIMEOUT_STOP: return "BACK ERR";
        case STATE_SENSOR_STALE_STOP: return "SAFE";
        case STATE_ROUTE_ERROR: return "ROUTE ERR";
        case STATE_WAIT_FAST: return "NO MAP";
        case STATE_FAST_READY: return "FAST IN 3";
        case STATE_REACHED_GOAL: return
            (robotX == 0 && robotY == 0 && runPhase == PHASE_FINISHED ? "HOME" : "GOAL");
        default: return "STATE";
    }
}

bool isGoalCell(uint8_t x, uint8_t y) {
    return (x >= GOAL_MIN_COORD && x <= GOAL_MAX_COORD &&
            y >= GOAL_MIN_COORD && y <= GOAL_MAX_COORD);
}

// Called after arrival as well as after a scan. Never clear maze memory here.
bool runFinishedAtCurrentCell() {
    if (runMode == MODE_NORMAL) {
        if (isGoalCell(robotX, robotY)) { testRunCompleted = true; return true; }
        return false;
    }
    if (runMode == MODE_FAST_RUN) {
        if (isGoalCell(robotX, robotY) && fastRoute.finished()) runPhase = PHASE_FINISHED;
        return runPhase == PHASE_FINISHED;
    }
    if (runPhase == PHASE_OUTBOUND && isGoalCell(robotX, robotY)) {
        runPhase = PHASE_RETURN;
        if (runMode == MODE_SAME_PATH_RETURN) outboundRoute.beginReturn();
        else ExploreReturn_Begin();
    }
    if (runPhase == PHASE_RETURN && robotX == 0 && robotY == 0 &&
        (runMode != MODE_SAME_PATH_RETURN || outboundRoute.finished())) {
        runPhase = PHASE_FINISHED;
        testRunCompleted = true;
    }
    return runPhase == PHASE_FINISHED;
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
    straightCellsRemaining = 1;
    straightDistanceTraveled = 0.0f;
}

// DIP changes affect only a completed run. Movement and error stops cannot
// trigger another run. No maze initialization occurs when starting fast mode.
bool serviceFastSelection() {
    if (currentState != STATE_REACHED_GOAL && currentState != STATE_WAIT_FAST &&
        currentState != STATE_FAST_READY) return false;
    RunMode selected = readDipMode();
    uint32_t now = millis();
    if (currentState == STATE_FAST_READY) {
        Motors_StopAll();
        if (selected != MODE_FAST_RUN) {
            currentState = STATE_REACHED_GOAL;
            goalOLEDDisplayed = false;
            fastSelectionArmed = false;
            return true;
        }
        if (now - fastStartTime < FAST_START_DELAY_MS) return true;
        // Returning home preserves the actual heading. A center-only test (or
        // completed fast run) requires manual placement at start facing north.
        if (robotX != 0 || robotY != 0) robotHeading = DIR_NORTH;
        robotX = robotY = 0;
        runMode = MODE_FAST_RUN;
        runPhase = PHASE_OUTBOUND;
        resetMotorState();
        pendingUturnRightTurns = 0;
        postTurnAlignmentPending = postTurnForwardMove = false;
        discardNextToFRead = true;
        tofData.frontValid = tofData.leftValid = tofData.rightValid = false;
        tofData.lastValidFrontMs = 0;
        lastControlTime = lastControlSampleTime = now;
        lastToFTime = now - TOF_INTERVAL_MS;
        goalOLEDDisplayed = false;
        currentState = STATE_READING_SENSORS;
        return false;
    }
    if (selected != stoppedDipCandidate) {
        stoppedDipCandidate = selected;
        stoppedDipSince = now;
    }
    if (now - stoppedDipSince < FAST_SELECTION_DEBOUNCE_MS) return false;
    if (selected != MODE_FAST_RUN) { fastSelectionArmed = true; return false; }
    if (!fastSelectionArmed) return false;
    fastSelectionArmed = false;
    bool validPosition = (robotX == 0 && robotY == 0) || isGoalCell(robotX, robotY);
    if (!testRunCompleted || !validPosition || !FastRun_Plan(fastRoute)) {
        currentState = STATE_WAIT_FAST;
        goalOLEDDisplayed = false;
        return false;
    }
    resetMotorState();
    fastStartTime = now;
    currentState = STATE_FAST_READY;
    OLED_PrintPosition(robotX, robotY, robotHeading, "FAST IN 3", 0, 0, 0);
    return true;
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

// Post-U-turn backup helper disabled along with its motor-control block below.
/*
void beginPostUturnBackup() {
    backupStartLeftTicks = Encoder_GetLeftTicks();
    backupStartRightTicks = Encoder_GetRightTicks();
    backupStartTimeMs = millis();
    backupLeftDone = backupRightDone = false;
    currentState = STATE_BACKING_AFTER_UTURN;
}
*/

float calculateForwardProfileSpeedMMps(float distanceMM, float accelerationStartMM = 0.0f,
                                      float totalDistanceMM = CELL_COMPLETION_DISTANCE_MM) {
    float remainingMM = totalDistanceMM - distanceMM;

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
    ExploreReturn_Observe(robotX, robotY, robotHeading,
        data.frontValid && data.frontMM < TOF_TIMEOUT_MM, wallFront);
    ExploreReturn_Observe(robotX, robotY, (robotHeading + 3) % 4,
        data.leftValid && data.leftMM > MIN_VALID_SIDE_TOF_MM && data.leftMM < TOF_TIMEOUT_MM, wallLeft);
    ExploreReturn_Observe(robotX, robotY, (robotHeading + 1) % 4,
        data.rightValid && data.rightMM > MIN_VALID_SIDE_TOF_MM && data.rightMM < TOF_TIMEOUT_MM, wallRight);
    // Recalculate distances based on new wall information
    FloodFill_CalculateDistances();
}

// ==========================================
// 🧭 HELPER: Navigation Decision Logic (Flood Fill Based)
// ==========================================
bool isDeadEnd(const ToFSensorData &data) {
    return data.frontValid && data.frontMM < WALL_DETECT_THRESHOLD &&
           data.leftValid && data.leftMM > MIN_VALID_SIDE_TOF_MM &&
           data.leftMM < SIDE_WALL_DETECT_THRESHOLD_MM &&
           data.rightValid && data.rightMM > MIN_VALID_SIDE_TOF_MM &&
           data.rightMM < SIDE_WALL_DETECT_THRESHOLD_MM;
}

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

    if (headingDiff == 2 && isDeadEnd(tofData)) {
        // Choose once from the calibrated side clearances. Ties turn right.
        bool turnLeft = tofData.leftMM > tofData.rightMM;
        pendingUturnRightTurns = 0;
        resetMotorState();
        delay(200);
        turnStartLeftTicks = Encoder_GetLeftTicks();
        turnStartRightTicks = Encoder_GetRightTicks();
        currentState = turnLeft ? STATE_UTURN_LEFT : STATE_UTURN_RIGHT;
        return;
    }
    
    if (headingDiff == 0) {
        // Already facing target - move forward
        pendingUturnRightTurns = 0;
        resetMotorState();
        postTurnForwardMove = postTurnAlignmentPending;
        postTurnAlignmentPending = false;
        if (isContinuousRun()) {
            straightCellsRemaining = activeRoute().straightCells(robotX, robotY, robotHeading);
            if (straightCellsRemaining == 0) {
                currentState = STATE_ROUTE_ERROR;
                return;
            }
        }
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
    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, LOW);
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
    ExploreReturn_Init();
    outboundRoute.reset();
    fastRoute.reset();
    testRunCompleted = fastSelectionArmed = false;
    stoppedDipCandidate = MODE_FAST_RUN;
    stoppedDipSince = millis();
    runPhase = PHASE_OUTBOUND;
    readRunMode();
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
    goalOLEDDisplayed = false;
    lastTimingDebugPrintMs = lastControlTime;
    // Start in STATE_READING_SENSORS so the robot makes its first navigation decision
    currentState = STATE_READING_SENSORS;
    if (runMode == MODE_FAST_RUN) currentState = STATE_WAIT_FAST;
}

// ==========================================
// ♾️ MAIN LOOP
// ==========================================
void loop() {
    updateStatusLED();  // Non-blocking: 1000 ms HIGH / 1000 ms LOW at infinity.
    if (serviceFastSelection()) return;
    if ((runMode == MODE_SAME_PATH_RETURN || runMode == MODE_FAST_RUN) && !activeRoute().healthy()) {
        currentState = STATE_ROUTE_ERROR;
        Motors_StopAll();
        return;
    }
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
            straightDistanceTraveled += mmMoved;

            // Pass intermediate cells at the full 180 mm pitch without resetting
            // encoders, PWM or PID. Retain overshoot from this control sample.
            while (isContinuousRun() && straightCellsRemaining > 1 && distanceTraveledInCell >= CELL_SIZE_MM) {
                recordCellArrival();
                --straightCellsRemaining;
                distanceTraveledInCell -= CELL_SIZE_MM;
            }

            bool frontToFRecent = tofData.lastValidFrontMs != 0 &&
                                  (currentMillis - tofData.lastValidFrontMs <= FRONT_TOF_STALE_TIMEOUT_MS);
            bool frontToFUsable = frontToFRecent && tofData.frontMM < TOF_TIMEOUT_MM;

            if (frontToFUsable && tofData.frontMM <= EMERGENCY_FRONT_STOP_DISTANCE_MM) {
                // An unexpected stop mid-segment cannot safely restart from a
                // cell center. Hold until reset rather than lose partial travel.
                if (isContinuousRun() && (straightCellsRemaining > 1 ||
                    distanceTraveledInCell < CELL_SIZE_MM * EMERGENCY_CELL_COUNT_RATIO)) {
                    resetMotorState();
                    currentState = STATE_ROUTE_ERROR;
                    return;
                }
                if (distanceTraveledInCell >= CELL_SIZE_MM * EMERGENCY_CELL_COUNT_RATIO) {
                    recordCellArrival();
                }

                resetMotorState();

                if (runFinishedAtCurrentCell()) {
                    currentState = STATE_REACHED_GOAL;
                } else {
                    currentState = STATE_READING_SENSORS;
                }
                recordMotorControlExecutionTime(controlStartUs);
                return;
            }

            if (!frontToFRecent) {
                bool interruptedReturn = isContinuousRun();
                resetMotorState();
                currentState = interruptedReturn ? STATE_ROUTE_ERROR : STATE_SENSOR_STALE_STOP;
                recordMotorControlExecutionTime(controlStartUs);
                return;
            }

            if (straightCellsRemaining == 1 && distanceTraveledInCell >= CELL_COMPLETION_DISTANCE_MM) {
                recordCellArrival();
                
                resetMotorState();

                // FIX: Check if we've reached the goal BEFORE doing anything else
                if (runFinishedAtCurrentCell()) {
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
                float profileDistance = isContinuousRun() ? straightDistanceTraveled : distanceTraveledInCell;
                float profileEnd = profileDistance + (straightCellsRemaining - 1) * CELL_SIZE_MM +
                    CELL_COMPLETION_DISTANCE_MM - distanceTraveledInCell;
                float desiredSpeedMMps = calculateForwardProfileSpeedMMps(profileDistance,
                    postTurnForwardMove ? POST_TURN_ALIGNMENT_DISTANCE_MM : 0.0f, profileEnd);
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
        if (runFinishedAtCurrentCell()) {
            resetMotorState();
            currentState = STATE_REACHED_GOAL;
            return;
        }
        
        // Use the centralized FloodFill_GetNextCell instead of inline logic
        uint8_t nextX = robotX;
        uint8_t nextY = robotY;
        
        bool hasNextCell = runMode == MODE_FAST_RUN
            ? fastRoute.nextCell(robotX, robotY, nextX, nextY)
            : runPhase == PHASE_RETURN
            ? (runMode == MODE_SAME_PATH_RETURN
                ? outboundRoute.nextCell(robotX, robotY, nextX, nextY)
                : ExploreReturn_GetNextCell(robotX, robotY, nextX, nextY))
            : FloodFill_GetNextCell(robotX, robotY, nextX, nextY);
        if ((runMode == MODE_SAME_PATH_RETURN || runMode == MODE_FAST_RUN) && !activeRoute().healthy()) hasNextCell = false;
        if (hasNextCell) {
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

            if (pendingUturnRightTurns > 0) {
                pendingUturnRightTurns--;
            }

            resetMotorState();
            preparePostTurnAlignment();
            // Backup disabled after the U-turn; stay stopped for a fresh scan.
            // beginPostUturnBackup();
            currentState = STATE_READING_SENSORS;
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
    // STATE: CONTINUOUS DEAD-END U-TURN
    // ==========================================
    if (currentState == STATE_UTURN_LEFT || currentState == STATE_UTURN_RIGHT) {
        bool turnLeft = currentState == STATE_UTURN_LEFT;
        int32_t leftTicksTurned = abs(Encoder_GetLeftTicks() - turnStartLeftTicks);
        int32_t rightTicksTurned = abs(Encoder_GetRightTicks() - turnStartRightTicks);
        bool leftTurnDone = leftTicksTurned * WHEEL_CIRC_MM / TICKS_PER_REV_LEFT >= UTURN_DISTANCE_MM;
        bool rightTurnDone = rightTicksTurned * WHEEL_CIRC_MM / TICKS_PER_REV_RIGHT >= UTURN_DISTANCE_MM;

        Motor_SetLeftSpeed(leftTurnDone ? 0 : (int16_t)(turnLeft ? -TURN_SPEED : TURN_SPEED));
        Motor_SetRightSpeed(rightTurnDone ? 0 : (int16_t)(turnLeft ? TURN_SPEED : -TURN_SPEED));

        if (leftTurnDone && rightTurnDone) {
            // Update heading only after the full rotation; no scan or reset at 90 degrees.
            robotHeading = (robotHeading + 2) % 4;
            resetMotorState();
            preparePostTurnAlignment();
            // Backup disabled after the U-turn; stay stopped for a fresh scan.
            // beginPostUturnBackup();
            currentState = STATE_READING_SENSORS;
        }
    }

    // Entire post-U-turn backup routine disabled, including both reverse commands.
    /*
    if (currentState == STATE_BACKING_AFTER_UTURN) {
        int32_t currentLeftTicks = Encoder_GetLeftTicks();
        int32_t currentRightTicks = Encoder_GetRightTicks();

        // Reverse ticks are negative. Forward movement must not count as backup.
        float leftBackedMM = (backupStartLeftTicks - currentLeftTicks) * WHEEL_CIRC_MM / TICKS_PER_REV_LEFT;
        float rightBackedMM = (backupStartRightTicks - currentRightTicks) * WHEEL_CIRC_MM / TICKS_PER_REV_RIGHT;
        // Latch each stop so encoder bounce cannot restart a completed wheel.
        backupLeftDone = backupLeftDone || leftBackedMM >= POST_UTURN_BACKUP_MM;
        backupRightDone = backupRightDone || rightBackedMM >= POST_UTURN_BACKUP_MM;

        if (backupLeftDone && backupRightDone) {
            resetMotorState();
            // Settle and flush so navigation uses a scan captured after backup.
            preparePostTurnAlignment();
            currentState = STATE_READING_SENSORS;
        } else if (millis() - backupStartTimeMs >= POST_UTURN_BACKUP_TIMEOUT_MS) {
            // A stalled wheel or missing encoder signal must not keep reversing.
            // Hold stopped until reset; do not navigate from an incomplete maneuver.
            resetMotorState();
            currentState = STATE_BACKUP_TIMEOUT_STOP;
        } else {
            Motor_SetLeftSpeed(backupLeftDone ? 0 : -(int16_t)POST_UTURN_BACKUP_SPEED);
            Motor_SetRightSpeed(backupRightDone ? 0 : -(int16_t)POST_UTURN_BACKUP_SPEED);
        }
    }
    */

    if (currentState == STATE_REACHED_GOAL) {
        Motors_StopAll();
        
        
        // Do nothing — robot stays stopped at the goal
    }

    // ==========================================
    // OLED updates once at the goal to avoid blocking control during movement.
    // ==========================================
    printTimingDiagnostics(currentMillis);

    if ((currentState == STATE_REACHED_GOAL || currentState == STATE_WAIT_FAST) && !goalOLEDDisplayed) {
        OLED_PrintPosition(robotX, robotY, robotHeading, getStateLabel(),
                           distanceTraveledInCell, prevLeftTicks, prevRightTicks);
        goalOLEDDisplayed = true;
    }
}
