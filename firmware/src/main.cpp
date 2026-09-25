#include <Arduino.h>
#include "config.h"
#include "motors.h"
#include "encoders.h"
#include "pid.h"
#include "tof.h"
#include "wall_pid.h"
#include "floodfill.h" 
#include "front_approach.h"
#include "explore_return.h"
#include "route_replay.h"
#include "fast_run.h"
#include "bmi160_gyro.h"

#define ENABLE_TIMING_DEBUG 0

PID_Controller leftPID;
PID_Controller rightPID;

// ==========================================
// 🛠️ PID TUNING CONSTANTS
// ==========================================
float Kp = 1.0f;
float Ki = 0.0f;
float Kd = 0.0f;
float targetSpeedMMps = 240.0f;
float minimumProfileSpeedMMps = 150.0f;
float straightEncoderKp = 0.003f; // PWM correction per mm/s wheel-speed difference
float headingKp = 0.40f;         // PWM correction per degree of heading error
float headingKd = 0.02f;         // PWM correction per degree/second of yaw rate
float speedFilterAlpha = 0.10f;
float minMovingPwmLeft = 60.0f;
float minMovingPwmRight = 60.0f;
float baseForwardPwm = 80.0f;
float targetForwardPwm = 170.0f;
const float normalSearchBoundaryPwm = 140.0f;
float maxSpeedPidTrimPwm = 18.0f;
float maxForwardPwmStep = 5.0f;

float wall_Kp = 0.55; // Wall follow Proportional
float wall_Kd = 0.12; // Wall follow Derivative

// ==========================================
// 📍 ODOMETRY & MAZE CONSTANTS
// ==========================================
const float WHEEL_CIRC_MM = 103.678;
const float CELL_SIZE_MM = 192.0;
const float CELL_COMPLETION_TOLERANCE_MM = 0.0;
const float CELL_COMPLETION_DISTANCE_MM = CELL_SIZE_MM - CELL_COMPLETION_TOLERANCE_MM;
const float START_REAR_TO_AXLE_MM = 22.0f;
const float FIRST_CELL_DISTANCE_MM = CELL_SIZE_MM + (CELL_SIZE_MM/2 - START_REAR_TO_AXLE_MM);
const float ACCEL_DISTANCE_MM = 30.0;
const float BRAKE_DISTANCE_MM = 100.0;
const float EMERGENCY_CELL_COUNT_RATIO = 0.5;

// ==========================================
// 🗺️ FLOOD FILL & POSITION TRACKING
// ==========================================
uint8_t robotX = 0;  // Robot's current X position in maze
uint8_t robotY = 0;  // Robot's current Y position in maze
uint8_t robotHeading = DIR_NORTH;  // Robot's facing direction

enum RunMode { MODE_NORMAL = 0, MODE_FAST_RUN_52 = 1, MODE_EXPLORE_RETURN = 2, MODE_NONE = 3 };
enum RunPhase { PHASE_OUTBOUND, PHASE_RETURNING, PHASE_FINISHED };
RunMode runMode = MODE_NORMAL;
RunPhase runPhase = PHASE_OUTBOUND;
RouteReplay fastRoute;
bool testRunCompleted = false;
bool fastSelectionArmed = false;
bool fastReturnTurnPending = false;
uint8_t fastReturnRightTurnsRemaining = 0;
RunMode stoppedDipCandidate = MODE_FAST_RUN_52;
RunMode pendingFastMode = MODE_FAST_RUN_52;
uint32_t stoppedDipSince = 0, fastStartTime = 0;
const uint32_t FAST_SELECTION_DEBOUNCE_MS = 100;
const uint32_t FAST_START_DELAY_MS = 3000;
const uint32_t FAST_RETURN_PAUSE_MS = 500;

RunMode readDipMode() {
    const uint8_t dipSelection =
        (digitalRead(DIP_SWITCH_1_PIN) == LOW ? 1 : 0) |
        (digitalRead(DIP_SWITCH_2_PIN) == LOW ? 2 : 0);
    return static_cast<RunMode>(dipSelection);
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
const float SWITCH_1_ON_SIDE_WALL_TARGET_DISTANCE_MM = 55.5f;
const float MIN_VALID_SIDE_TOF_MM = 5.0f;
const uint32_t FRONT_TOF_STALE_TIMEOUT_MS = 200;
// Gyro-turn controller tuning. MIN_TURN_PWM must remain high enough to
// physically rotate both wheels; MAX_TURN_PWM limits the initial fast turn.
const float TURN_KP = 0.70f;                // PWM per degree of heading error
const float TURN_KD = 0.03f;                // PWM per degree/second of gyro rate
const float MAX_TURN_PWM = 60.0f;
const float MIN_TURN_PWM = 55.0f;
const float TURN_ANGLE_TOLERANCE_DEG = 3.0f;
const float TURN_SETTLE_RATE_DPS = 5.0f;
const float TURN_ENCODER_SAFETY_FACTOR = 1.75f;
const float MAZE_HEADING_NORTH_DEG = 0.0f;
const float MAZE_HEADING_EAST_DEG = 90.0f;
const float MAZE_HEADING_SOUTH_DEG = 180.0f;
const float MAZE_HEADING_WEST_DEG = 270.0f;
const uint32_t POST_TURN_SETTLE_MS = 80;          // Normal search
const uint32_t FAST_RUN_POST_TURN_SETTLE_MS = 30; // Both fast-run modes
const float POST_TURN_ALIGNMENT_DISTANCE_MM = 30.0f;
// Post-U-turn backup disabled.
// const float POST_UTURN_BACKUP_MM = 18.0;
// const float POST_UTURN_BACKUP_SPEED = 35.0;
// const uint32_t POST_UTURN_BACKUP_TIMEOUT_MS = 1000;
// Distance each wheel travels during an in-place 90-degree turn.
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
    STATE_FAST_RETURN_PAUSE,
    STATE_MODE_DISABLED,
    STATE_REACHED_GOAL       // Robot has reached the target cell — stop!
};

RobotState currentState = STATE_READING_SENSORS;  // FIX: Start by reading sensors, not moving

// --- Tracking Variables ---
float distanceTraveledInCell = 0.0;
uint16_t straightCellsRemaining = 1;
float straightDistanceTraveled = 0.0f;
float desiredHeading = 0.0f;
bool normalSearchRolling = false;
bool startingCellOffsetPending = true;

bool isFastRunMode(RunMode mode) { return mode == MODE_FAST_RUN_52; }
bool isFastRunMode() { return isFastRunMode(runMode); }
bool usesStraightGyroControl() {
    return runMode == MODE_NORMAL || runMode == MODE_FAST_RUN_52 ||
           runMode == MODE_EXPLORE_RETURN;
}
bool isNormalSearch() {
    return (runMode == MODE_NORMAL && runPhase == PHASE_OUTBOUND) ||
           (runMode == MODE_EXPLORE_RETURN && runPhase != PHASE_FINISHED);
}
bool isContinuousRun() { return isFastRunMode(); }
float sideWallTargetDistanceMM() {
    return runMode == MODE_FAST_RUN_52
        ? SWITCH_1_ON_SIDE_WALL_TARGET_DISTANCE_MM
        : SIDE_WALL_TARGET_DISTANCE_MM;
}

float activeCellDistanceMM() {
    return startingCellOffsetPending ? FIRST_CELL_DISTANCE_MM : CELL_SIZE_MM;
}

float activeCellCompletionDistanceMM() {
    return activeCellDistanceMM() - CELL_COMPLETION_TOLERANCE_MM;
}

void recordCellArrival() {
    if (isFastRunMode()) {
        // FastRun_Plan() puts RouteReplay into returning/replay mode, where
        // recordMove() consumes the expected planned step; it does not append.
        fastRoute.recordMove(robotHeading);
    } else {
        ExploreReturn_RecordMove(robotX, robotY, robotHeading);
    }
    if (robotHeading == DIR_NORTH && robotY < MAZE_SIZE - 1) robotY++;
    else if (robotHeading == DIR_EAST && robotX < MAZE_SIZE - 1) robotX++;
    else if (robotHeading == DIR_SOUTH && robotY > 0) robotY--;
    else if (robotHeading == DIR_WEST && robotX > 0) robotX--;
    startingCellOffsetPending = false;
}
uint32_t lastControlTime = 0;
uint32_t lastControlSampleTime = 0;
uint32_t lastToFTime = 0;
uint32_t lastTimingDebugPrintMs = 0;
unsigned long stateChangeTime = 0;
uint32_t fastReturnPauseStartMs = 0;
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
float turnStartHeading = 0.0f;
float turnTargetHeading = 0.0f;
float mazeHeadingReference = 0.0f;
bool gyroTurnActive = false;
bool turnIs180Degrees = false;
bool turnFinalCorrectionActive = false;
bool gyroSampleValid = true;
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
        case STATE_READING_SENSORS: return "SCAN";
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
        case STATE_FAST_RETURN_PAUSE: return "RETURN WAIT";
        case STATE_MODE_DISABLED: return "IDLE";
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
    if (isFastRunMode()) {
        if (runPhase == PHASE_OUTBOUND && isGoalCell(robotX, robotY) &&
            fastRoute.finished()) {
            // Rewind the consumed outbound replay in place. The homeward leg
            // follows the exact same cells in reverse; no path search occurs at
            // the center and the learned map remains untouched.
            runPhase = PHASE_RETURNING;
            startingCellOffsetPending = false;
            fastReturnRightTurnsRemaining = 0;
            fastReturnTurnPending = fastRoute.reverseCompletedRoute();
            return false;
        }
        if (runPhase == PHASE_RETURNING && robotX == 0 && robotY == 0 &&
            fastRoute.finished()) {
            runPhase = PHASE_FINISHED;
            fastReturnTurnPending = false;
            fastReturnRightTurnsRemaining = 0;
        }
        return runPhase == PHASE_FINISHED;
    }
    if (runMode == MODE_EXPLORE_RETURN) {
        if (runPhase == PHASE_OUTBOUND && isGoalCell(robotX, robotY)) {
            // Keep the learned walls and travelled passages, then explore any
            // observed open branches while working back toward the start.
            runPhase = PHASE_RETURNING;
            testRunCompleted = true;
            ExploreReturn_Begin();
            return false;
        }
        if (runPhase == PHASE_RETURNING && robotX == 0 && robotY == 0) {
            runPhase = PHASE_FINISHED;
        }
        return runPhase == PHASE_FINISHED;
    }
    if (runMode == MODE_NORMAL && isGoalCell(robotX, robotY)) {
        runPhase = PHASE_FINISHED;
        testRunCompleted = true;
        return true;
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
    normalSearchRolling = false;
}

// DIP changes affect a completed run or a failed fast run. No maze
// initialization occurs when starting fast mode.
bool serviceFastSelection() {
    // A fast run can wait indefinitely in SCAN when the front sensor has not
    // produced a fresh reading. Allow a deliberate switch away from Fast to
    // abort that attempt, then use the normal Fast selection handshake to
    // rebuild the route from the preserved map.
    bool restartableFastScan =
        currentState == STATE_READING_SENSORS && isFastRunMode();
    if (currentState != STATE_REACHED_GOAL &&
        currentState != STATE_WAIT_FAST &&
        currentState != STATE_FAST_READY &&
        currentState != STATE_ROUTE_ERROR &&
        !restartableFastScan)
        return false;
    RunMode selected = readDipMode();
    uint32_t now = millis();
    if (currentState == STATE_FAST_READY) {
        Motors_StopAll();
        if (selected != pendingFastMode) {
            currentState = STATE_REACHED_GOAL;
            fastSelectionArmed = false;
            return true;
        }
        if (now - fastStartTime < FAST_START_DELAY_MS) return true;
        // The mouse has been manually placed at the start facing maze North.
        // Preserve the integrated gyro heading and make that physical
        // orientation the absolute maze-heading reference for this fast run.
        robotX = 0;
        robotY = 0;
        robotHeading = DIR_NORTH;
        gyroSampleValid = BMI160Gyro_Update();
        mazeHeadingReference = currentHeading;
        runMode = pendingFastMode;
        runPhase = PHASE_OUTBOUND;
        resetMotorState();
        startingCellOffsetPending = true;
        pendingUturnRightTurns = 0;
        fastReturnTurnPending = false;
        fastReturnRightTurnsRemaining = 0;
        postTurnAlignmentPending = postTurnForwardMove = false;
        discardNextToFRead = true;
        tofData.frontValid = tofData.leftValid = tofData.rightValid = false;
        tofData.lastValidFrontMs = 0;
        lastControlTime = lastControlSampleTime = now;
        lastToFTime = now - TOF_INTERVAL_MS;
        currentState = STATE_READING_SENSORS;
        return false;
    }
    if (selected != stoppedDipCandidate) {
        stoppedDipCandidate = selected;
        stoppedDipSince = now;
    }
    // A route-error retry is already safely stopped. Latch the deliberate
    // switch away from Fast as soon as it is observed; the new Fast selection
    // below must still pass its normal debounce before starting the countdown.
    if ((currentState == STATE_ROUTE_ERROR || restartableFastScan) &&
        !isFastRunMode(selected)) {
        if (restartableFastScan) {
            // Latch a stopped state immediately. Otherwise a recovered sensor
            // could resume the old attempt before the new Fast selection.
            resetMotorState();
            currentState = STATE_ROUTE_ERROR;
        }
        fastSelectionArmed = true;
        return restartableFastScan;
    }
    if (now - stoppedDipSince < FAST_SELECTION_DEBOUNCE_MS) return false;
    if (!isFastRunMode(selected)) { fastSelectionArmed = true; return false; }
    if (!fastSelectionArmed) return false;
    fastSelectionArmed = false;
    bool retryingRouteError = (currentState == STATE_ROUTE_ERROR);
    bool validPosition = retryingRouteError ||
                         (robotX == 0 && robotY == 0) ||
                         isGoalCell(robotX, robotY);
    if (!testRunCompleted || !validPosition) {
        currentState = STATE_WAIT_FAST;
        return false;
    }

    // Every selection starts from a fresh replay generated from the preserved
    // successful test-run map. Do not initialize or update any maze data here.
    robotX = 0;
    robotY = 0;
    robotHeading = DIR_NORTH;
    startingCellOffsetPending = true;
    fastRoute.reset();
    if (!FastRun_Plan(fastRoute)) {
        currentState = STATE_WAIT_FAST;
        return false;
    }
    pendingFastMode = selected;
    resetMotorState();
    fastStartTime = now;
    currentState = STATE_FAST_READY;
    return true;
}

void preparePostTurnAlignment() {
    // Motors have already been braked by resetMotorState().
    const uint32_t settleTimeMs = isFastRunMode()
        ? FAST_RUN_POST_TURN_SETTLE_MS
        : POST_TURN_SETTLE_MS;
    delay(settleTimeMs);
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
    if (isFastRunMode()) return;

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

float mazeHeadingDegrees(uint8_t heading) {
    switch (heading) {
        case DIR_EAST: return MAZE_HEADING_EAST_DEG;
        case DIR_SOUTH: return MAZE_HEADING_SOUTH_DEG;
        case DIR_WEST: return MAZE_HEADING_WEST_DEG;
        default: return MAZE_HEADING_NORTH_DEG;
    }
}

float normalizeHeadingErrorDegrees(float error) {
    error = fmodf(error, 360.0f);
    if (error > 180.0f) error -= 360.0f;
    if (error < -180.0f) error += 360.0f;
    return error;
}

void beginMazeHeadingTurn(uint8_t targetMazeHeading, RobotState turnState,
                          bool is180Degrees) {
    turnStartLeftTicks = Encoder_GetLeftTicks();
    turnStartRightTicks = Encoder_GetRightTicks();
    gyroTurnActive = true;
    turnIs180Degrees = is180Degrees;
    turnFinalCorrectionActive = false;

    gyroSampleValid = BMI160Gyro_Update();
    turnStartHeading = currentHeading;
    turnTargetHeading = mazeHeadingReference + mazeHeadingDegrees(targetMazeHeading);
    currentState = turnState;
}

void begin90DegreeTurn(bool turnLeft, uint8_t targetMazeHeading) {
    beginMazeHeadingTurn(targetMazeHeading,
                         turnLeft ? STATE_TURNING_LEFT : STATE_TURNING_RIGHT,
                         false);
}

void begin180DegreeTurn(bool turnLeft) {
    const uint8_t targetMazeHeading = (robotHeading + 2) % 4;
    beginMazeHeadingTurn(targetMazeHeading,
                         turnLeft ? STATE_UTURN_LEFT : STATE_UTURN_RIGHT,
                         true);
}

// Split the center turnaround into two relative gyro-controlled right turns.
// Each segment has an unambiguous 90-degree error and its own settle check.
void beginFastReturn90DegreeTurn() {
    turnStartLeftTicks = Encoder_GetLeftTicks();
    turnStartRightTicks = Encoder_GetRightTicks();
    gyroTurnActive = true;
    turnIs180Degrees = false;
    turnFinalCorrectionActive = false;

    gyroSampleValid = BMI160Gyro_Update();
    turnStartHeading = currentHeading;
    turnTargetHeading = currentHeading + 90.0f;
    currentState = STATE_TURNING_RIGHT;
}

bool serviceGyroTurn(bool turnLeft, float encoderDistanceMM) {
    float headingError = normalizeHeadingErrorDegrees(
        turnTargetHeading - currentHeading);

    // At exactly 180 degrees either normalized sign is valid. Keep the chosen
    // dead-end direction until the remaining error is under 90 degrees, then
    // allow the PD controller to reverse gently if the target is overshot.
    if (turnIs180Degrees && fabsf(headingError) > 90.0f) {
        if (turnLeft && headingError > 0.0f) headingError -= 360.0f;
        if (!turnLeft && headingError < 0.0f) headingError += 360.0f;
    }
    if ((turnLeft && headingError > 0.0f) ||
        (!turnLeft && headingError < 0.0f)) {
        turnFinalCorrectionActive = true;
    }
    const bool angleReached = fabsf(headingError) <= TURN_ANGLE_TOLERANCE_DEG;
    const bool rotationSettled = fabsf(correctedGyroZ) <= TURN_SETTLE_RATE_DPS;

    const int32_t leftTicksTurned = abs(Encoder_GetLeftTicks() - turnStartLeftTicks);
    const int32_t rightTicksTurned = abs(Encoder_GetRightTicks() - turnStartRightTicks);
    const float leftEncoderDistanceMM =
        leftTicksTurned * WHEEL_CIRC_MM / TICKS_PER_REV_LEFT;
    const float rightEncoderDistanceMM =
        rightTicksTurned * WHEEL_CIRC_MM / TICKS_PER_REV_RIGHT;
    const float encoderSafetyDistanceMM =
        encoderDistanceMM * TURN_ENCODER_SAFETY_FACTOR;
    const bool encoderSafetyExceeded =
        leftEncoderDistanceMM > encoderSafetyDistanceMM ||
        rightEncoderDistanceMM > encoderSafetyDistanceMM;

    if (!gyroSampleValid || encoderSafetyExceeded) {
        // Encoders are not used to shape or complete a turn. They only stop an
        // implausibly long rotation if the primary gyro feedback cannot do so.
        Motors_StopAll();
        return false;
    }

    // Completion requires both position and rate. Brake inside the angle
    // window while residual angular velocity settles instead of latching on a
    // crossing or driving a needless minimum-PWM correction.
    if (angleReached) {
        Motors_StopAll();
        return rotationSettled;
    }

    float turnCommand = TURN_KP * headingError - TURN_KD * correctedGyroZ;
    if (fabsf(turnCommand) < 0.001f) {
        turnCommand = headingError;
    }

    // Any reversal against the originally requested turn direction is a final
    // braking/correction action, so cap it at the minimum usable motor PWM.
    const bool reverseCorrection = turnLeft
        ? turnCommand > 0.0f
        : turnCommand < 0.0f;
    const float commandLimit = (turnFinalCorrectionActive || reverseCorrection)
        ? MIN_TURN_PWM
        : MAX_TURN_PWM;
    const float commandMagnitude = constrain(
        fabsf(turnCommand), MIN_TURN_PWM, commandLimit);
    const int16_t signedTurnPwm = static_cast<int16_t>(
        turnCommand > 0.0f ? commandMagnitude : -commandMagnitude);

    // Positive heading command is a right turn: left wheel forward and right
    // wheel backward. Both wheels always receive the same controlled magnitude.
    Motor_SetLeftSpeed(signedTurnPwm);
    Motor_SetRightSpeed(-signedTurnPwm);
    return false;
}

void makeNavigationDecision(uint8_t nextX, uint8_t nextY,
                            const ToFSensorData &navigationToF = tofData) {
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

    // Returning over the completed fast route always starts with the cell just
    // traversed, directly behind the mouse. Start that in-place 180-degree turn
    // without waiting for a front ToF sample at the center. Forward motion still
    // waits for the normal fresh scan after the turn.
    if (fastReturnTurnPending) {
        fastReturnTurnPending = false;
        if (headingDiff == 2) {
            pendingUturnRightTurns = 0;
            fastReturnRightTurnsRemaining = 2;
            resetMotorState();
            delay(FAST_RUN_POST_TURN_SETTLE_MS);
            beginFastReturn90DegreeTurn();
            return;
        }
    }

    if (headingDiff == 2 && isDeadEnd(navigationToF)) {
        // Choose once from the calibrated side clearances. Ties turn right.
        bool turnLeft = navigationToF.leftMM > navigationToF.rightMM;
        pendingUturnRightTurns = 0;
        resetMotorState();
        delay(isFastRunMode() ? 30 : 200);
        begin180DegreeTurn(turnLeft);
        return;
    }
    
    if (headingDiff == 0) {
        // Already facing target - move forward
        pendingUturnRightTurns = 0;
        resetMotorState();
        postTurnForwardMove = postTurnAlignmentPending;
        postTurnAlignmentPending = false;
        if (isContinuousRun()) {
            straightCellsRemaining = fastRoute.straightCells(robotX, robotY, robotHeading);
            if (straightCellsRemaining == 0) {
                currentState = STATE_ROUTE_ERROR;
                return;
            }
        }
        desiredHeading = currentHeading;
        currentState = STATE_MOVING_FORWARD;
    }
    else if (headingDiff == 1) {
        // Need to turn RIGHT 90°
        resetMotorState();
        delay(isFastRunMode() ? 30 : 200);  // Let robot settle before turning
        begin90DegreeTurn(false, targetHeading);
    }
    else if (headingDiff == 3) {
        pendingUturnRightTurns = 0;
        // Need to turn LEFT 90°
        resetMotorState();
        delay(isFastRunMode() ? 30 : 200);  // Let robot settle before turning
        begin90DegreeTurn(true, targetHeading);
    }
    else if (headingDiff == 2) {
        pendingUturnRightTurns = 2;
        // Need to U-turn (180°) — do a right turn first;
        // after it completes, STATE_READING_SENSORS will re-evaluate
        // and trigger another right turn to complete the 180°
        resetMotorState();
        delay(isFastRunMode() ? 30 : 200);  // Let robot settle before turning
        begin90DegreeTurn(false, (robotHeading + 1) % 4);
    }
}

// ==========================================
// 🚀 SETUP
// ==========================================
// Handle a full cell crossing during normal search. Straight decisions keep
// motor output, controller history and encoder references continuous.
bool processNormalSearchCellBoundary(float completedCellDistanceMM) {
    recordCellArrival();
    bool runFinished = runFinishedAtCurrentCell();
    if (runFinished) Motors_StopAll();

    ToFSensorData navigationToF = tofData;
    navigationToF.frontValid = true;
    updateFloodFillMap(navigationToF);

    if (runFinished) {
        resetMotorState();
        currentState = STATE_REACHED_GOAL;
        return false;
    }

    // OFF/OFF continues using flood fill. OFF/ON switches at the center to the
    // explore-return selector, which can visit observed open frontiers first.
    uint8_t nextX = robotX;
    uint8_t nextY = robotY;
    bool hasNextCell = runMode == MODE_EXPLORE_RETURN &&
                       runPhase == PHASE_RETURNING
        ? ExploreReturn_GetNextCell(robotX, robotY, nextX, nextY)
        : FloodFill_GetNextCell(robotX, robotY, nextX, nextY);
    if (!hasNextCell) {
        resetMotorState();
        currentState = STATE_ROUTE_ERROR;
        return false;
    }

    bool continueStraight =
        (robotHeading == DIR_NORTH && nextX == robotX && nextY == robotY + 1) ||
        (robotHeading == DIR_EAST  && nextX == robotX + 1 && nextY == robotY) ||
        (robotHeading == DIR_SOUTH && nextX == robotX && nextY + 1 == robotY) ||
        (robotHeading == DIR_WEST  && nextX + 1 == robotX && nextY == robotY);

    if (continueStraight) {
        distanceTraveledInCell -= completedCellDistanceMM;
        postTurnForwardMove = false;
        pendingUturnRightTurns = 0;
        normalSearchRolling = true;
        return true;
    }

    makeNavigationDecision(nextX, nextY, navigationToF);
    return false;
}

void setup() {
    delay(500);

#if ENABLE_TIMING_DEBUG
    Serial.begin(115200);
#endif
    
    Motors_Init();
    Encoders_Init();
    ToF_Init();
    if (!BMI160Gyro_Init()) {
        // A standalone 90-degree turn cannot safely complete without its primary
        // angle sensor. Keep the drivetrain braked if the BMI160 is unavailable.
        Motors_StopAll();
        while (true) {
            delay(1000);
        }
    }
    // BMI160Gyro_Init() establishes the startup orientation. All maze-cardinal
    // 90-degree targets remain referenced to this heading for the whole run.
    mazeHeadingReference = currentHeading;

    PID_Init(&leftPID, Kp, Ki, Kd);
    PID_Init(&rightPID, Kp, Ki, Kd);
    WallPID_Init(wall_Kp, wall_Kd);
    
    // Initialize Flood Fill Algorithm
    FloodFill_Init();
    ExploreReturn_Init();
    fastRoute.reset();
    testRunCompleted = fastSelectionArmed = fastReturnTurnPending = false;
    fastReturnRightTurnsRemaining = 0;
    stoppedDipSince = millis();
    runPhase = PHASE_OUTBOUND;
    readRunMode();
    stoppedDipCandidate = runMode;
    pendingFastMode = isFastRunMode() ? runMode : MODE_FAST_RUN_52;
    robotX = 0;  // Starting position
    robotY = 0;
    robotHeading = DIR_NORTH;  // Facing north

    // NOTE: We do NOT scan walls here — sensors need time to stabilize.
    // The first real wall scan happens in STATE_READING_SENSORS after this delay.
    delay(3000);

    resetMotorState();
    startingCellOffsetPending = true;
    lastControlTime = millis();
    lastControlSampleTime = lastControlTime;
    lastToFTime = lastControlTime - TOF_INTERVAL_MS;
    lastTimingDebugPrintMs = lastControlTime;
    // Start in STATE_READING_SENSORS so the robot makes its first navigation decision
    currentState = STATE_READING_SENSORS;
    if (isFastRunMode()) currentState = STATE_WAIT_FAST;
    if (runMode == MODE_NONE) currentState = STATE_MODE_DISABLED;
}

// ==========================================
// ♾️ MAIN LOOP
// ==========================================
void loop() {
    if (currentState == STATE_MODE_DISABLED) {
        Motors_StopAll();
        return;
    }

    // Track heading continuously at the BMI160's configured 100 Hz ODR. This is
    // observation only outside standalone 90-degree turns.
    gyroSampleValid = BMI160Gyro_Update();

    if (serviceFastSelection()) return;
    if (isFastRunMode() && !fastRoute.healthy()) {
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
            // as forward progress, causing an early cell-boundary detection.
            distanceTraveledInCell += mmMoved;
            straightDistanceTraveled += mmMoved;

            // Apply the rear-wall axle offset once, then use the normal cell
            // pitch for every later intermediate cell without resetting
            // encoders, PWM or PID. Retain overshoot from this control sample.
            float cellDistanceMM = activeCellDistanceMM();
            while (isContinuousRun() && straightCellsRemaining > 1 &&
                   distanceTraveledInCell >= cellDistanceMM) {
                recordCellArrival();
                --straightCellsRemaining;
                distanceTraveledInCell -= cellDistanceMM;
                cellDistanceMM = activeCellDistanceMM();
            }

            bool frontToFRecent = tofData.lastValidFrontMs != 0 &&
                                  (currentMillis - tofData.lastValidFrontMs <= FRONT_TOF_STALE_TIMEOUT_MS);
            bool frontToFUsable = frontToFRecent && tofData.frontMM < TOF_TIMEOUT_MM;

            if (frontToFUsable && tofData.frontMM <= EMERGENCY_FRONT_STOP_DISTANCE_MM) {
                // An unexpected stop mid-segment cannot safely restart from a
                // cell center. Hold until reset rather than lose partial travel.
                if (isContinuousRun() && (straightCellsRemaining > 1 ||
                    distanceTraveledInCell < activeCellDistanceMM() * EMERGENCY_CELL_COUNT_RATIO)) {
                    resetMotorState();
                    currentState = STATE_ROUTE_ERROR;
                    return;
                }
                if (distanceTraveledInCell >=
                    activeCellDistanceMM() * EMERGENCY_CELL_COUNT_RATIO) {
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

            const float currentCellDistanceMM = activeCellDistanceMM();
            if (isNormalSearch() && distanceTraveledInCell >= currentCellDistanceMM) {
                if (!processNormalSearchCellBoundary(currentCellDistanceMM)) {
                    recordMotorControlExecutionTime(controlStartUs);
                    return;
                }
            } else if (!isNormalSearch() && straightCellsRemaining == 1 &&
                       distanceTraveledInCell >= activeCellCompletionDistanceMM()) {
                recordCellArrival();
                
                resetMotorState();

                // FIX: Check if we've reached the goal BEFORE doing anything else
                if (runFinishedAtCurrentCell()) {
                    currentState = STATE_REACHED_GOAL;
                } else {
                    currentState = STATE_READING_SENSORS;
                }
            }

            if (currentState == STATE_MOVING_FORWARD) {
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
                float profileEnd = profileDistance + activeCellDistanceMM() +
                    (straightCellsRemaining - 1) * CELL_SIZE_MM -
                    CELL_COMPLETION_TOLERANCE_MM - distanceTraveledInCell;
                // Front-wall slowdown works independently of encoder cell completion.
                float frontApproachScale = FrontApproachScale(tofData.frontMM,
                    EMERGENCY_FRONT_STOP_DISTANCE_MM, FRONT_SLOWDOWN_DISTANCE_MM);
                float desiredSpeedMMps = calculateForwardProfileSpeedMMps(profileDistance,
                    postTurnForwardMove ? POST_TURN_ALIGNMENT_DISTANCE_MM : 0.0f, profileEnd);
                float frontSpeedLimitMMps = minimumProfileSpeedMMps +
                    (targetSpeedMMps - minimumProfileSpeedMMps) * frontApproachScale;
                desiredSpeedMMps = min(desiredSpeedMMps, frontSpeedLimitMMps);
                bool smoothRollingBoundary = isNormalSearch() && normalSearchRolling &&
                                             frontApproachScale >= 1.0f;
                float feedForwardPwm;
                if (smoothRollingBoundary) {
                    float rollingSpeedRatio = (desiredSpeedMMps - minimumProfileSpeedMMps) /
                                              (targetSpeedMMps - minimumProfileSpeedMMps);
                    rollingSpeedRatio = constrain(rollingSpeedRatio, 0.0f, 1.0f);
                    feedForwardPwm = normalSearchBoundaryPwm +
                        (targetForwardPwm - normalSearchBoundaryPwm) * rollingSpeedRatio;
                } else {
                    feedForwardPwm = calculateForwardFeedForwardPwm(desiredSpeedMMps);
                }

                // PID is a direct trim in PWM units. Accumulating it here causes stick-slip oscillation.
                float speedPidTrimL = PID_Calculate(&leftPID, desiredSpeedMMps, speedLeftMMps);
                float speedPidTrimR = PID_Calculate(&rightPID, desiredSpeedMMps, speedRightMMps);
                speedPidTrimL = constrain(speedPidTrimL, -maxSpeedPidTrimPwm, maxSpeedPidTrimPwm);
                speedPidTrimR = constrain(speedPidTrimR, -maxSpeedPidTrimPwm, maxSpeedPidTrimPwm);

                // 5. Apply Encoder Straight-Line Correction
                float encoderCorrection = straightEncoderKp * (speedLeftMMps - speedRightMMps);
                
                float wallCorrection = 0.0f;
                float sideWallTargetMM = sideWallTargetDistanceMM();
                if (leftWall && rightWall) {
                    wallCorrection = WallPID_CalculateFromError((lateralLeft - lateralRight) / 2.0f);
                } else if (leftWall) {
                    wallCorrection = WallPID_CalculateFromError(lateralLeft - sideWallTargetMM);
                } else if (rightWall) {
                    wallCorrection = WallPID_CalculateFromError(sideWallTargetMM - lateralRight);
                } else {
                    WallPID_Reset();
                }

                // currentHeading and correctedGyroZ were cached by the scheduled
                // BMI160 update at the top of loop(); do not read the gyro here.
                float gyroCorrection = 0.0f;
                if (usesStraightGyroControl()) {
                    float headingError = desiredHeading - currentHeading;
                    gyroCorrection = headingKp * headingError - headingKd * correctedGyroZ;
                }

                // Positive BMI160 heading is a right turn, opposite the existing
                // positive wall/encoder steering correction, so subtract it here.
                float steeringCorrection = encoderCorrection + wallCorrection - gyroCorrection;
                float requestedPwmL = feedForwardPwm + speedPidTrimL - steeringCorrection;
                float requestedPwmR = feedForwardPwm + speedPidTrimR + steeringCorrection;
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
        bool frontToFRecovered = tofData.lastValidFrontMs != 0 &&
                                 (currentMillis - tofData.lastValidFrontMs <= FRONT_TOF_STALE_TIMEOUT_MS);
        if (frontToFRecovered) {
            currentState = STATE_READING_SENSORS;
        }
    }

    // Hold the mouse still after completing the center turnaround so the
    // homeward run does not begin abruptly. Gyro observation continues at the
    // top of loop(), while the drivetrain remains actively braked here.
    if (currentState == STATE_FAST_RETURN_PAUSE) {
        Motors_StopAll();
        if (currentMillis - fastReturnPauseStartMs < FAST_RETURN_PAUSE_MS) {
            printTimingDiagnostics(currentMillis);
            return;
        }
        preparePostTurnAlignment();
        currentState = STATE_READING_SENSORS;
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

        // Fast-run phase changes depend only on the consumed replay and current
        // cell, not on ToF data. Process the center transition before the sensor
        // freshness gate so a missing front sample cannot strand the mouse there.
        if (isFastRunMode() && runFinishedAtCurrentCell()) {
            resetMotorState();
            currentState = STATE_REACHED_GOAL;
            return;
        }

        bool frontToFReady = tofData.lastValidFrontMs != 0 &&
                             (currentMillis - tofData.lastValidFrontMs <= FRONT_TOF_STALE_TIMEOUT_MS);
        if (!frontToFReady && !fastReturnTurnPending) {
            printTimingDiagnostics(currentMillis);
            return;
        }
        // A transient failed read must not stall at a cell boundary. frontMM keeps
        // the last successful value, which is safe to reuse only inside the same
        // 200 ms freshness window. Turns clear the timestamp before rescanning.
        ToFSensorData navigationToF = tofData;
        navigationToF.frontValid = frontToFReady;
        updateFloodFillMap(navigationToF);
        
        // FIX: Check goal AFTER updating walls (in case we started on the goal)
        if (!isFastRunMode() && runFinishedAtCurrentCell()) {
            resetMotorState();
            currentState = STATE_REACHED_GOAL;
            return;
        }
        
        // Use the centralized FloodFill_GetNextCell instead of inline logic
        uint8_t nextX = robotX;
        uint8_t nextY = robotY;
        
        bool hasNextCell;
        if (isFastRunMode()) {
            hasNextCell = fastRoute.nextCell(robotX, robotY, nextX, nextY);
        } else if (runMode == MODE_EXPLORE_RETURN &&
                   runPhase == PHASE_RETURNING) {
            hasNextCell = ExploreReturn_GetNextCell(
                robotX, robotY, nextX, nextY);
        } else {
            hasNextCell = FloodFill_GetNextCell(
                robotX, robotY, nextX, nextY);
        }
        if (isFastRunMode() && !fastRoute.healthy()) hasNextCell = false;
        if (hasNextCell) {
            // Make navigation decision based on flood fill target
            makeNavigationDecision(nextX, nextY, navigationToF);
        } else {
            // No valid neighbor found — robot is stuck (shouldn't happen in a valid maze)
            // Stay in place and display error
            resetMotorState();
            currentState = STATE_ROUTE_ERROR;
        }
        
        stateChangeTime = millis();
    }

    // ==========================================
    // ↩️ STATE: TURNING RIGHT 90°
    // ==========================================
    if (currentState == STATE_TURNING_RIGHT) {
        // Execute 90-degree right turn
        // Left motor forward, right motor backward

        if (serviceGyroTurn(false, TURN_DISTANCE_MM)) {
            // Update heading: right turn = +1
            robotHeading = (robotHeading + 1) % 4;

            const bool completingFastReturnTurn =
                fastReturnRightTurnsRemaining > 0;

            if (pendingUturnRightTurns > 0) {
                pendingUturnRightTurns--;
            }

            if (completingFastReturnTurn) {
                fastReturnRightTurnsRemaining--;
            }

            gyroTurnActive = false;
            turnIs180Degrees = false;
            turnFinalCorrectionActive = false;
            resetMotorState();
            if (completingFastReturnTurn && fastReturnRightTurnsRemaining > 0) {
                delay(FAST_RUN_POST_TURN_SETTLE_MS);
                beginFastReturn90DegreeTurn();
            } else if (completingFastReturnTurn) {
                // Re-anchor the return leg to the measured heading after both
                // 90-degree segments, removing outbound gyro-reference drift.
                mazeHeadingReference =
                    currentHeading - mazeHeadingDegrees(robotHeading);
                fastReturnPauseStartMs = millis();
                currentState = STATE_FAST_RETURN_PAUSE;
            } else {
                preparePostTurnAlignment();
                // Backup disabled after the U-turn; stay stopped for a fresh scan.
                // beginPostUturnBackup();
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

        if (serviceGyroTurn(true, TURN_DISTANCE_MM)) {
            // Update heading: left turn = -1 (equivalent to +3 mod 4)
            robotHeading = (robotHeading + 3) % 4;
            
            gyroTurnActive = false;
            turnIs180Degrees = false;
            turnFinalCorrectionActive = false;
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
        if (serviceGyroTurn(turnLeft, UTURN_DISTANCE_MM)) {
            // Update heading only after the full rotation; no scan or reset at 90 degrees.
            robotHeading = (robotHeading + 2) % 4;
            gyroTurnActive = false;
            turnIs180Degrees = false;
            turnFinalCorrectionActive = false;
            resetMotorState();
            if (isFastRunMode() && runPhase == PHASE_RETURNING &&
                isGoalCell(robotX, robotY)) {
                fastReturnPauseStartMs = millis();
                currentState = STATE_FAST_RETURN_PAUSE;
            } else {
                preparePostTurnAlignment();
                // Backup disabled after the U-turn; stay stopped for a fresh scan.
                // beginPostUturnBackup();
                currentState = STATE_READING_SENSORS;
            }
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

    printTimingDiagnostics(currentMillis);

}
