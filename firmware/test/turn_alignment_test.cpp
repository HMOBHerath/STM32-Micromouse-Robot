// Compile with: g++ -std=c++11 -I test/host_stubs -I include test/turn_alignment_test.cpp
#include <cassert>
#include <cmath>
#include <cstring>
#include "../src/main.cpp"
#include "../src/explore_return.cpp"
#include "../src/fast_run.cpp"

uint8_t walls[MAZE_SIZE][MAZE_SIZE];
uint8_t distances[MAZE_SIZE][MAZE_SIZE];
static uint32_t testLED;
void digitalWrite(uint32_t pin, uint32_t value) { assert(pin == PC13); testLED = value; }
static int testDip1 = HIGH, testDip2 = HIGH;
static bool testPullup1, testPullup2;
void pinMode(uint32_t pin, uint32_t mode) {
    if (pin == PC13) { assert(mode == OUTPUT); return; }
    assert(mode == INPUT_PULLUP);
    if (pin == PB1) testPullup1 = true;
    else if (pin == PB15) testPullup2 = true;
    else assert(false);
}
int digitalRead(uint32_t pin) { return pin == PB1 ? testDip1 : testDip2; }

static uint32_t testNow;
static int32_t testLeftTicks, testRightTicks;
static int16_t testLeftPWM, testRightPWM;
static int testMotorStops, testWallCorrections;
static float testDesiredSpeed;
static int testWallScans;
static int testToFReads;
static bool testFrontTimeout;
static bool testExpectStoppedForToF;
static bool testForbidReverseAfterTurn;
uint32_t millis() { return testNow; }
uint32_t micros() { return testNow * 1000; }
void delay(uint32_t ms) { testNow += ms; }
int32_t Encoder_GetLeftTicks() { return testLeftTicks; }
int32_t Encoder_GetRightTicks() { return testRightTicks; }
void Encoders_Reset() { testLeftTicks = testRightTicks = 0; }
void Encoders_Init() {}
void Motors_Init() {}
void Motors_StopAll() { ++testMotorStops; testLeftPWM = testRightPWM = 0; }
void Motor_SetLeftSpeed(int16_t speed) {
    if (testForbidReverseAfterTurn) assert(speed >= 0);
    testLeftPWM = speed;
}
void Motor_SetRightSpeed(int16_t speed) {
    if (testForbidReverseAfterTurn) assert(speed >= 0);
    testRightPWM = speed;
}
void OLED_Init() {}
void OLED_PrintPosition(uint8_t, uint8_t, uint8_t, const char*, float, int32_t, int32_t) {}
void ToF_Init() {}
void ToF_ReadDistances(ToFSensorData &data) {
    if (testExpectStoppedForToF) {
        assert(testLeftPWM == 0 && testRightPWM == 0);
    }
    ++testToFReads;
    data = {1000, 60, 60, !testFrontTimeout, true, true, 0, 0, 0,
            testFrontTimeout ? data.lastValidFrontMs : testNow};
}
void PID_Init(PID_Controller*, float, float, float) {}
float PID_Calculate(PID_Controller*, float target, float) { testDesiredSpeed = target; return 0; }
void WallPID_Init(float, float) {}
void WallPID_Reset() {}
float WallPID_CalculateFromError(float) { ++testWallCorrections; return 0; }
void FloodFill_Init() {}
void FloodFill_UpdateWalls(uint8_t, uint8_t, uint8_t, bool, bool, bool) { ++testWallScans; }
void FloodFill_CalculateDistances() {}
bool FloodFill_IsGoalReached(uint8_t x, uint8_t y) { return isGoalCell(x, y); }
bool FloodFill_GetNextCell(uint8_t x, uint8_t y, uint8_t &nextX, uint8_t &nextY) {
    nextX = x; nextY = y;
    switch (robotHeading) {
        case DIR_NORTH: ++nextY; break;
        case DIR_EAST: ++nextX; break;
        case DIR_SOUTH: --nextY; break;
        case DIR_WEST: --nextX; break;
    }
    return true;
}

static void startTurn(bool right) {
    testNow = 1000;
    testToFReads = testWallScans = 0;
    testFrontTimeout = testExpectStoppedForToF = false;
    testForbidReverseAfterTurn = false;
    robotX = robotY = 5;
    robotHeading = DIR_NORTH;
    pendingUturnRightTurns = 0;
    postTurnAlignmentPending = postTurnForwardMove = discardNextToFRead = false;
    resetMotorState();
    currentState = right ? STATE_TURNING_RIGHT : STATE_TURNING_LEFT;
    turnStartLeftTicks = turnStartRightTicks = 0;
    lastControlTime = lastControlSampleTime = lastToFTime = testNow;
    goalOLEDDisplayed = false;
    tofData = {1000, 60, 60, true, true, true, 0, 0, 0, testNow};
}

static void checkStoppedFreshScan();

// Backup controller is commented out in the firmware. Preserve its tests for reference.
/*
static void finishBackupAndCheckFreshScan(bool leftFinishesFirst = true) {
    assert(currentState == STATE_BACKING_AFTER_UTURN);
    const int scansBeforeBackup = testWallScans;
    const int readsBeforeBackup = testToFReads;

    // Sensor waits must not delay encoder checks during the short reverse.
    loop();
    testNow += TOF_INTERVAL_MS;
    loop();
    assert(testToFReads == readsBeforeBackup && discardNextToFRead);
    assert(testLeftPWM < 0 && testRightPWM < 0);
    assert(testWallScans == scansBeforeBackup);

    const int32_t leftTarget = int32_t(std::ceil(POST_UTURN_BACKUP_MM / WHEEL_CIRC_MM * TICKS_PER_REV_LEFT));
    const int32_t rightTarget = int32_t(std::ceil(POST_UTURN_BACKUP_MM / WHEEL_CIRC_MM * TICKS_PER_REV_RIGHT));
    // An average would finish early here, leaving the slower wheel short.
    testLeftTicks = backupStartLeftTicks - (leftFinishesFirst ? leftTarget + 3 : leftTarget - 1);
    testRightTicks = backupStartRightTicks - (leftFinishesFirst ? rightTarget - 1 : rightTarget + 3);
    loop();
    assert(currentState == STATE_BACKING_AFTER_UTURN);
    assert((testLeftPWM == 0) == leftFinishesFirst);
    assert((testRightPWM == 0) != leftFinishesFirst);

    // A stopped wheel must not restart when its count bounces below the target.
    testLeftTicks = backupStartLeftTicks - (leftTarget - 1);
    testRightTicks = backupStartRightTicks - (rightTarget - 1);
    loop();
    assert(currentState == STATE_BACKING_AFTER_UTURN);
    assert((testLeftPWM == 0) == leftFinishesFirst);
    assert((testRightPWM == 0) != leftFinishesFirst);
    assert(testToFReads == readsBeforeBackup);

    testLeftTicks = backupStartLeftTicks - leftTarget;
    testRightTicks = backupStartRightTicks - rightTarget;
    loop();
    assert(testWallScans == scansBeforeBackup);
    checkStoppedFreshScan();
}
*/

static void checkStoppedFreshScan() {
    const int scansBeforeWait = testWallScans;
    assert(currentState == STATE_READING_SENSORS);
    assert(testLeftPWM == 0 && testRightPWM == 0);
    assert(!tofData.frontValid && !tofData.leftValid && !tofData.rightValid);
    assert(tofData.lastValidFrontMs == 0);
    assert(discardNextToFRead);

    // The first stopped read may be buffered from movement and must not navigate.
    testExpectStoppedForToF = true;
    int readsBeforeFlush = testToFReads;
    loop();
    assert(testToFReads == readsBeforeFlush + 1);
    assert(!discardNextToFRead && !tofData.frontValid);
    assert(currentState == STATE_READING_SENSORS);
    assert(testWallScans == scansBeforeWait);

    testNow += TOF_INTERVAL_MS - 1;
    loop();
    assert(testToFReads == readsBeforeFlush + 1);
    assert(testWallScans == scansBeforeWait);
    assert(testLeftPWM == 0 && testRightPWM == 0);

    // A timeout on the next scan must keep the robot stopped until recovery.
    testFrontTimeout = true;
    ++testNow;
    loop();
    assert(currentState == STATE_READING_SENSORS);
    assert(testWallScans == scansBeforeWait);
    assert(testLeftPWM == 0 && testRightPWM == 0);

    testFrontTimeout = false;
    testNow += TOF_INTERVAL_MS;
    loop();
    assert(testWallScans == scansBeforeWait + 1);
    assert(currentState == STATE_MOVING_FORWARD && postTurnForwardMove);
    testExpectStoppedForToF = false;
}

static void startStraightReturn() {
    startTurn(true);
    memset(walls, 0, sizeof(walls));
    runMode = MODE_SAME_PATH_RETURN;
    runPhase = PHASE_RETURN;
    outboundRoute.reset();
    for (int i = 0; i < 3; ++i) outboundRoute.recordMove(DIR_NORTH);
    outboundRoute.beginReturn();
    robotX = 0; robotY = 3; robotHeading = DIR_SOUTH;
    makeNavigationDecision(0, 2);
    assert(straightCellsRemaining == 3);
}

static void testContinuousReturn() {
    startStraightReturn();
    int stops = testMotorStops, corrections = testWallCorrections;
    // No braking or motor reset at the old 170 mm boundary.
    distanceTraveledInCell = straightDistanceTraveled = 179;
    testNow += CONTROL_INTERVAL_MS;
    loop();
    assert(robotY == 3 && testMotorStops == stops && testDesiredSpeed == targetSpeedMMps);
    assert(testWallCorrections > corrections);
    distanceTraveledInCell = straightDistanceTraveled = 183;
    testNow += CONTROL_INTERVAL_MS;
    loop();
    assert(robotY == 2 && straightCellsRemaining == 2 && distanceTraveledInCell == 3);
    assert(testMotorStops == stops && testDesiredSpeed == targetSpeedMMps);
    distanceTraveledInCell = 181; straightDistanceTraveled = 361;
    testNow += CONTROL_INTERVAL_MS;
    loop();
    assert(robotY == 1 && straightCellsRemaining == 1 && distanceTraveledInCell == 1);
    assert(testMotorStops == stops && testDesiredSpeed == targetSpeedMMps);
    distanceTraveledInCell = CELL_COMPLETION_DISTANCE_MM - 1;
    straightDistanceTraveled = 2 * CELL_SIZE_MM + distanceTraveledInCell;
    testNow += CONTROL_INTERVAL_MS;
    loop();
    assert(testDesiredSpeed < targetSpeedMMps && testMotorStops == stops);
    distanceTraveledInCell = CELL_COMPLETION_DISTANCE_MM;
    straightDistanceTraveled = 2 * CELL_SIZE_MM + distanceTraveledInCell;
    testNow += CONTROL_INTERVAL_MS;
    loop();
    assert(robotY == 0 && outboundRoute.finished() && runPhase == PHASE_FINISHED);
    assert(currentState == STATE_REACHED_GOAL && testLeftPWM == 0 && testRightPWM == 0);

    // A turn ends the segment even when the route continues afterward.
    startStraightReturn();
    outboundRoute.reset();
    outboundRoute.recordMove(DIR_NORTH);
    outboundRoute.recordMove(DIR_EAST);
    outboundRoute.recordMove(DIR_EAST);
    outboundRoute.beginReturn();
    robotX = 2; robotY = 1; robotHeading = DIR_WEST;
    makeNavigationDecision(1, 1);
    assert(straightCellsRemaining == 2);
    distanceTraveledInCell = straightDistanceTraveled = CELL_SIZE_MM + CELL_COMPLETION_DISTANCE_MM;
    testNow += CONTROL_INTERVAL_MS;
    loop();
    assert(robotX == 0 && robotY == 1 && !outboundRoute.finished());
    assert(currentState == STATE_TURNING_LEFT);

    // Interrupted segments remain stopped; no restart from a false cell center.
    for (bool stale : {false, true}) {
        startStraightReturn();
        distanceTraveledInCell = straightDistanceTraveled = 50;
        if (stale) tofData.lastValidFrontMs = testNow - FRONT_TOF_STALE_TIMEOUT_MS - 1;
        else tofData.frontMM = EMERGENCY_FRONT_STOP_DISTANCE_MM;
        testNow += CONTROL_INTERVAL_MS;
        loop();
        assert(currentState == STATE_ROUTE_ERROR && robotY == 3);
        assert(testLeftPWM == 0 && testRightPWM == 0);
        testNow += TOF_INTERVAL_MS;
        loop();
        assert(currentState == STATE_ROUTE_ERROR && testLeftPWM == 0 && testRightPWM == 0);
    }
    runMode = MODE_NORMAL;
    runPhase = PHASE_OUTBOUND;
}

static void testFastModeSelection() {
    for (bool atHome : {false, true}) {
        startTurn(true);
        memset(walls, 0, sizeof(walls));
        ExploreReturn_Init();
        for (uint8_t y = 0; y < GOAL_MIN_COORD; ++y) ExploreReturn_RecordMove(0, y, DIR_NORTH);
        for (uint8_t x = 0; x < GOAL_MIN_COORD; ++x) ExploreReturn_RecordMove(x, GOAL_MIN_COORD, DIR_EAST);
        uint8_t savedOpen[MAZE_SIZE][MAZE_SIZE];
        memcpy(savedOpen, knownOpenPassages, sizeof(savedOpen));
        runMode = atHome ? MODE_SAME_PATH_RETURN : MODE_NORMAL;
        runPhase = atHome ? PHASE_FINISHED : PHASE_OUTBOUND;
        robotX = robotY = atHome ? 0 : GOAL_MIN_COORD;
        robotHeading = DIR_SOUTH;
        currentState = STATE_REACHED_GOAL;
        testRunCompleted = true;
        fastSelectionArmed = false;
        testDip1 = LOW; testDip2 = LOW;
        serviceFastSelection();
        testNow += FAST_SELECTION_DEBOUNCE_MS;
        serviceFastSelection();
        assert(fastSelectionArmed);
        testDip1 = HIGH; // OFF/ON
        serviceFastSelection();
        testNow += FAST_SELECTION_DEBOUNCE_MS - 1;
        serviceFastSelection();
        assert(currentState == STATE_REACHED_GOAL);
        ++testNow;
        assert(serviceFastSelection() && currentState == STATE_FAST_READY);
        assert(testLeftPWM == 0 && testRightPWM == 0);
        // Moving away from OFF/ON cancels the countdown; no map is cleared.
        testDip1 = LOW;
        assert(serviceFastSelection() && currentState == STATE_REACHED_GOAL);
        serviceFastSelection();
        testNow += FAST_SELECTION_DEBOUNCE_MS;
        serviceFastSelection();
        testDip1 = HIGH;
        serviceFastSelection();
        testNow += FAST_SELECTION_DEBOUNCE_MS;
        assert(serviceFastSelection() && currentState == STATE_FAST_READY);
        testNow += FAST_START_DELAY_MS - 1;
        assert(serviceFastSelection());
        ++testNow;
        assert(!serviceFastSelection());
        assert(runMode == MODE_FAST_RUN && currentState == STATE_READING_SENSORS);
        assert(robotX == 0 && robotY == 0 && robotHeading == (atHome ? DIR_SOUTH : DIR_NORTH));
        assert(!tofData.frontValid && discardNextToFRead);
        assert(memcmp(savedOpen, knownOpenPassages, sizeof(savedOpen)) == 0);
        uint8_t nx, ny;
        assert(fastRoute.nextCell(0, 0, nx, ny) && nx == 0 && ny == 1);
        // A selection made during movement cannot alter the running mode.
        testDip1 = testDip2 = HIGH;
        currentState = STATE_MOVING_FORWARD;
        assert(!serviceFastSelection() && runMode == MODE_FAST_RUN);
    }

    // Cold-start OFF/ON must not launch with an empty maze.
    testDip1 = HIGH; testDip2 = LOW;
    setup();
    assert(currentState == STATE_WAIT_FAST && !testRunCompleted);
    testNow += FAST_START_DELAY_MS;
    serviceFastSelection();
    assert(currentState == STATE_WAIT_FAST && testLeftPWM == 0 && testRightPWM == 0);

    // Complete a continuous fast segment into the center, then stay there.
    startTurn(true);
    memset(walls, 0, sizeof(walls));
    runMode = MODE_FAST_RUN; runPhase = PHASE_OUTBOUND;
    fastRoute.reset();
    fastRoute.recordMove(DIR_SOUTH);
    fastRoute.recordMove(DIR_SOUTH);
    fastRoute.beginReturn();
    robotX = GOAL_MIN_COORD; robotY = GOAL_MIN_COORD - 2; robotHeading = DIR_NORTH;
    makeNavigationDecision(robotX, robotY + 1);
    assert(straightCellsRemaining == 2);
    distanceTraveledInCell = straightDistanceTraveled = CELL_SIZE_MM + CELL_COMPLETION_DISTANCE_MM;
    testNow += CONTROL_INTERVAL_MS;
    loop();
    assert(isGoalCell(robotX, robotY) && fastRoute.finished());
    assert(runPhase == PHASE_FINISHED && currentState == STATE_REACHED_GOAL);
    assert(testLeftPWM == 0 && testRightPWM == 0);
    assert(strcmp(getStateLabel(), "GOAL") == 0);
    fastSelectionArmed = false;
    testNow += FAST_START_DELAY_MS;
    serviceFastSelection();
    assert(currentState == STATE_REACHED_GOAL);
    runMode = MODE_NORMAL; runPhase = PHASE_OUTBOUND;
    testDip1 = testDip2 = HIGH;
}

int main() {
    testFastModeSelection();
    testContinuousReturn();
    for (int mode = 0; mode < 4; ++mode) {
        testDip1 = (mode & 1) ? LOW : HIGH;
        testDip2 = (mode & 2) ? LOW : HIGH;
        setup();
        assert(testPullup1 && testPullup2);
        assert(int(runMode) == mode);
        assert(currentState == (mode == 2 ? STATE_WAIT_FAST : STATE_READING_SENSORS));
        assert(testLeftPWM == 0 && testRightPWM == 0);
    }
    runMode = MODE_NORMAL;
    robotX = robotY = GOAL_MIN_COORD;
    assert(runFinishedAtCurrentCell());
    runMode = MODE_EXPLORE_RETURN;
    runPhase = PHASE_OUTBOUND;
    ExploreReturn_RecordMove(0, 0, DIR_NORTH);
    assert(!runFinishedAtCurrentCell());
    assert(runPhase == PHASE_RETURN);
    assert(exploredPassages[0][0] & WALL_NORTH);
    assert(!runFinishedAtCurrentCell()); // Repeated center checks cannot stop the return.
    robotX = robotY = 0;
    assert(runFinishedAtCurrentCell() && runPhase == PHASE_FINISHED);
    currentState = STATE_REACHED_GOAL;
    assert(strcmp(getStateLabel(), "HOME") == 0);
    // Both odometry completion and emergency-front arrival must transition at
    // center without invoking the old unconditional goal stop in return mode.
    for (bool emergency : {false, true}) {
        for (RunMode mode : {MODE_NORMAL, MODE_EXPLORE_RETURN, MODE_SAME_PATH_RETURN}) {
            startTurn(true);
            runMode = mode;
            runPhase = PHASE_OUTBOUND;
            ExploreReturn_Init();
            outboundRoute.reset();
            robotX = GOAL_MIN_COORD;
            robotY = GOAL_MIN_COORD - 1;
            currentState = STATE_MOVING_FORWARD;
            distanceTraveledInCell = CELL_COMPLETION_DISTANCE_MM;
            if (emergency) tofData.frontMM = EMERGENCY_FRONT_STOP_DISTANCE_MM;
            testNow += CONTROL_INTERVAL_MS;
            loop();
            assert(robotY == GOAL_MIN_COORD);
            assert((currentState == STATE_REACHED_GOAL) == (mode == MODE_NORMAL));
            assert(runPhase == (mode == MODE_NORMAL ? PHASE_OUTBOUND : PHASE_RETURN));
        }
        for (RunMode mode : {MODE_EXPLORE_RETURN, MODE_SAME_PATH_RETURN}) {
        startTurn(true);
        runMode = mode;
        runPhase = PHASE_RETURN;
        outboundRoute.reset();
        outboundRoute.recordMove(DIR_NORTH);
        outboundRoute.beginReturn();
        robotX = 0; robotY = 1; robotHeading = DIR_SOUTH;
        currentState = STATE_MOVING_FORWARD;
        distanceTraveledInCell = CELL_COMPLETION_DISTANCE_MM;
        if (emergency) tofData.frontMM = EMERGENCY_FRONT_STOP_DISTANCE_MM;
        testNow += CONTROL_INTERVAL_MS;
        loop();
        assert(robotX == 0 && robotY == 0 && currentState == STATE_REACHED_GOAL);
        assert(runPhase == PHASE_FINISHED && testLeftPWM == 0 && testRightPWM == 0);
        }
    }
    runMode = MODE_NORMAL;
    runPhase = PHASE_OUTBOUND;
    const int32_t leftTarget = int32_t(std::ceil(TURN_DISTANCE_MM / WHEEL_CIRC_MM * TICKS_PER_REV_LEFT));
    const int32_t rightTarget = int32_t(std::ceil(TURN_DISTANCE_MM / WHEEL_CIRC_MM * TICKS_PER_REV_RIGHT));
    for (bool right : {false, true}) {
        startTurn(right);
        // One wheel is done; the other is still short of its calibrated target.
        testLeftTicks = right ? leftTarget : -leftTarget;
        testRightTicks = right ? -(rightTarget - 1) : rightTarget - 1;
        loop();
        assert(testLeftPWM == 0 && testRightPWM != 0);
        assert(robotHeading == DIR_NORTH);
        assert(currentState == (right ? STATE_TURNING_RIGHT : STATE_TURNING_LEFT));

        testRightTicks = right ? -rightTarget : rightTarget;
        loop();
        assert(robotHeading == (right ? DIR_EAST : DIR_WEST));
        assert(currentState == STATE_READING_SENSORS);
        assert(testLeftPWM == 0 && testRightPWM == 0);
        assert(testNow == 1000 + POST_TURN_SETTLE_MS);

        // Cached and first post-turn readings cannot update walls or start a move.
        loop();
        assert(testToFReads == 1 && testWallScans == 0);
        assert(currentState == STATE_READING_SENSORS && !tofData.frontValid);
        testNow += TOF_INTERVAL_MS;
        loop();
        assert(testToFReads == 2 && testWallScans == 1);
        assert(currentState == STATE_MOVING_FORWARD && postTurnForwardMove);
        assert(std::strcmp(getStateLabel(), "ALIGN") == 0);
        assert(calculateForwardProfileSpeedMMps(29, POST_TURN_ALIGNMENT_DISTANCE_MM) == minimumProfileSpeedMMps);
        assert(calculateForwardProfileSpeedMMps(30, POST_TURN_ALIGNMENT_DISTANCE_MM) == minimumProfileSpeedMMps);
        float rampSpeed = calculateForwardProfileSpeedMMps(45, POST_TURN_ALIGNMENT_DISTANCE_MM);
        assert(rampSpeed > minimumProfileSpeedMMps && rampSpeed < targetSpeedMMps);
        float endSpeed = calculateForwardProfileSpeedMMps(CELL_COMPLETION_DISTANCE_MM - 1,
                                                        POST_TURN_ALIGNMENT_DISTANCE_MM);
        assert(endSpeed < rampSpeed); // Cell-end braking is not shifted by 30 mm.

        // The next straight cell returns to the normal acceleration profile.
        uint8_t nextX, nextY;
        FloodFill_GetNextCell(robotX, robotY, nextX, nextY);
        makeNavigationDecision(nextX, nextY);
        assert(!postTurnForwardMove);
    }

    // Dead ends choose the greater clearance, then rotate once through 180 degrees.
    const int32_t leftUTurnTarget = int32_t(std::ceil(UTURN_DISTANCE_MM / WHEEL_CIRC_MM * TICKS_PER_REV_LEFT));
    const int32_t rightUTurnTarget = int32_t(std::ceil(UTURN_DISTANCE_MM / WHEEL_CIRC_MM * TICKS_PER_REV_RIGHT));
    for (uint8_t heading = 0; heading < 4; ++heading) {
        for (int clearanceCase = 0; clearanceCase < 3; ++clearanceCase) {
            startTurn(true);
            currentState = STATE_READING_SENSORS;
            robotHeading = heading;
            tofData.frontMM = 60;
            tofData.leftMM = clearanceCase == 0 ? 80 : 60;
            tofData.rightMM = clearanceCase == 1 ? 80 : 60;
            bool turnLeft = clearanceCase == 0; // Equal clearances default to right.
            uint8_t nextX = robotX, nextY = robotY;
            switch (heading) {
                case DIR_NORTH: --nextY; break;
                case DIR_EAST: --nextX; break;
                case DIR_SOUTH: ++nextY; break;
                case DIR_WEST: ++nextX; break;
            }
            makeNavigationDecision(nextX, nextY);
            RobotState turnState = turnLeft ? STATE_UTURN_LEFT : STATE_UTURN_RIGHT;
            assert(currentState == turnState && pendingUturnRightTurns == 0);

            // Crossing 90 degrees must not pause, change heading, or remap the maze.
            testLeftTicks = turnLeft ? -leftTarget : leftTarget;
            testRightTicks = turnLeft ? rightTarget : -rightTarget;
            loop();
            assert(currentState == turnState && robotHeading == heading);
            assert(testWallScans == 0 && testLeftPWM != 0 && testRightPWM != 0);
            assert((testLeftPWM < 0) == turnLeft);
            assert((testRightPWM > 0) == turnLeft);

            testLeftTicks = turnLeft ? -leftUTurnTarget : leftUTurnTarget;
            testRightTicks = turnLeft ? rightUTurnTarget - 1 : -(rightUTurnTarget - 1);
            loop();
            assert(currentState == turnState && robotHeading == heading);
            assert(testLeftPWM == 0 && testRightPWM != 0);

            testRightTicks = turnLeft ? rightUTurnTarget : -rightUTurnTarget;
            testForbidReverseAfterTurn = true;
            loop();
            assert(robotHeading == (heading + 2) % 4);
            assert(currentState == STATE_READING_SENSORS);
            assert(postTurnAlignmentPending && discardNextToFRead);
            assert(robotX == 5 && robotY == 5);
            checkStoppedFreshScan();
        }
    }

    // Both U-turn paths must stay stopped and scan directly while backup is disabled.
    startTurn(true);
    pendingUturnRightTurns = 1;
    testLeftTicks = leftTarget;
    testRightTicks = -rightTarget;
    testForbidReverseAfterTurn = true;
    loop();
    assert(currentState == STATE_READING_SENSORS && pendingUturnRightTurns == 0);
    checkStoppedFreshScan();

    // Backup-only tests disabled with the complete backup controller.
    /*
    for (bool leftFinishesFirst : {false, true}) {
        startTurn(true);
        preparePostTurnAlignment();
        beginPostUturnBackup();
        finishBackupAndCheckFreshScan(leftFinishesFirst);
    }

    // Moving forward cannot satisfy a reverse target, even from nonzero counters.
    startTurn(true);
    testLeftTicks = 100;
    testRightTicks = 200;
    beginPostUturnBackup();
    testLeftTicks += 30;
    testRightTicks += 30;
    loop();
    assert(currentState == STATE_BACKING_AFTER_UTURN);
    assert(!backupLeftDone && !backupRightDone);
    assert(testLeftPWM < 0 && testRightPWM < 0);

    // A missing encoder or stalled wheel ends in a latched stop, including timer wrap.
    for (int stalledWheel = 0; stalledWheel < 3; ++stalledWheel) {
        startTurn(true);
        testNow = UINT32_MAX - 499;
        beginPostUturnBackup();
        const int32_t leftBackupTarget = int32_t(std::ceil(POST_UTURN_BACKUP_MM / WHEEL_CIRC_MM * TICKS_PER_REV_LEFT));
        const int32_t rightBackupTarget = int32_t(std::ceil(POST_UTURN_BACKUP_MM / WHEEL_CIRC_MM * TICKS_PER_REV_RIGHT));
        if (stalledWheel == 0) testRightTicks = -rightBackupTarget;
        if (stalledWheel == 1) testLeftTicks = -leftBackupTarget;
        loop();
        testNow += POST_UTURN_BACKUP_TIMEOUT_MS - 1;
        loop();
        assert(currentState == STATE_BACKING_AFTER_UTURN);
        assert(testToFReads == 0 && testWallScans == 0);
        ++testNow;
        loop();
        assert(currentState == STATE_BACKUP_TIMEOUT_STOP);
        assert(testLeftPWM == 0 && testRightPWM == 0);
        testNow += TOF_INTERVAL_MS;
        loop();
        assert(currentState == STATE_BACKUP_TIMEOUT_STOP && testWallScans == 0);
        assert(testLeftPWM == 0 && testRightPWM == 0);
    }

    */

    // Missing walls or invalid readings must retain the existing non-dead-end maneuver.
    for (int missing = 0; missing < 6; ++missing) {
        startTurn(true);
        currentState = STATE_READING_SENSORS;
        tofData.frontMM = 60;
        tofData.leftMM = 80;
        tofData.rightMM = 60;
        if (missing == 0) tofData.frontMM = WALL_DETECT_THRESHOLD;
        if (missing == 1) tofData.leftMM = SIDE_WALL_DETECT_THRESHOLD_MM;
        if (missing == 2) tofData.rightMM = SIDE_WALL_DETECT_THRESHOLD_MM;
        if (missing == 3) tofData.frontValid = false;
        if (missing == 4) tofData.leftValid = false;
        if (missing == 5) tofData.rightValid = false;
        makeNavigationDecision(robotX, robotY - 1);
        assert(currentState == STATE_TURNING_RIGHT && pendingUturnRightTurns == 2);
    }
}
