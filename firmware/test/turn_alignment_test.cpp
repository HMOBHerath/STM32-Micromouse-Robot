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
static bool testGyroReadValid = true;
static int testGyroUpdates;
float gyroBiasZ = 0.0f;
float correctedGyroZ = 0.0f;
float currentHeading = 0.0f;
bool BMI160Gyro_Init() {
    gyroBiasZ = correctedGyroZ = currentHeading = 0.0f;
    return true;
}
bool BMI160Gyro_Update() {
    ++testGyroUpdates;
    return testGyroReadValid;
}
static int32_t testLeftTicks, testRightTicks;
static int16_t testLeftPWM, testRightPWM;
static int testMotorStops, testWallCorrections;
static float testWallError;
static float testDesiredSpeed;
static int testWallScans;
static int testToFReads;
static int testPIDInits;
static uint8_t testNextHeadingOffset;
static bool testFrontTimeout;
static bool testExpectStoppedForToF;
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
    testLeftPWM = speed;
}
void Motor_SetRightSpeed(int16_t speed) {
    testRightPWM = speed;
}
void OLED_Init() {}
void OLED_PrintFrontStatus(uint8_t, uint8_t, const char*, uint16_t, bool, bool) {
    assert(testLeftPWM == 0 && testRightPWM == 0);
}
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
void PID_Init(PID_Controller*, float, float, float) { ++testPIDInits; }
float PID_Calculate(PID_Controller*, float target, float) { testDesiredSpeed = target; return 0; }
void WallPID_Init(float, float) {}
void WallPID_Reset() {}
float WallPID_CalculateFromError(float error) {
    ++testWallCorrections;
    testWallError = error;
    return 0;
}
void FloodFill_Init() {}
void FloodFill_UpdateWalls(uint8_t, uint8_t, uint8_t, bool, bool, bool) { ++testWallScans; }
void FloodFill_CalculateDistances() {}
bool FloodFill_IsGoalReached(uint8_t x, uint8_t y) { return isGoalCell(x, y); }
bool FloodFill_GetNextCell(uint8_t x, uint8_t y, uint8_t &nextX, uint8_t &nextY) {
    nextX = x; nextY = y;
    switch ((robotHeading + testNextHeadingOffset) % 4) {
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
    testGyroUpdates = 0;
    testGyroReadValid = true;
    correctedGyroZ = currentHeading = 0.0f;
    testFrontTimeout = testExpectStoppedForToF = false;
    testNextHeadingOffset = 0;
    robotX = robotY = 5;
    robotHeading = DIR_NORTH;
    pendingUturnRightTurns = 0;
    postTurnAlignmentPending = postTurnForwardMove = discardNextToFRead = false;
    startingCellOffsetPending = false;
    resetMotorState();
    turnStartLeftTicks = turnStartRightTicks = 0;
    mazeHeadingReference = 0.0f;
    turnStartHeading = 0.0f;
    turnTargetHeading = right ? MAZE_HEADING_EAST_DEG : MAZE_HEADING_WEST_DEG;
    gyroTurnActive = true;
    turnIs180Degrees = false;
    turnFinalCorrectionActive = false;
    gyroSampleValid = true;
    currentState = right ? STATE_TURNING_RIGHT : STATE_TURNING_LEFT;
    lastControlTime = lastControlSampleTime = lastToFTime = testNow;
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

static void testFastModeSelection() {
    for (RunMode fastMode : {MODE_FAST_RUN_52}) {
        for (bool atHome : {false, true}) {
            startTurn(true);
            memset(walls, 0, sizeof(walls));
            ExploreReturn_Init();
            for (uint8_t y = 0; y < GOAL_MIN_COORD; ++y) ExploreReturn_RecordMove(0, y, DIR_NORTH);
            for (uint8_t x = 0; x < GOAL_MIN_COORD; ++x) ExploreReturn_RecordMove(x, GOAL_MIN_COORD, DIR_EAST);
            uint8_t savedOpen[MAZE_SIZE][MAZE_SIZE];
            memcpy(savedOpen, knownOpenPassages, sizeof(savedOpen));
            runMode = MODE_NORMAL;
            runPhase = PHASE_FINISHED;
            robotX = robotY = atHome ? 0 : GOAL_MIN_COORD;
            robotHeading = DIR_SOUTH;
            currentState = STATE_REACHED_GOAL;
            testRunCompleted = true;
            fastSelectionArmed = false;
            testDip1 = LOW; testDip2 = LOW; // Arm from the unused ON/ON position.
            serviceFastSelection();
            testNow += FAST_SELECTION_DEBOUNCE_MS;
            serviceFastSelection();
            assert(fastSelectionArmed);
            testDip1 = (fastMode & 1) ? LOW : HIGH;
            testDip2 = (fastMode & 2) ? LOW : HIGH;
            serviceFastSelection();
            testNow += FAST_SELECTION_DEBOUNCE_MS - 1;
            serviceFastSelection();
            assert(currentState == STATE_REACHED_GOAL);
            ++testNow;
            assert(serviceFastSelection() && currentState == STATE_FAST_READY);
            assert(pendingFastMode == fastMode);
            assert(testLeftPWM == 0 && testRightPWM == 0);
            // Moving away from the selected fast mode cancels the countdown.
            testDip1 = testDip2 = LOW;
            assert(serviceFastSelection() && currentState == STATE_REACHED_GOAL);
            serviceFastSelection();
            testNow += FAST_SELECTION_DEBOUNCE_MS;
            serviceFastSelection();
            testDip1 = (fastMode & 1) ? LOW : HIGH;
            testDip2 = (fastMode & 2) ? LOW : HIGH;
            serviceFastSelection();
            testNow += FAST_SELECTION_DEBOUNCE_MS;
            assert(serviceFastSelection() && currentState == STATE_FAST_READY);
            testNow += FAST_START_DELAY_MS - 1;
            assert(serviceFastSelection());
            currentHeading = atHome ? -135.0f : 222.0f;
            const float fastStartPhysicalHeading = currentHeading;
            const int gyroUpdatesBeforeFastStart = testGyroUpdates;
            ++testNow;
            assert(!serviceFastSelection());
            assert(runMode == fastMode && currentState == STATE_READING_SENSORS);
            assert(robotX == 0 && robotY == 0 && robotHeading == DIR_NORTH);
            assert(testGyroUpdates == gyroUpdatesBeforeFastStart + 1);
            assert(currentHeading == fastStartPhysicalHeading);
            assert(mazeHeadingReference == fastStartPhysicalHeading);
            assert(startingCellOffsetPending);
            assert(!tofData.frontValid && discardNextToFRead);
            assert(memcmp(savedOpen, knownOpenPassages, sizeof(savedOpen)) == 0);
            uint8_t nx, ny;
            assert(fastRoute.nextCell(0, 0, nx, ny) && nx == 0 && ny == 1);
            // A selection made during movement cannot alter the running mode.
            testDip1 = testDip2 = HIGH;
            currentState = STATE_MOVING_FORWARD;
            assert(!serviceFastSelection() && runMode == fastMode);
        }
    }

    // A failed fast run must see a stable non-fast selection before the same
    // fast mode can be selected again. The restart reset still happens only
    // after the existing three-second countdown.
    for (RunMode fastMode : {MODE_FAST_RUN_52}) {
        startTurn(true);
        memset(walls, 0, sizeof(walls));
        ExploreReturn_Init();
        for (uint8_t y = 0; y < GOAL_MIN_COORD; ++y) ExploreReturn_RecordMove(0, y, DIR_NORTH);
        for (uint8_t x = 0; x < GOAL_MIN_COORD; ++x) ExploreReturn_RecordMove(x, GOAL_MIN_COORD, DIR_EAST);
        memset(exploredPassages, 0, sizeof(exploredPassages));
        uint8_t savedWalls[MAZE_SIZE][MAZE_SIZE];
        uint8_t savedExplored[MAZE_SIZE][MAZE_SIZE];
        uint8_t savedOpen[MAZE_SIZE][MAZE_SIZE];
        memcpy(savedWalls, walls, sizeof(savedWalls));
        memcpy(savedExplored, exploredPassages, sizeof(savedExplored));
        memcpy(savedOpen, knownOpenPassages, sizeof(savedOpen));
        runMode = fastMode;
        runPhase = PHASE_OUTBOUND;
        currentState = STATE_ROUTE_ERROR;
        testRunCompleted = true;
        fastRoute.reset();
        fastRoute.recordMove(255);
        assert(!fastRoute.healthy());
        robotX = 3;
        robotY = 4;
        robotHeading = DIR_WEST;
        startingCellOffsetPending = false;
        fastSelectionArmed = false;
        testDip1 = (fastMode & 1) ? LOW : HIGH;
        testDip2 = (fastMode & 2) ? LOW : HIGH;
        stoppedDipCandidate = fastMode;
        stoppedDipSince = testNow - FAST_SELECTION_DEBOUNCE_MS;

        assert(!serviceFastSelection());
        assert(currentState == STATE_ROUTE_ERROR);

        testDip1 = testDip2 = LOW; // Switch away to the unused ON/ON position.
        assert(!serviceFastSelection());
        assert(fastSelectionArmed && currentState == STATE_ROUTE_ERROR);
        testNow += FAST_SELECTION_DEBOUNCE_MS;
        assert(!serviceFastSelection());
        assert(fastSelectionArmed && currentState == STATE_ROUTE_ERROR);

        testDip1 = (fastMode & 1) ? LOW : HIGH;
        testDip2 = (fastMode & 2) ? LOW : HIGH;
        assert(!serviceFastSelection());
        testNow += FAST_SELECTION_DEBOUNCE_MS;
        assert(serviceFastSelection() && currentState == STATE_FAST_READY);
        assert(robotX == 0 && robotY == 0 && robotHeading == DIR_NORTH);
        assert(startingCellOffsetPending);

        testNow += FAST_START_DELAY_MS - 1;
        assert(serviceFastSelection() && currentState == STATE_FAST_READY);
        currentHeading = 73.0f;
        const float retryPhysicalHeading = currentHeading;
        const int gyroUpdatesBeforeRetry = testGyroUpdates;
        ++testNow;
        assert(!serviceFastSelection());
        assert(runMode == fastMode && currentState == STATE_READING_SENSORS);
        assert(robotX == 0 && robotY == 0 && robotHeading == DIR_NORTH);
        assert(startingCellOffsetPending);
        assert(testGyroUpdates == gyroUpdatesBeforeRetry + 1);
        assert(currentHeading == retryPhysicalHeading);
        assert(mazeHeadingReference == retryPhysicalHeading);
        assert(fastRoute.healthy());
        const int wallScansBeforeFastScan = testWallScans;
        const ToFSensorData fastScan = {10, 10, 10, true, true, true, 0, 0, 0, testNow};
        updateFloodFillMap(fastScan);
        assert(testWallScans == wallScansBeforeFastScan);
        assert(memcmp(savedWalls, walls, sizeof(savedWalls)) == 0);
        assert(memcmp(savedExplored, exploredPassages, sizeof(savedExplored)) == 0);
        assert(memcmp(savedOpen, knownOpenPassages, sizeof(savedOpen)) == 0);
        uint8_t nx, ny;
        assert(fastRoute.nextCell(0, 0, nx, ny) && nx == 0 && ny == 1);
        recordCellArrival();
        assert(robotX == 0 && robotY == 1);
        assert(memcmp(savedWalls, walls, sizeof(savedWalls)) == 0);
        assert(memcmp(savedExplored, exploredPassages, sizeof(savedExplored)) == 0);
        assert(memcmp(savedOpen, knownOpenPassages, sizeof(savedOpen)) == 0);
    }

    // A fast run stuck in SCAN can be deliberately aborted with a non-fast
    // selection, then replanned from the preserved map like ROUTE ERR.
    for (RunMode fastMode : {MODE_FAST_RUN_52}) {
        startTurn(true);
        memset(walls, 0, sizeof(walls));
        ExploreReturn_Init();
        for (uint8_t y = 0; y < GOAL_MIN_COORD; ++y)
            ExploreReturn_RecordMove(0, y, DIR_NORTH);
        for (uint8_t x = 0; x < GOAL_MIN_COORD; ++x)
            ExploreReturn_RecordMove(x, GOAL_MIN_COORD, DIR_EAST);

        runMode = fastMode;
        runPhase = PHASE_OUTBOUND;
        currentState = STATE_READING_SENSORS;
        testRunCompleted = true;
        robotX = 3;
        robotY = 4;
        robotHeading = DIR_WEST;
        startingCellOffsetPending = false;
        fastSelectionArmed = false;
        assert(FastRun_Plan(fastRoute));
        testDip1 = (fastMode & 1) ? LOW : HIGH;
        testDip2 = (fastMode & 2) ? LOW : HIGH;
        stoppedDipCandidate = fastMode;
        stoppedDipSince = testNow - FAST_SELECTION_DEBOUNCE_MS;

        assert(!serviceFastSelection());
        assert(currentState == STATE_READING_SENSORS);

        testDip1 = testDip2 = LOW; // Abort SCAN through unused ON/ON.
        assert(serviceFastSelection());
        assert(fastSelectionArmed && currentState == STATE_ROUTE_ERROR);
        assert(testLeftPWM == 0 && testRightPWM == 0);

        testDip1 = (fastMode & 1) ? LOW : HIGH;
        testDip2 = (fastMode & 2) ? LOW : HIGH;
        assert(!serviceFastSelection());
        testNow += FAST_SELECTION_DEBOUNCE_MS;
        assert(serviceFastSelection() && currentState == STATE_FAST_READY);
        assert(robotX == 0 && robotY == 0 && robotHeading == DIR_NORTH);
        assert(fastRoute.healthy());
    }

    // Normal-search SCAN is not interruptible through the fast retry path.
    startTurn(true);
    runMode = MODE_NORMAL;
    currentState = STATE_READING_SENSORS;
    testDip1 = testDip2 = LOW;
    assert(!serviceFastSelection());
    assert(currentState == STATE_READING_SENSORS);

    // Fast mode cannot cold-start with an empty map.
    for (RunMode fastMode : {MODE_FAST_RUN_52}) {
        testDip1 = (fastMode & 1) ? LOW : HIGH;
        testDip2 = (fastMode & 2) ? LOW : HIGH;
        setup();
        assert(runMode == fastMode && currentState == STATE_WAIT_FAST && !testRunCompleted);
        testNow += FAST_START_DELAY_MS;
        serviceFastSelection();
        assert(currentState == STATE_WAIT_FAST && testLeftPWM == 0 && testRightPWM == 0);
    }

    // Fast mode applies the starting axle offset to the first fast-run cell,
    // then use the normal pitch for later cells. Reaching the center reverses
    // the complete outbound route back home instead of stopping.
    for (RunMode fastMode : {MODE_FAST_RUN_52}) {
        startTurn(true);
        memset(walls, 0, sizeof(walls));
        ExploreReturn_Init();
        for (uint8_t y = 0; y < GOAL_MIN_COORD; ++y)
            ExploreReturn_RecordMove(0, y, DIR_NORTH);
        for (uint8_t x = 0; x < GOAL_MIN_COORD; ++x)
            ExploreReturn_RecordMove(x, GOAL_MIN_COORD, DIR_EAST);
        runMode = fastMode; runPhase = PHASE_OUTBOUND;
        assert(FastRun_Plan(fastRoute));
        robotX = 0; robotY = 0; robotHeading = DIR_NORTH;
        makeNavigationDecision(robotX, robotY + 1);
        assert(straightCellsRemaining == GOAL_MIN_COORD);
        startingCellOffsetPending = true;
        distanceTraveledInCell = straightDistanceTraveled =
            FIRST_CELL_DISTANCE_MM +
            (GOAL_MIN_COORD - 2) * CELL_SIZE_MM +
            CELL_COMPLETION_DISTANCE_MM;
        testNow += CONTROL_INTERVAL_MS;
        loop();
        assert(robotX == 0 && robotY == GOAL_MIN_COORD);
        assert(!startingCellOffsetPending && runPhase == PHASE_OUTBOUND);
        assert(currentState == STATE_TURNING_RIGHT);
        assert(testLeftPWM > 0 && testRightPWM < 0);

        // Finish the eastbound half, then verify that the center transition
        // rewinds the exact route rather than planning a new one.
        uint8_t nextX, nextY;
        while (!fastRoute.finished()) {
            assert(fastRoute.nextCell(robotX, robotY, nextX, nextY));
            robotHeading = nextX > robotX ? DIR_EAST
                         : nextX < robotX ? DIR_WEST
                         : nextY > robotY ? DIR_NORTH : DIR_SOUTH;
            recordCellArrival();
        }
        assert(isGoalCell(robotX, robotY));
        assert(!runFinishedAtCurrentCell());
        assert(runPhase == PHASE_RETURNING && !fastRoute.finished());
        assert(fastRoute.nextCell(robotX, robotY, nextX, nextY));
        assert(nextX + 1 == robotX && nextY == robotY);
        assert(fastReturnTurnPending);

        // The center turnaround must start even without a fresh front sample;
        // only the later forward move waits for sensor recovery.
        const ToFSensorData invalidCenterScan = {
            TOF_TIMEOUT_MM, TOF_TIMEOUT_MM, TOF_TIMEOUT_MM,
            false, false, false, 0, 0, 0, 0
        };
        currentHeading = 37.0f;
        makeNavigationDecision(nextX, nextY, invalidCenterScan);
        assert(!fastReturnTurnPending && currentState == STATE_TURNING_RIGHT);
        assert(fastReturnRightTurnsRemaining == 2);
        assert(!turnIs180Degrees);
        assert(turnStartHeading == 37.0f && turnTargetHeading == 127.0f);

        // The first completed 90-degree turn automatically starts the second;
        // no scan, route calculation, or DIP change is required between them.
        currentHeading = turnTargetHeading;
        correctedGyroZ = 0.0f;
        loop();
        assert(currentState == STATE_TURNING_RIGHT);
        assert(fastReturnRightTurnsRemaining == 1);
        assert(robotHeading == DIR_SOUTH);
        assert(turnStartHeading == 127.0f && turnTargetHeading == 217.0f);

        // Completing the second 90-degree turn re-anchors the return heading,
        // then holds the motors braked for 500 ms before the homeward scan.
        currentHeading = turnTargetHeading;
        loop();
        assert(currentState == STATE_FAST_RETURN_PAUSE);
        assert(fastReturnRightTurnsRemaining == 0);
        assert(robotHeading == DIR_WEST);
        assert(mazeHeadingReference == -53.0f);
        assert(testLeftPWM == 0 && testRightPWM == 0);
        testNow += FAST_RETURN_PAUSE_MS - 1;
        loop();
        assert(currentState == STATE_FAST_RETURN_PAUSE);
        ++testNow;
        loop();
        assert(currentState == STATE_READING_SENSORS);
        assert(testLeftPWM == 0 && testRightPWM == 0);

        // Consume the reversed replay to verify that only arrival at (0,0)
        // ends the fast cycle.
        while (!fastRoute.finished()) {
            assert(fastRoute.nextCell(robotX, robotY, nextX, nextY));
            robotHeading = nextX > robotX ? DIR_EAST
                         : nextX < robotX ? DIR_WEST
                         : nextY > robotY ? DIR_NORTH : DIR_SOUTH;
            recordCellArrival();
        }
        assert(robotX == 0 && robotY == 0);
        assert(runFinishedAtCurrentCell());
        currentState = STATE_REACHED_GOAL;
        assert(runPhase == PHASE_FINISHED);
        assert(strcmp(getStateLabel(), "HOME") == 0);
    }
    runMode = MODE_NORMAL; runPhase = PHASE_OUTBOUND;
    testDip1 = testDip2 = HIGH;
}

static void beginNormalRollingBoundary(uint8_t x, uint8_t y, uint8_t heading) {
    startTurn(true);
    runMode = MODE_NORMAL;
    runPhase = PHASE_OUTBOUND;
    robotX = x;
    robotY = y;
    robotHeading = heading;
    currentHeading = desiredHeading = mazeHeadingDegrees(heading);
    currentState = STATE_MOVING_FORWARD;
    distanceTraveledInCell = 1.25f;
    straightDistanceTraveled = 1.25f;
    currentPwmL = targetForwardPwm;
    currentPwmR = targetForwardPwm;
    testLeftTicks = prevLeftTicks = 123;
    testRightTicks = prevRightTicks = 127;
    lastControlTime = lastControlSampleTime = lastToFTime = testNow;
    tofData = {TOF_TIMEOUT_MM, 60, 60, true, true, true, 0, 0, 0, testNow};
}

static void testNormalRollingSearch() {
    runMode = MODE_NORMAL;
    assert(sideWallTargetDistanceMM() == 55.5f);
    runMode = MODE_EXPLORE_RETURN;
    assert(sideWallTargetDistanceMM() == 55.5f);
    runMode = MODE_FAST_RUN_52;
    assert(sideWallTargetDistanceMM() == 55.5f);

    // The axle starts 22 mm from the rear wall. Only the first cell uses the
    // shortened distance; all subsequent boundaries use the normal cell pitch.
    beginNormalRollingBoundary(0, 0, DIR_NORTH);
    startingCellOffsetPending = true;
    distanceTraveledInCell = straightDistanceTraveled = FIRST_CELL_DISTANCE_MM - 1.0f;
    testNow += CONTROL_INTERVAL_MS;
    loop();
    assert(robotY == 0 && startingCellOffsetPending);
    distanceTraveledInCell = straightDistanceTraveled = FIRST_CELL_DISTANCE_MM;
    testNow += CONTROL_INTERVAL_MS;
    loop();
    assert(robotY == 1 && !startingCellOffsetPending);
    assert(std::fabs(distanceTraveledInCell) < 0.001f);

    distanceTraveledInCell = CELL_SIZE_MM - 1.0f;
    testNow += CONTROL_INTERVAL_MS;
    loop();
    assert(robotY == 1);
    distanceTraveledInCell = CELL_SIZE_MM;
    testNow += CONTROL_INTERVAL_MS;
    loop();
    assert(robotY == 2);

    // A 16-cell east corridor has 15 physical crossings. The first 14 remain
    // rolling; the final cell requests a left turn and brakes normally.
    beginNormalRollingBoundary(0, 0, DIR_EAST);
    int stopsBefore = testMotorStops;
    int pidInitsBefore = testPIDInits;
    for (uint8_t crossing = 1; crossing <= 14; ++crossing) {
        distanceTraveledInCell += CELL_SIZE_MM;
        straightDistanceTraveled += CELL_SIZE_MM;
        testNow += CONTROL_INTERVAL_MS;
        loop();
        assert(robotX == crossing && robotY == 0);
        assert(currentState == STATE_MOVING_FORWARD);
        assert(std::fabs(distanceTraveledInCell - 1.25f) < 0.001f);
        assert(testWallScans == crossing);
        assert(testMotorStops == stopsBefore);
        assert(testPIDInits == pidInitsBefore);
        assert(testLeftTicks == 123 && testRightTicks == 127);
        assert(testLeftPWM > 0 && testRightPWM > 0);
        assert(testDesiredSpeed >= minimumProfileSpeedMMps && testDesiredSpeed < targetSpeedMMps);
        assert(testLeftPWM >= normalSearchBoundaryPwm - 1.0f);
        assert(testRightPWM >= normalSearchBoundaryPwm - 1.0f);
        assert(normalSearchRolling);
    }
    testNextHeadingOffset = 3; // East -> North (left) after entering cell 15.
    distanceTraveledInCell += CELL_SIZE_MM;
    straightDistanceTraveled += CELL_SIZE_MM;
    testNow += CONTROL_INTERVAL_MS;
    loop();
    assert(robotX == 15 && robotY == 0 && testWallScans == 15);
    assert(currentState == STATE_TURNING_LEFT);
    assert(testMotorStops > stopsBefore && testLeftPWM == 0 && testRightPWM == 0);

    // Right and U-turn decisions also leave rolling mode through existing paths.
    for (uint8_t offset : {uint8_t(1), uint8_t(2)}) {
        beginNormalRollingBoundary(5, 5, DIR_NORTH);
        testNextHeadingOffset = offset;
        distanceTraveledInCell += CELL_SIZE_MM;
        testNow += CONTROL_INTERVAL_MS;
        loop();
        assert(robotX == 5 && robotY == 6 && testWallScans == 1);
        assert(currentState == STATE_TURNING_RIGHT);
        assert(pendingUturnRightTurns == (offset == 2 ? 2 : 0));
        assert(testLeftPWM == 0 && testRightPWM == 0);
    }

    // Normal mode finishes and remains stopped when it enters a center cell.
    beginNormalRollingBoundary(GOAL_MIN_COORD, GOAL_MIN_COORD - 1, DIR_NORTH);
    distanceTraveledInCell += CELL_SIZE_MM;
    testNow += CONTROL_INTERVAL_MS;
    loop();
    assert(robotX == GOAL_MIN_COORD && robotY == GOAL_MIN_COORD);
    assert(currentState == STATE_REACHED_GOAL && runPhase == PHASE_FINISHED);
    assert(testRunCompleted);
    assert(testWallScans == 1 && testLeftPWM == 0 && testRightPWM == 0);
}

static void testStraightGyroCorrection() {
    for (RunMode mode : {MODE_NORMAL, MODE_FAST_RUN_52, MODE_EXPLORE_RETURN}) {
        startTurn(true);
        runMode = mode;
        runPhase = PHASE_OUTBOUND;
        currentState = STATE_READING_SENSORS;
        if (isFastRunMode(mode)) {
            memset(walls, 0, sizeof(walls));
            fastRoute.reset();
            fastRoute.recordMove(DIR_SOUTH);
            fastRoute.beginReturn();
        }
        currentHeading = 12.0f;
        makeNavigationDecision(robotX, robotY + 1);
        assert(currentState == STATE_MOVING_FORWARD);
        assert(desiredHeading == 12.0f);

        // Use only the cached heading/rate during motor control. With the
        // clockwise-positive BMI160 convention, this requests a left correction.
        currentHeading = 14.0f;
        correctedGyroZ = 10.0f;
        currentPwmL = currentPwmR = baseForwardPwm;
        const int gyroUpdatesBefore = testGyroUpdates;
        testNow += CONTROL_INTERVAL_MS;
        loop();
        assert(testGyroUpdates == gyroUpdatesBefore + 1);

        const float expectedGyroCorrection = headingKp * -2.0f - headingKd * 10.0f;
        assert(testLeftPWM == int16_t(baseForwardPwm + expectedGyroCorrection));
        assert(testRightPWM == int16_t(baseForwardPwm - expectedGyroCorrection));
    }
    runMode = MODE_NORMAL;
    runPhase = PHASE_OUTBOUND;
}

int main() {
    testFastModeSelection();
    testNormalRollingSearch();
    testStraightGyroCorrection();
    const RunMode expectedDipModes[] = {
        MODE_NORMAL, MODE_FAST_RUN_52, MODE_EXPLORE_RETURN, MODE_NONE
    };
    for (int dipSelection = 0; dipSelection < 4; ++dipSelection) {
        testDip1 = (dipSelection & 1) ? LOW : HIGH;
        testDip2 = (dipSelection & 2) ? LOW : HIGH;
        setup();
        assert(testPullup1 && testPullup2);
        assert(runMode == expectedDipModes[dipSelection]);
        const RobotState expectedState = runMode == MODE_NONE
            ? STATE_MODE_DISABLED
            : isFastRunMode() ? STATE_WAIT_FAST : STATE_READING_SENSORS;
        assert(currentState == expectedState);
        assert(testLeftPWM == 0 && testRightPWM == 0);
        if (runMode == MODE_NONE) {
            loop();
            assert(currentState == STATE_MODE_DISABLED);
            assert(testLeftPWM == 0 && testRightPWM == 0);
        }
    }
    runMode = MODE_NORMAL;
    runPhase = PHASE_OUTBOUND;
    robotX = robotY = GOAL_MIN_COORD;
    testRunCompleted = false;
    assert(runFinishedAtCurrentCell() && runPhase == PHASE_FINISHED);
    assert(testRunCompleted);

    // OFF/ON reaches the center like the normal test, then starts ExploreReturn
    // and finishes only after arriving back at (0,0).
    ExploreReturn_Init();
    for (uint8_t y = 0; y < GOAL_MIN_COORD; ++y)
        ExploreReturn_RecordMove(0, y, DIR_NORTH);
    for (uint8_t x = 0; x < GOAL_MIN_COORD; ++x)
        ExploreReturn_RecordMove(x, GOAL_MIN_COORD, DIR_EAST);
    runMode = MODE_EXPLORE_RETURN;
    runPhase = PHASE_OUTBOUND;
    robotX = robotY = GOAL_MIN_COORD;
    testRunCompleted = false;
    assert(!runFinishedAtCurrentCell());
    assert(runPhase == PHASE_RETURNING && testRunCompleted);
    uint8_t exploreNextX, exploreNextY;
    assert(ExploreReturn_GetNextCell(
        robotX, robotY, exploreNextX, exploreNextY));
    assert(exploreNextX + 1 == robotX && exploreNextY == robotY);
    robotX = robotY = 0;
    assert(runFinishedAtCurrentCell());
    assert(runPhase == PHASE_FINISHED);

    // Both odometry completion and emergency-front arrival finish at center.
    for (bool emergency : {false, true}) {
        startTurn(true);
        runMode = MODE_NORMAL;
        runPhase = PHASE_OUTBOUND;
        testRunCompleted = false;
        ExploreReturn_Init();
        robotX = GOAL_MIN_COORD;
        robotY = GOAL_MIN_COORD - 1;
        currentState = STATE_MOVING_FORWARD;
        distanceTraveledInCell = !emergency
            ? CELL_SIZE_MM : CELL_COMPLETION_DISTANCE_MM;
        if (emergency) tofData.frontMM = EMERGENCY_FRONT_STOP_DISTANCE_MM;
        testNow += CONTROL_INTERVAL_MS;
        loop();
        assert(robotY == GOAL_MIN_COORD);
        assert(currentState == STATE_REACHED_GOAL);
        assert(runPhase == PHASE_FINISHED && testRunCompleted);
    }
    runMode = MODE_NORMAL;
    runPhase = PHASE_OUTBOUND;
    // Ninety-degree targets remain on the startup-referenced maze cardinals,
    // rather than inheriting the measured error at the beginning of each turn.
    startTurn(true);
    currentState = STATE_READING_SENSORS;
    currentHeading = 5.0f;
    makeNavigationDecision(robotX + 1, robotY);
    assert(gyroTurnActive && !turnIs180Degrees);
    assert(turnStartHeading == 5.0f && turnTargetHeading == MAZE_HEADING_EAST_DEG);
    assert(normalizeHeadingErrorDegrees(turnTargetHeading - currentHeading) == 85.0f);

    startTurn(true);
    currentState = STATE_READING_SENSORS;
    currentHeading = -3.0f;
    makeNavigationDecision(robotX + 1, robotY);
    assert(turnStartHeading == -3.0f && turnTargetHeading == MAZE_HEADING_EAST_DEG);
    assert(normalizeHeadingErrorDegrees(turnTargetHeading - currentHeading) == 93.0f);
    assert(normalizeHeadingErrorDegrees(MAZE_HEADING_EAST_DEG - 359.0f) == 91.0f);
    assert(normalizeHeadingErrorDegrees(MAZE_HEADING_EAST_DEG - 451.0f) == -1.0f);
    assert(normalizeHeadingErrorDegrees(MAZE_HEADING_WEST_DEG - 1.0f) == -91.0f);

    startTurn(false);
    currentState = STATE_READING_SENSORS;
    currentHeading = -21.0f;
    makeNavigationDecision(robotX - 1, robotY);
    assert(gyroTurnActive && turnStartHeading == -21.0f);
    assert(turnTargetHeading == MAZE_HEADING_WEST_DEG);
    assert(normalizeHeadingErrorDegrees(turnTargetHeading - currentHeading) == -69.0f);

    const int32_t leftTurnTarget =
        int32_t(std::ceil(TURN_DISTANCE_MM / WHEEL_CIRC_MM * TICKS_PER_REV_LEFT));
    const int32_t rightTurnTarget =
        int32_t(std::ceil(TURN_DISTANCE_MM / WHEEL_CIRC_MM * TICKS_PER_REV_RIGHT));
    for (bool right : {false, true}) {
        startTurn(right);
        // Encoder mismatch does not pause either wheel or distort the turn.
        testLeftTicks = right ? leftTurnTarget : -leftTurnTarget;
        testRightTicks = right ? -(rightTurnTarget - 1) : rightTurnTarget - 1;
        currentHeading = 0.0f;
        correctedGyroZ = 0.0f;
        loop();
        assert(currentState == (right ? STATE_TURNING_RIGHT : STATE_TURNING_LEFT));
        assert(testLeftPWM == (right ? MAX_TURN_PWM : -MAX_TURN_PWM));
        assert(testRightPWM == -testLeftPWM);
        const int16_t farPwm = abs(testLeftPWM);

        // Remaining angle reduces PWM, but never below the usable motor floor.
        testRightTicks = right ? -rightTurnTarget : rightTurnTarget;
        currentHeading = right ? 80.0f : -80.0f;
        loop();
        assert(abs(testLeftPWM) == int16_t(MIN_TURN_PWM));
        assert(abs(testLeftPWM) < farPwm);
        assert(testRightPWM == -testLeftPWM);

        // Crossing does not latch completion. The controller makes only a
        // minimum-PWM correction in the reverse direction.
        currentHeading = turnTargetHeading + (right ? 3.5f : -3.5f);
        correctedGyroZ = right ? 30.0f : -30.0f;
        loop();
        assert(currentState == (right ? STATE_TURNING_RIGHT : STATE_TURNING_LEFT));
        assert(turnFinalCorrectionActive);
        assert(testLeftPWM == (right ? -MIN_TURN_PWM : MIN_TURN_PWM));
        assert(testRightPWM == -testLeftPWM);

        // Entering the angle window brakes, but cannot complete at high rate.
        currentHeading = turnTargetHeading + (right ? 2.0f : -2.0f);
        loop();
        assert(currentState == (right ? STATE_TURNING_RIGHT : STATE_TURNING_LEFT));
        assert(testLeftPWM == 0 && testRightPWM == 0);

        correctedGyroZ = 0.0f;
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

    // A failed gyro sample brakes the turn; encoder counts are never a fallback.
    startTurn(true);
    currentHeading = 45.0f;
    correctedGyroZ = 20.0f;
    testGyroReadValid = false;
    loop();
    assert(currentState == STATE_TURNING_RIGHT && robotHeading == DIR_NORTH);
    assert(testLeftPWM == 0 && testRightPWM == 0);
    testGyroReadValid = true;

    // Encoder distance is only an over-travel sanity stop, and always stops
    // both motors together.
    startTurn(true);
    testLeftTicks = 100000;
    currentHeading = 45.0f;
    loop();
    assert(currentState == STATE_TURNING_RIGHT && robotHeading == DIR_NORTH);
    assert(testLeftPWM == 0 && testRightPWM == 0);

    // Dead ends choose the greater clearance, then rotate once through 180 degrees.
    const int32_t leftUTurnTarget =
        int32_t(std::ceil(UTURN_DISTANCE_MM / WHEEL_CIRC_MM * TICKS_PER_REV_LEFT));
    const int32_t rightUTurnTarget =
        int32_t(std::ceil(UTURN_DISTANCE_MM / WHEEL_CIRC_MM * TICKS_PER_REV_RIGHT));
    for (uint8_t heading = 0; heading < 4; ++heading) {
        for (int clearanceCase = 0; clearanceCase < 3; ++clearanceCase) {
            startTurn(true);
            currentState = STATE_READING_SENSORS;
            robotHeading = heading;
            currentHeading = mazeHeadingDegrees(heading);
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
            const uint8_t oppositeHeading = (heading + 2) % 4;
            assert(turnIs180Degrees);
            assert(gyroTurnActive);
            assert(turnTargetHeading ==
                   mazeHeadingReference + mazeHeadingDegrees(oppositeHeading));

            // The encoders do not balance or independently stop the wheels.
            testLeftTicks = turnLeft ? -leftUTurnTarget : leftUTurnTarget;
            testRightTicks = turnLeft
                ? rightUTurnTarget - 1 : -(rightUTurnTarget - 1);
            currentHeading = turnStartHeading + (turnLeft ? -90.0f : 90.0f);
            correctedGyroZ = 0.0f;
            loop();
            assert(currentState == turnState && robotHeading == heading);
            assert(testWallScans == 0 && testLeftPWM != 0 && testRightPWM != 0);
            assert(testLeftPWM == -testRightPWM);
            assert((testRightPWM > 0) == turnLeft);

            testRightTicks = turnLeft ? rightUTurnTarget : -rightUTurnTarget;
            currentHeading = turnStartHeading + (turnLeft ? -170.0f : 170.0f);
            loop();
            assert(currentState == turnState && robotHeading == heading);
            assert(abs(testLeftPWM) == int16_t(MIN_TURN_PWM));
            assert(testLeftPWM == -testRightPWM);

            currentHeading = turnStartHeading + (turnLeft ? -183.5f : 183.5f);
            correctedGyroZ = turnLeft ? -30.0f : 30.0f;
            loop();
            assert(currentState == turnState);
            assert(turnFinalCorrectionActive);
            assert(abs(testLeftPWM) == int16_t(MIN_TURN_PWM));
            assert((testLeftPWM > 0) == turnLeft);
            assert(testLeftPWM == -testRightPWM);

            currentHeading = turnStartHeading + (turnLeft ? -178.0f : 178.0f);
            loop();
            assert(currentState == turnState);
            assert(testLeftPWM == 0 && testRightPWM == 0);

            correctedGyroZ = 0.0f;
            loop();
            assert(robotHeading == (heading + 2) % 4);
            assert(currentState == STATE_READING_SENSORS);
            assert(!gyroTurnActive);
            assert(postTurnAlignmentPending && discardNextToFRead);
            assert(robotX == 5 && robotY == 5);
            checkStoppedFreshScan();
        }
    }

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
        assert(gyroTurnActive);
        assert(!turnIs180Degrees && turnTargetHeading == MAZE_HEADING_EAST_DEG);
    }
}
