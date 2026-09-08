// Compile with: g++ -std=c++11 -I test/host_stubs -I include test/turn_alignment_test.cpp
#include <cassert>
#include <cmath>
#include <cstring>
#include "../src/main.cpp"

static uint32_t testNow;
static int32_t testLeftTicks, testRightTicks;
static int16_t testLeftPWM, testRightPWM;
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
void Motors_StopAll() { testLeftPWM = testRightPWM = 0; }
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
float PID_Calculate(PID_Controller*, float, float) { return 0; }
void WallPID_Init(float, float) {}
void WallPID_Reset() {}
float WallPID_CalculateFromError(float) { return 0; }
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

int main() {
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
