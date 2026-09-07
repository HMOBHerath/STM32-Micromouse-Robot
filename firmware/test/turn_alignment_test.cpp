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
uint32_t millis() { return testNow; }
uint32_t micros() { return testNow * 1000; }
void delay(uint32_t ms) { testNow += ms; }
int32_t Encoder_GetLeftTicks() { return testLeftTicks; }
int32_t Encoder_GetRightTicks() { return testRightTicks; }
void Encoders_Reset() { testLeftTicks = testRightTicks = 0; }
void Encoders_Init() {}
void Motors_Init() {}
void Motors_StopAll() { testLeftPWM = testRightPWM = 0; }
void Motor_SetLeftSpeed(int16_t speed) { testLeftPWM = speed; }
void Motor_SetRightSpeed(int16_t speed) { testRightPWM = speed; }
void OLED_Init() {}
void OLED_PrintPosition(uint8_t, uint8_t, uint8_t, const char*, float, int32_t, int32_t) {}
void ToF_Init() {}
void ToF_ReadDistances(ToFSensorData &data) {
    ++testToFReads;
    data = {1000, 60, 60, true, true, true, 0, 0, 0, testNow};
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
    robotX = robotY = 5;
    robotHeading = DIR_NORTH;
    pendingUturnRightTurns = 0;
    postTurnAlignmentPending = postTurnForwardMove = discardNextToFRead = false;
    resetMotorState();
    currentState = right ? STATE_TURNING_RIGHT : STATE_TURNING_LEFT;
    turnStartLeftTicks = turnStartRightTicks = 0;
    lastControlTime = lastControlSampleTime = lastToFTime = lastOLEDTime = testNow;
    tofData = {1000, 60, 60, true, true, true, 0, 0, 0, testNow};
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
}
