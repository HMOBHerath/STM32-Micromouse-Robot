// Run the real firmware state machine and real flood-fill planner together.
#define TEST_REAL_FLOODFILL
#define main mockedMotionRegressionMain
#include "turn_alignment_test.cpp"
#undef main

int main() {
    startRollingMove();
    FloodFill_Init();
    robotX = robotY = 0;
    robotHeading = DIR_NORTH;
    currentState = STATE_READING_SENSORS;
    loop();
    assert(currentState == STATE_MOVING_FORWARD);
    int resets = testEncoderResets;
    crossRollingCell(1);
    assert(robotX == 0 && robotY == 1 && currentState == STATE_MOVING_FORWARD);
    assert(testEncoderResets == resets);
    assert((walls[0][1] & (WALL_EAST | WALL_WEST)) == (WALL_EAST | WALL_WEST));

    // A missing front packet at a real junction retries without losing the cell.
    testFrontTimeout = true;
    crossRollingCell(1);
    assert(robotX == 0 && robotY == 2 && currentState == STATE_SENSOR_STALE_STOP);
    assert(testEncoderResets == resets);
    testNow += 500;
    loop();
    assert(robotY == 2 && currentState == STATE_SENSOR_STALE_STOP);

    // The new wall observation changes the real flood route from north to east.
    testFrontTimeout = false;
    testFreshFrontMM = 80; testFreshRightMM = 200;
    testNow += TOF_INTERVAL_MS;
    loop();
    assert(robotX == 0 && robotY == 2 && currentState == STATE_TURNING_RIGHT);
    assert(walls[0][2] & WALL_NORTH);
    assert(knownOpenPassages[0][2] & WALL_EAST);
    assert(testLeftPWM == TURN_SPEED && testRightPWM == -TURN_SPEED);

    testLeftTicks = int32_t(std::ceil(TURN_DISTANCE_MM / WHEEL_CIRC_MM * TICKS_PER_REV_LEFT));
    testRightTicks = -int32_t(std::ceil(TURN_DISTANCE_MM / WHEEL_CIRC_MM * TICKS_PER_REV_RIGHT));
    loop();
    assert(robotHeading == DIR_EAST && currentState == STATE_READING_SENSORS);
    testFreshFrontMM = 1000; testFreshRightMM = 60;
    loop(); // Discard the buffered turn sample.
    testNow += TOF_INTERVAL_MS;
    loop();
    assert(currentState == STATE_MOVING_FORWARD);
    resets = testEncoderResets;
    for (uint8_t x = 1; x < GOAL_MIN_COORD; ++x) {
        crossRollingCell(1);
        assert(robotX == x && robotY == 2 && robotHeading == DIR_EAST);
        assert(currentState == STATE_MOVING_FORWARD && testEncoderResets == resets);
        assert(distanceTraveledInCell == 1);
    }
    testFreshFrontMM = 80; testFreshLeftMM = 200;
    crossRollingCell();
    assert(robotX == GOAL_MIN_COORD && robotY == 2 && currentState == STATE_TURNING_LEFT);
    testLeftTicks = -int32_t(std::ceil(TURN_DISTANCE_MM / WHEEL_CIRC_MM * TICKS_PER_REV_LEFT));
    testRightTicks = int32_t(std::ceil(TURN_DISTANCE_MM / WHEEL_CIRC_MM * TICKS_PER_REV_RIGHT));
    loop();
    assert(robotHeading == DIR_NORTH && currentState == STATE_READING_SENSORS);
    testFreshFrontMM = 1000; testFreshLeftMM = 60;
    loop();
    testNow += TOF_INTERVAL_MS;
    loop();
    assert(currentState == STATE_MOVING_FORWARD);
    resets = testEncoderResets;
    for (uint8_t y = 3; y < GOAL_MIN_COORD; ++y) {
        crossRollingCell(1);
        assert(robotX == GOAL_MIN_COORD && robotY == y);
        assert(currentState == STATE_MOVING_FORWARD && testEncoderResets == resets);
    }
    distanceTraveledInCell = CELL_COMPLETION_DISTANCE_MM;
    testNow += CONTROL_INTERVAL_MS;
    loop();
    assert(robotX == GOAL_MIN_COORD && robotY == GOAL_MIN_COORD);
    assert(currentState == STATE_REACHED_GOAL && testRunCompleted);
    assert(testLeftPWM == 0 && testRightPWM == 0);
}
