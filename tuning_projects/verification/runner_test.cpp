#include <assert.h>
#include <iostream>
#include <vector>
#if TEST_WITH_TOF
#include "../motor_tof_pid_tuning/src/main.cpp"
#else
#include "../motor_pid_tuning/src/main.cpp"
#endif

FakeSerial Serial;
static uint32_t fakeNow = 1000;
static bool dip1 = false, dip2 = false;
static int32_t ticksL = 0, ticksR = 0;
static int16_t driveL = 0, driveR = 0;
static bool initResult = true;
static bool frontValid = true, sideLeftValid = true, sideRightValid = true;
static uint16_t frontMM = 500, sideLeftMM = 56, sideRightMM = 56;

uint32_t millis() { return fakeNow; }
uint32_t micros() { return fakeNow * 1000U; }
void pinMode(uint32_t, uint32_t) {}
void digitalWrite(uint32_t, uint32_t) {}
int digitalRead(uint32_t pin) { return (pin == DIP_SWITCH_1_PIN ? dip1 : dip2) ? LOW : HIGH; }
void Motors_Init() { driveL = driveR = 0; }
void Motors_StopAll() { driveL = driveR = 0; }
void Motor_SetLeftSpeed(int16_t value) { assert(value >= 0 && value <= 255); driveL = value; }
void Motor_SetRightSpeed(int16_t value) { assert(value >= 0 && value <= 255); driveR = value; }
void Encoders_Init() {}
void Encoders_Reset() { ticksL = ticksR = 0; }
int32_t Encoder_GetLeftTicks() { return ticksL; }
int32_t Encoder_GetRightTicks() { return ticksR; }
void TuningDisplay_Init() {}
void TuningDisplay_Update(const char*, const char*, const char*, float, float, float, float,
                          uint16_t, uint16_t, uint16_t) {}
#if TEST_WITH_TOF
bool ToF_Init() { return initResult; }
void ToF_ReadDistances(ToFSensorData &data) {
    data.frontValid = frontValid;
    if (frontValid) { data.frontMM = frontMM; data.lastValidFrontMs = millis(); }
    data.leftValid = sideLeftValid;
    data.rightValid = sideRightValid;
    if (sideLeftValid) data.leftMM = sideLeftMM;
    if (sideRightValid) data.rightMM = sideRightMM;
}
#endif

static const std::vector<float> defaults = [] {
    std::vector<float> result;
    for (const Parameter &p : parameters) result.push_back(*p.value);
    return result;
}();

static void resetTest() {
    for (size_t i = 0; i < defaults.size(); ++i) *parameters[i].value = defaults[i];
    fakeNow = 1000;
    dip1 = dip2 = false;
    ticksL = ticksR = driveL = driveR = 0;
    currentState = IDLE;
    stopReason = "DIP1 OFF, then ON";
    startArmed = false;
    dipCandidate = false;
    dipCandidateSince = fakeNow;
    distanceTraveledInCell = 0;
    telemetryLength = telemetrySent = 0;
    Serial.rx.clear(); Serial.tx.clear(); Serial.capacity = 64;
    initResult = frontValid = sideLeftValid = sideRightValid = true;
    frontMM = 500; sideLeftMM = sideRightMM = 56;
#if TEST_WITH_TOF
    sensorInitOk = true;
    tofData = {8190, 8190, 8190, false, false, false, 0, 0, 0, 0};
    ToF_ReadDistances(tofData);
    lastToFTime = fakeNow;
    WallPID_Init(wall_Kp, wall_Kd);
#endif
}

static void step(uint32_t ms, int32_t leftDelta = 0, int32_t rightDelta = 0) {
    fakeNow += ms; ticksL += leftDelta; ticksR += rightDelta; loop();
}

static void startRun() {
    step(DIP_DEBOUNCE_MS);
    dip1 = true; step(1); step(DIP_DEBOUNCE_MS);
    assert(currentState == COUNTDOWN && driveL == 0 && driveR == 0);
    for (uint32_t i = 0; i < START_DELAY_MS; i += 20) step(20);
    assert(currentState == RUNNING);
}

static void command(const char* text) {
    char line[160];
    snprintf(line, sizeof(line), "%s", text);
    handleCommand(line);
}

static void assertStopped(const char* reason) {
    assert(currentState == FAULT);
    assert(strcmp(stopReason, reason) == 0);
    assert(driveL == 0 && driveR == 0 && currentPwmL == 0 && currentPwmR == 0);
}

static void testStartAndStop() {
    resetTest(); dip1 = true; setup();
    for (int i = 0; i < 300; ++i) step(20);
    assert(currentState == IDLE && driveL == 0 && !startArmed);
    dip1 = false; step(1); step(DIP_DEBOUNCE_MS);
    dip1 = true; step(1); step(DIP_DEBOUNCE_MS);
    assert(currentState == COUNTDOWN);
    dip2 = true; step(1); assertStopped("DIP2 STOP");
    dip2 = false; step(5000);
    assert(currentState == FAULT); // Releasing the stop cannot restart.

    resetTest(); startRun(); step(1); assert(driveL == 5 && driveR == 5);
    dip1 = false; step(1); assertStopped("DIP1 OFF");
    resetTest(); startRun(); Serial.rx = "!"; step(1); assertStopped("SERIAL STOP");
    step(1000); assert(currentState == FAULT);
}

static void testDistanceAndFeedback() {
    resetTest(); startRun();
    // Feed equal physical wheel distances, with the different ticks/rev accounted for.
    const float stepDistanceMM = 2.6f;
    const int maxSteps = static_cast<int>(straightRunDistanceMM / stepDistanceMM) + 2;
    for (int i = 1; i <= maxSteps && currentState == RUNNING; ++i) {
        const float distance = i * stepDistanceMM;
        int32_t targetL = (int32_t)(distance * TICKS_PER_REV_LEFT / WHEEL_CIRC_MM);
        int32_t targetR = (int32_t)(distance * TICKS_PER_REV_RIGHT / WHEEL_CIRC_MM);
        step(10, targetL - ticksL, targetR - ticksR);
    }
    assert(currentState == DONE && driveL == 0 && driveR == 0);
    assert(distanceTraveledInCell >= straightRunDistanceMM);
    assert(distanceTraveledInCell < straightRunDistanceMM + 4.0f);
    float finalDistance = distanceTraveledInCell;
    step(5000); assert(currentState == DONE && distanceTraveledInCell == finalDistance);

    resetTest(); startRun();
    for (int i = 0; i < 31; ++i) step(20);
    assertStopped("ENCODER STALL");
    resetTest(); startRun(); step(1, -20, -20); assertStopped("ENCODER DIRECTION");
    resetTest(); startRun(); step(1, 180, 0); assertStopped("WHEEL MISMATCH");
    resetTest(); startRun(); step(MAX_RUN_TIME_MS); assertStopped("RUN TIMEOUT");
}

static void testTuningCommandsAndTiming() {
    resetTest();
    command("set Kp 0.075"); assert(fabsf(Kp - 0.075f) < 0.00001f);
    command("set Kp nan"); assert(fabsf(Kp - 0.075f) < 0.00001f);
    command("set Kp -1"); assert(fabsf(Kp - 0.075f) < 0.00001f);
    command("set Kp 0.1 trailing"); assert(fabsf(Kp - 0.075f) < 0.00001f);
    command("set targetSpeedMMps 80"); assert(targetSpeedMMps == 280);
    command("set targetSpeedMMps 80garbage"); assert(targetSpeedMMps == 280);
    command("set straightRunDistanceMM 187"); assert(straightRunDistanceMM == 187);
    startRun(); command("set Kp 9"); assert(fabsf(Kp - 0.075f) < 0.00001f);
    assert(fabsf(leftPID.kp - Kp) < 0.00001f);
    step(10, 5, 5);
    assert(actualMotorControlIntervalMs == 10 && maxObservedControlLoopDelayMs == 9);
    // Speed uses measured elapsed time, not an assumed 1ms after a delayed sample.
    assert(fabsf(speedLeftMMps - speedFilterAlpha * (5.0f / TICKS_PER_REV_LEFT) * WHEEL_CIRC_MM / 0.01f) < 0.01f);
    float pwm = currentPwmL;
    serviceMotorControl(millis()); assert(currentPwmL == pwm); // No catch-up PID update.
    Serial.capacity = 0;
    telemetryLength = 5; telemetrySent = 0;
    serviceTelemetry(millis()); assert(telemetrySent == 0);
    Serial.capacity = 2;
    serviceTelemetry(millis()); assert(telemetrySent == 2);
    Serial.rx = std::string(120, 'x') + "!";
    for (int i = 0; i < 5; ++i) step(1);
    assertStopped("SERIAL STOP"); // ! still works after an overflowing input line.
}

#if TEST_WITH_TOF
static void testFrontAndWallControl() {
    resetTest(); initResult = false; setup();
    step(100); dip1 = true; step(1); step(100); assertStopped("TOF INIT FAILED");
    resetTest(); frontValid = false; tofData.lastValidFrontMs = 0;
    step(100); dip1 = true; step(1); step(100);
    for (int i = 0; i < 150; ++i) step(20);
    assertStopped("FRONT TOF STALE");
    resetTest(); startRun(); frontMM = 60; step(20); assertStopped("FRONT STOP");
    frontMM = 500; step(1000); assert(currentState == FAULT);
    resetTest(); startRun(); frontValid = false;
    for (int i = 0; i < 12; ++i) step(20, 5, 5);
    assertStopped("FRONT TOF STALE");

    resetTest();
    // Use fixed gains for the expected correction, independent of user tuning.
    wall_Kp = 1.0f; wall_Kd = 0.05f;
    startRun();
    frontMM = 120; sideLeftMM = 80; sideRightMM = 60;
    ToF_ReadDistances(tofData); step(1, 100, 102);
    assert(leftWall && rightWall && wallError == 10);
    assert(fabsf(wallCorrection - 10.5f) < 0.001f);
    assert(desiredSpeedMMps <= 180.0f); // Midway through front-wall slowdown.
    for (int i = 0; i < 40; ++i) step(1); // Let the identical launch slew finish.
    assert(currentPwmL < currentPwmR); // Same correction sign as production.
    sideRightValid = false; ToF_ReadDistances(tofData); step(1);
    assert(leftWall && !rightWall && fabsf(wallError - 24.5f) < 0.001f);
    sideLeftValid = false; sideRightValid = true; sideRightMM = 40;
    ToF_ReadDistances(tofData); step(1);
    assert(!leftWall && rightWall && fabsf(wallError - 15.5f) < 0.001f);
    sideRightValid = false; ToF_ReadDistances(tofData); step(1);
    assert(!leftWall && !rightWall && wallCorrection == 0.0f);
}
#endif

int main() {
    testStartAndStop();
    testDistanceAndFeedback();
    testTuningCommandsAndTiming();
#if TEST_WITH_TOF
    testFrontAndWallControl();
#endif
    std::cout << (TEST_WITH_TOF ? "motor + ToF" : "motor only") << " runner tests passed\n";
}
