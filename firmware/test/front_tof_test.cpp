// g++ -std=c++11 -I test/host_stubs -I include test/front_tof_test.cpp -o .pio/front_tof_test.exe
#include <Arduino.h>

// Sensor/bus fakes for exercising the actual tof.cpp reader.
class TwoWire {
public:
    TwoWire(int, int) {}
    void begin() {}
    void setClock(uint32_t) {}
};
class VL53L0X {
public:
    uint16_t range = 1000;
    bool timedOut = false;
    uint8_t last_status = 0;
    void setBus(TwoWire*) {}
    bool init() { return true; }
    void setTimeout(uint16_t) {}
    void setAddress(uint8_t) {}
    void setMeasurementTimingBudget(uint32_t) {}
    void startContinuous(uint32_t) {}
    uint16_t readRangeContinuousMillimeters() { return range; }
    bool timeoutOccurred() { bool result = timedOut; timedOut = false; return result; }
};

// Reuse the existing main-loop fixture without changing its pending edits.
#define main existingTurnAlignmentTests
#include "turn_alignment_test.cpp"
#undef main
#define PB3 3
#define PB10 10
#define PB9 9
#define PA3 103
#define PA2 102
#define ToF_Init HardwareToF_Init
#define ToF_ReadDistances HardwareToF_ReadDistances
#include "../src/tof.cpp"
#undef ToF_Init
#undef ToF_ReadDistances

static void resetFrontTest() {
    runMode = MODE_NORMAL;
    runPhase = PHASE_OUTBOUND;
    startTurn(true);
    currentState = STATE_READING_SENSORS;
    tofFront.last_status = 0;
    tofFront.timedOut = false;
}

int main() {
    resetFrontTest();
    for (uint16_t raw : {0, 15, 16, 50, 300, 800, 8189, 8190, 8191}) {
        ++testNow;
        tofFront.range = raw;
        HardwareToF_ReadDistances(tofData);
        assert(tofData.frontValid && tofData.lastValidFrontMs == testNow);
        assert(tofData.frontMM == (raw >= TOF_TIMEOUT_MM ? TOF_TIMEOUT_MM :
                                  (raw > 15 ? raw - 15 : 0)));
    }
    uint32_t lastResponse = tofData.lastValidFrontMs;
    for (bool i2cFailure : {false, true}) {
        ++testNow;
        tofFront.range = 65535;
        tofFront.timedOut = !i2cFailure;
        tofFront.last_status = i2cFailure ? 2 : 0;
        HardwareToF_ReadDistances(tofData);
        assert(!tofData.frontValid && tofData.lastValidFrontMs == lastResponse);
    }

    resetFrontTest();
    tofFront.range = 8191;
    HardwareToF_ReadDistances(tofData);
    loop();
    assert(currentState == STATE_MOVING_FORWARD && testWallScans == 1);
    assert(!isDeadEnd(tofData));
    assert(FrontApproachScale(tofData.frontMM, EMERGENCY_FRONT_STOP_DISTANCE_MM,
                              FRONT_SLOWDOWN_DISTANCE_MM) == 1.0f);
    // Open space remains fresh for much longer than the stale timeout.
    for (int i = 0; i < 50; ++i) {
        testNow += CONTROL_INTERVAL_MS;
        lastToFTime = testNow; // Supply actual reader output instead of fixture output.
        HardwareToF_ReadDistances(tofData);
        loop();
        assert(currentState == STATE_MOVING_FORWARD);
    }
    // A real timeout preserves the last response and stops movement after 200 ms.
    lastResponse = tofData.lastValidFrontMs;
    testNow += FRONT_TOF_STALE_TIMEOUT_MS + 1;
    lastToFTime = testNow;
    tofFront.timedOut = true;
    HardwareToF_ReadDistances(tofData);
    loop();
    assert(tofData.lastValidFrontMs == lastResponse);
    assert(currentState == STATE_SENSOR_STALE_STOP);
    assert(testLeftPWM == 0 && testRightPWM == 0);
    // Recovery also accepts a completed no-target response.
    HardwareToF_ReadDistances(tofData);
    loop();
    assert(currentState == STATE_MOVING_FORWARD);

    // One failed sample at a straight cell boundary must use the recent cached
    // sample instead of stalling; the 200 ms stale guard still bounds its use.
    resetFrontTest();
    tofData.frontMM = TOF_TIMEOUT_MM;
    tofData.frontValid = false;
    tofData.lastValidFrontMs = testNow;
    lastToFTime = testNow;
    loop();
    assert(currentState == STATE_MOVING_FORWARD);
    assert(testWallScans == 1);

    // The cached value must never be used beyond the existing safety window.
    resetFrontTest();
    tofData.frontMM = TOF_TIMEOUT_MM;
    tofData.frontValid = false;
    tofData.lastValidFrontMs = testNow - FRONT_TOF_STALE_TIMEOUT_MS - 1;
    lastToFTime = testNow;
    loop();
    assert(currentState == STATE_READING_SENSORS);
    assert(testWallScans == 0);
    assert(testLeftPWM == 0 && testRightPWM == 0);

    resetFrontTest();
    currentState = STATE_MOVING_FORWARD;
    testNow += CONTROL_INTERVAL_MS;
    lastToFTime = testNow;
    tofFront.range = 50;
    HardwareToF_ReadDistances(tofData);
    int stopsBefore = testMotorStops;
    loop();
    assert(testMotorStops > stopsBefore);
    assert(currentState == STATE_READING_SENSORS);
    assert(testLeftPWM == 0 && testRightPWM == 0);
}
