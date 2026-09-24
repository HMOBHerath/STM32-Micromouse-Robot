// g++ -std=c++11 -I test/tof_stubs -I include test/tof_polling_test.cpp
#include <cassert>
#include "../src/tof.cpp"

static uint32_t nowMs = 1000, delayCalls = 0;
uint32_t millis() { return nowMs; }
uint32_t micros() { return nowMs * 1000; }
void delay(uint32_t ms) { nowMs += ms; ++delayCalls; }
void pinMode(uint32_t, uint32_t) {}
void digitalWrite(uint32_t, uint32_t) {}

int main() {
    ToF_Init();
    ToFSensorData data = {8190, 8190, 8190, false, false, false, 0, 0, 0, 0};
    uint32_t started = nowMs, delays = delayCalls;
    assert(!ToF_ReadDistances(data));
    assert(!data.frontValid && !data.leftValid && !data.rightValid);
    assert(tofFront.polls == 1 && tofLeft.polls == 1 && tofRight.polls == 1);
    assert(tofFront.reads == 0 && tofLeft.reads == 0 && tofRight.reads == 0);

    tofFront.ready = tofLeft.ready = tofRight.ready = true;
    tofFront.raw = 500; tofLeft.raw = 80; tofRight.raw = 90;
    assert(ToF_ReadDistances(data));
    assert(data.frontMM == 485 && data.leftMM == 75 && data.rightMM == 90);
    assert(data.frontValid && data.leftValid && data.rightValid);
    assert(data.lastValidFrontMs == nowMs);
    assert(tofFront.clears == 1 && tofLeft.clears == 1 && tofRight.clears == 1);
    assert(!ToF_ReadDistances(data)); // A cached front value is not a new sample.
    assert(data.frontValid && data.leftValid && data.rightValid);
    assert(nowMs == started && delayCalls == delays);

    nowMs += 2 * TOF_INTERMEASUREMENT_PERIOD_MS + 1;
    assert(!ToF_ReadDistances(data));
    assert(data.frontValid && !data.leftValid && !data.rightValid);
    nowMs += TOF_FRONT_SAMPLE_MAX_AGE_MS;
    assert(!ToF_ReadDistances(data) && !data.frontValid);

    // Every I2C failure leaves the sample invalid and returns without retry loops.
    for (int stage = 1; stage <= 3; ++stage) {
        tofFront.ready = true; tofFront.errorStage = stage;
        assert(!ToF_ReadDistances(data) && !data.frontValid);
    }
    tofFront.errorStage = 0;
    tofFront.ready = true; tofFront.raw = TOF_TIMEOUT_MM;
    assert(ToF_ReadDistances(data) && !data.frontValid);
    tofFront.ready = true; tofFront.raw = 10;
    assert(ToF_ReadDistances(data) && data.frontValid && data.frontMM == 0);

    nowMs = UINT32_MAX - 10U;
    tofFront.ready = true; tofFront.raw = 300;
    assert(ToF_ReadDistances(data));
    nowMs += 20;
    assert(!ToF_ReadDistances(data) && data.frontValid);
    assert(delayCalls == delays);
}
