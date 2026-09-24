#pragma once
#include <stdint.h>
#include <cassert>
#include "Wire.h"
class VL53L0X {
public:
    enum { SYSTEM_INTERRUPT_CLEAR = 0x0B, RESULT_INTERRUPT_STATUS = 0x13, RESULT_RANGE_STATUS = 0x14 };
    uint8_t last_status = 0;
    bool ready = false;
    uint16_t raw = 8190;
    int errorStage = 0, polls = 0, reads = 0, clears = 0;
    void setBus(TwoWire*) {}
    bool init() { return true; }
    void setTimeout(uint16_t) {}
    void setAddress(uint8_t) {}
    bool setMeasurementTimingBudget(uint32_t) { return true; }
    void startContinuous(uint32_t) {}
    uint8_t readReg(uint8_t reg) {
        assert(reg == RESULT_INTERRUPT_STATUS);
        ++polls; last_status = errorStage == 1 ? 4 : 0;
        return ready ? 7 : 0;
    }
    uint16_t readReg16Bit(uint8_t reg) {
        assert(reg == RESULT_RANGE_STATUS + 10);
        ++reads; last_status = errorStage == 2 ? 4 : 0;
        return raw;
    }
    void writeReg(uint8_t reg, uint8_t value) {
        assert(reg == SYSTEM_INTERRUPT_CLEAR && value == 1);
        ++clears; last_status = errorStage == 3 ? 4 : 0;
        if (!last_status) ready = false;
    }
    // No blocking range-reader API: the production polling driver must not use it.
};
