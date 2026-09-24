#pragma once
#include <stdint.h>
class TwoWire {
public:
    TwoWire(int, int) {}
    void begin() {}
    void setClock(uint32_t) {}
};
