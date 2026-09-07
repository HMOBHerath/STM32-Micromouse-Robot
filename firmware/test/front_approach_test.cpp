#include "front_approach.h"
#include <cassert>
#include <cmath>

int main() {
    assert(FrontApproachScale(8190, 60, 180) == 1.0f);
    assert(FrontApproachScale(180, 60, 180) == 1.0f);
    assert(FrontApproachScale(120, 60, 180) == 0.5f);
    assert(FrontApproachScale(60, 60, 180) == 0.0f);
    assert(FrontApproachScale(0, 60, 180) == 0.0f);
    assert(FrontApproachScale(120, 60, 60) == 0.0f);
    assert(FrontApproachScale(120, 60, 30) == 0.0f);

    float previousScale = 1.0f;
    for (int distance = 300; distance >= 0; --distance) {
        float scale = FrontApproachScale(distance, 60, 180);
        assert(std::isfinite(scale));
        assert(scale >= 0.0f && scale <= previousScale);
        previousScale = scale;
    }
}
