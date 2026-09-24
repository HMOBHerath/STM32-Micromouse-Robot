#ifndef FRONT_APPROACH_H
#define FRONT_APPROACH_H

// Scale the approach from full speed at slowdownMM to crawl speed at stopMM.
inline float FrontApproachScale(float distanceMM, float stopMM, float slowdownMM) {
    if (distanceMM <= stopMM || slowdownMM <= stopMM) return 0.0f;
    if (distanceMM >= slowdownMM) return 1.0f;
    return (distanceMM - stopMM) / (slowdownMM - stopMM);
}

#endif
