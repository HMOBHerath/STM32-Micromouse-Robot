#include "wall_pid.h"

// The 'static' keyword hides these from main.cpp so they don't clash!
static float internal_Kp = 0.0;
static float internal_Kd = 0.0;
static float prevWallError = 0.0;

const float MAX_WALL_CORRECTION = 20.0;

void WallPID_Init(float kp, float kd) {
    internal_Kp = kp;
    internal_Kd = kd;
    prevWallError = 0.0;
}

void WallPID_Reset() {
    prevWallError = 0.0;
}

float WallPID_CalculateFromError(float error) {
    float pTerm = error * internal_Kp;
    float dTerm = (error - prevWallError) * internal_Kd;
    prevWallError = error;

    return constrain(pTerm + dTerm, -MAX_WALL_CORRECTION, MAX_WALL_CORRECTION);
}
