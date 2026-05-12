#include "wall_pid.h"

// The 'static' keyword hides these from main.cpp so they don't clash!
static float internal_Kp = 0.0;
static float internal_Kd = 0.0;
static float prevWallError = 0.0;

const float TARGET_WALL_DIST = 35.0; 
const float WALL_THRESHOLD = 70.0; 

void WallPID_Init(float kp, float kd) {
    internal_Kp = kp;
    internal_Kd = kd;
    prevWallError = 0.0;
}

float WallPID_Calculate(float lateralLeftMM, float lateralRightMM) {
    float error = 0.0;
    bool hasLeftWall = (lateralLeftMM < WALL_THRESHOLD);
    bool hasRightWall = (lateralRightMM < WALL_THRESHOLD);

    if (hasLeftWall && hasRightWall) {
        // FIXED: Divide by 2.0 to match the scale of the single-wall calculations
        error = ((lateralLeftMM + 6.0) - lateralRightMM) / 2.0; 
    } else if (hasLeftWall) {
        error = lateralLeftMM - TARGET_WALL_DIST;
    } else if (hasRightWall) {
        error = TARGET_WALL_DIST - lateralRightMM;
    } else {
        error = 0.0; 
    }

    // Use the internal variables here
    float pTerm = error * internal_Kp;
    float dTerm = (error - prevWallError) * internal_Kd;
    prevWallError = error;

    return pTerm + dTerm;
}