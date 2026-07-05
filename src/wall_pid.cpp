#include "wall_pid.h"

// The 'static' keyword hides these from main.cpp so they don't clash!
static float internal_Kp = 0.0;
static float internal_Kd = 0.0;
static float prevWallError = 0.0;

const float TARGET_WALL_DIST = 60.0; 
const float MIN_VALID_WALL_DIST = 5.0;
const float MAX_TRACK_WALL_DIST = 160.0;
const float MAX_WALL_CORRECTION = 60.0;

void WallPID_Init(float kp, float kd) {
    internal_Kp = kp;
    internal_Kd = kd;
    prevWallError = 0.0;
}

float WallPID_Calculate(float lateralLeftMM, float lateralRightMM) {
    float error = 0.0;
    bool hasLeftWall = (lateralLeftMM > MIN_VALID_WALL_DIST && lateralLeftMM < MAX_TRACK_WALL_DIST);
    bool hasRightWall = (lateralRightMM > MIN_VALID_WALL_DIST && lateralRightMM < MAX_TRACK_WALL_DIST);

    if (hasLeftWall && hasRightWall) {
        error = (lateralLeftMM - lateralRightMM) / 2.0; 
    } else if (hasLeftWall) {
        error = lateralLeftMM - TARGET_WALL_DIST;
    } else if (hasRightWall) {
        error = TARGET_WALL_DIST - lateralRightMM;
    } else {
        prevWallError = 0.0;
        error = 0.0; 
    }

    // Use the internal variables here
    float pTerm = error * internal_Kp;
    float dTerm = (error - prevWallError) * internal_Kd;
    prevWallError = error;

    return constrain(pTerm + dTerm, -MAX_WALL_CORRECTION, MAX_WALL_CORRECTION);
}
