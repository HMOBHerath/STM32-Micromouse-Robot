#pragma once

// Standalone motor/encoder plus ToF wall-following tuning. This header is included only by main.cpp.
#define TUNING_USE_TOF 1

// Names, starting values and units match the original firmware/src/main.cpp.
float Kp = 1.0f;
float Ki = 0.0f;
float Kd = 0.0f;
float targetSpeedMMps = 280.0f;
float minimumProfileSpeedMMps = 80.0f;
float straightEncoderKp = 0.003f;
float speedFilterAlpha = 0.10f;
float minMovingPwmLeft = 60.0f;
float minMovingPwmRight = 60.0f;
float baseForwardPwm = 80.0f;
float targetForwardPwm = 180.0f;
float maxSpeedPidTrimPwm = 18.0f;
float maxForwardPwmStep = 5.0f;

const float WHEEL_CIRC_MM = 103.673f;
const float CELL_SIZE_MM = 192.0f;
const float CELL_COMPLETION_TOLERANCE_MM = 5.0f;
const float CELL_COMPLETION_DISTANCE_MM = CELL_SIZE_MM - CELL_COMPLETION_TOLERANCE_MM;
const float ACCEL_DISTANCE_MM = 30.0f;
const float BRAKE_DISTANCE_MM = 60.0f;
const uint32_t CONTROL_INTERVAL_MS = 1;

// Hardcoded straight motion: 3 cell pitches, stopping 5 mm short = 571 mm.
// No turns or automatic repeats. For a single cell use CELL_COMPLETION_DISTANCE_MM.
float straightRunDistanceMM = 3.0f * CELL_SIZE_MM - CELL_COMPLETION_TOLERANCE_MM;
const uint32_t START_DELAY_MS = 3000;
const uint32_t DIP_DEBOUNCE_MS = 100;
const uint32_t MAX_RUN_TIME_MS = 15000;
const uint32_t ENCODER_STALL_TIMEOUT_MS = 600;
const float ENCODER_WRONG_DIRECTION_MM = 5.0f;
const float MAX_WHEEL_DISTANCE_DIFF_MM = 90.0f;
const uint32_t TELEMETRY_INTERVAL_MS = 50;
const uint32_t IDLE_TELEMETRY_INTERVAL_MS = 500;


// Names, values, sensor geometry and controller cadence match production.
// The wall controller is PD: the original firmware has no wall_Ki.
float wall_Kp = 0.6f;
float wall_Kd = 0.08f;
const uint16_t EMERGENCY_FRONT_STOP_DISTANCE_MM = 60;
const uint16_t FRONT_SLOWDOWN_DISTANCE_MM = 180;
const float SIDE_WALL_DETECT_THRESHOLD_MM = 120.0f;
const float SIDE_WALL_TARGET_DISTANCE_MM = 55.5f;
const float MIN_VALID_SIDE_TOF_MM = 5.0f;
const uint32_t FRONT_TOF_STALE_TIMEOUT_MS = 200;
const uint32_t TOF_INTERVAL_MS = 20;
static_assert(FRONT_SLOWDOWN_DISTANCE_MM > EMERGENCY_FRONT_STOP_DISTANCE_MM,
              "Front slowdown must start before stop distance");
