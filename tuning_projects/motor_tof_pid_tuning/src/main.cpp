#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#include "motors.h"
#include "encoders.h"
#include "pid.h"
#include "tuning_config.h"
#include "tuning_display.h"
#if TUNING_USE_TOF
#include "tof.h"
#include "wall_pid.h"
#include "front_approach.h"
#endif

// Both projects contain their own copy of this runner and the hardware drivers.
// Only the combined project's tuning_config.h enables the ToF controller.
PID_Controller leftPID;
PID_Controller rightPID;
enum RunState { IDLE, COUNTDOWN, RUNNING, DONE, FAULT };
RunState currentState = IDLE;
const char* stopReason = "DIP1 OFF, then ON";
bool startArmed = false;
bool dipCandidate = false;
uint32_t dipCandidateSince = 0;
uint32_t countdownStartTime = 0;
uint32_t runStartTime = 0;
uint32_t runElapsedMs = 0;
uint32_t lastControlTime = 0;
uint32_t lastControlSampleTime = 0;
uint32_t actualMotorControlIntervalMs = 0;
uint32_t maxObservedControlLoopDelayMs = 0;
uint32_t lastLeftProgressMs = 0;
uint32_t lastRightProgressMs = 0;
int32_t prevLeftTicks = 0;
int32_t prevRightTicks = 0;
float speedLeftMMps = 0.0f;
float speedRightMMps = 0.0f;
float currentPwmL = 0.0f;
float currentPwmR = 0.0f;
float distanceTraveledInCell = 0.0f; // Total scripted distance; there is no maze state.
float desiredSpeedMMps = 0.0f;
float feedForwardPwm = 0.0f;
float speedPidTrimL = 0.0f;
float speedPidTrimR = 0.0f;
float encoderCorrection = 0.0f;
float wallError = 0.0f;
float wallCorrection = 0.0f;
bool leftWall = false;
bool rightWall = false;
bool displayDirty = true;
uint32_t lastDisplayTime = 0;
uint32_t lastTelemetryTime = 0;
char telemetryBuffer[512];
size_t telemetryLength = 0;
size_t telemetrySent = 0;

#if TUNING_USE_TOF
ToFSensorData tofData = {TOF_TIMEOUT_MM, TOF_TIMEOUT_MM, TOF_TIMEOUT_MM,
                        false, false, false, 0, 0, 0, 0};
bool sensorInitOk = false;
uint32_t lastToFTime = 0;
uint32_t tofReadExecutionTimeUs = 0;
#endif

const char* getStateLabel() {
    switch (currentState) {
        case COUNTDOWN: return "START IN 3s";
        case RUNNING: return "RUNNING";
        case DONE: return "DONE";
        case FAULT: return "STOPPED";
        default: return "IDLE";
    }
}

bool isActive() { return currentState == COUNTDOWN || currentState == RUNNING; }

// Keep the production profile, feed-forward and PWM slew equations.
float calculateForwardProfileSpeedMMps(float distanceMM) {
    float remainingMM = straightRunDistanceMM - distanceMM;
    float accelRatio = constrain(distanceMM / ACCEL_DISTANCE_MM, 0.0f, 1.0f);
    float brakeRatio = constrain(remainingMM / BRAKE_DISTANCE_MM, 0.0f, 1.0f);
    float profileRatio = min(accelRatio, brakeRatio);
    return constrain(minimumProfileSpeedMMps +
        (targetSpeedMMps - minimumProfileSpeedMMps) * profileRatio,
        minimumProfileSpeedMMps, targetSpeedMMps);
}

float calculateForwardFeedForwardPwm(float speed) {
    float ratio = (speed - minimumProfileSpeedMMps) /
                  (targetSpeedMMps - minimumProfileSpeedMMps);
    return baseForwardPwm + (targetForwardPwm - baseForwardPwm) * constrain(ratio, 0.0f, 1.0f);
}

float moveToward(float current, float target, float maximumStep) {
    if (target > current + maximumStep) return current + maximumStep;
    if (target < current - maximumStep) return current - maximumStep;
    return target;
}

struct Parameter { const char* name; float* value; float low; float high; };
Parameter parameters[] = {
    {"Kp", &Kp, 0.0f, 10.0f}, {"Ki", &Ki, 0.0f, 1.0f}, {"Kd", &Kd, 0.0f, 100.0f},
    {"targetSpeedMMps", &targetSpeedMMps, 1.0f, 1000.0f},
    {"minimumProfileSpeedMMps", &minimumProfileSpeedMMps, 1.0f, 1000.0f},
    {"straightEncoderKp", &straightEncoderKp, 0.0f, 10.0f},
    {"speedFilterAlpha", &speedFilterAlpha, 0.001f, 1.0f},
    {"minMovingPwmLeft", &minMovingPwmLeft, 0.0f, 255.0f},
    {"minMovingPwmRight", &minMovingPwmRight, 0.0f, 255.0f},
    {"baseForwardPwm", &baseForwardPwm, 0.0f, 255.0f},
    {"targetForwardPwm", &targetForwardPwm, 0.0f, 255.0f},
    {"maxSpeedPidTrimPwm", &maxSpeedPidTrimPwm, 0.0f, 255.0f},
    {"maxForwardPwmStep", &maxForwardPwmStep, 0.01f, 255.0f},
    {"straightRunDistanceMM", &straightRunDistanceMM, 20.0f, 3000.0f},
#if TUNING_USE_TOF
    {"wall_Kp", &wall_Kp, 0.0f, 10.0f}, {"wall_Kd", &wall_Kd, 0.0f, 100.0f},
#endif
};

bool parametersValid() {
    for (const Parameter &p : parameters) {
        if (!isfinite(*p.value) || *p.value < p.low || *p.value > p.high) return false;
    }
    return targetSpeedMMps > minimumProfileSpeedMMps && targetForwardPwm >= baseForwardPwm;
}

void stopRun(const char* reason, RunState result = FAULT) {
    Motors_StopAll();
    currentPwmL = currentPwmR = 0.0f;
    desiredSpeedMMps = 0.0f;
    if (currentState == RUNNING) runElapsedMs = millis() - runStartTime;
    if (currentState != result || strcmp(stopReason, reason) != 0) displayDirty = true;
    currentState = result;
    stopReason = reason;
    startArmed = false; // A fault never resumes by itself, including a recovered sensor.
}

void beginCountdown(uint32_t now) {
    if (!parametersValid()) { stopRun("BAD PARAMETERS"); return; }
#if TUNING_USE_TOF
    if (!sensorInitOk) { stopRun("TOF INIT FAILED"); return; }
#endif
    Motors_StopAll();
    currentState = COUNTDOWN;
    stopReason = "Clear straight path";
    countdownStartTime = now;
    displayDirty = true;
}

void serviceSwitches(uint32_t now) {
    bool dipOn = digitalRead(DIP_SWITCH_1_PIN) == LOW;
    bool emergencyStop = digitalRead(DIP_SWITCH_2_PIN) == LOW;
    // Stop without waiting for debounce. Starting always requires a stable edge.
    if (emergencyStop) {
        stopRun("DIP2 STOP");
        dipCandidate = dipOn;
        dipCandidateSince = now;
        return;
    }
    if (isActive() && !dipOn) stopRun("DIP1 OFF");
    if (dipOn != dipCandidate) { dipCandidate = dipOn; dipCandidateSince = now; }
    if (now - dipCandidateSince < DIP_DEBOUNCE_MS || isActive()) return;
    if (!dipOn) startArmed = true;
    else if (startArmed) { startArmed = false; beginCountdown(now); }
}

#if TUNING_USE_TOF
bool frontToFRecent(uint32_t now) {
    return tofData.lastValidFrontMs != 0 &&
           now - tofData.lastValidFrontMs <= FRONT_TOF_STALE_TIMEOUT_MS;
}

bool frontSafeToMove(uint32_t now) {
    if (!frontToFRecent(now)) { stopRun("FRONT TOF STALE"); return false; }
    if (tofData.frontMM <= EMERGENCY_FRONT_STOP_DISTANCE_MM) {
        stopRun("FRONT STOP"); return false;
    }
    return true;
}

void serviceToF(uint32_t now) {
    if (!sensorInitOk || now - lastToFTime < TOF_INTERVAL_MS) return;
    lastToFTime = now; // Skip missed slots; never run sensor catch-up loops.
    uint32_t startUs = micros();
    ToF_ReadDistances(tofData);
    tofReadExecutionTimeUs = micros() - startUs;
    // The original driver can block. Recheck interlocks before any further drive.
    serviceSwitches(millis());
    if (currentState == RUNNING) frontSafeToMove(millis());
}
#endif

void beginStraightRun(uint32_t now) {
#if TUNING_USE_TOF
    if (!frontSafeToMove(now)) return;
    WallPID_Init(wall_Kp, wall_Kd);
#endif
    Motors_StopAll();
    Encoders_Reset();
    PID_Init(&leftPID, Kp, Ki, Kd);
    PID_Init(&rightPID, Kp, Ki, Kd);
    prevLeftTicks = prevRightTicks = 0;
    speedLeftMMps = speedRightMMps = 0.0f;
    currentPwmL = currentPwmR = 0.0f;
    distanceTraveledInCell = 0.0f;
    desiredSpeedMMps = feedForwardPwm = speedPidTrimL = speedPidTrimR = 0.0f;
    encoderCorrection = wallError = wallCorrection = 0.0f;
    leftWall = rightWall = false;
    uint16_t front = UINT16_MAX, left = 0, right = 0;
#if TUNING_USE_TOF
    front = tofData.frontMM; left = tofData.leftMM; right = tofData.rightMM;
#endif
    // Paint the running screen once while braked, before starting the control clock.
    TuningDisplay_Update(TUNING_USE_TOF ? "MOTOR + TOF TUNE" : "MOTOR PID TUNE",
        "RUNNING", "STRAIGHT", 0.0f, straightRunDistanceMM, 0.0f, 0.0f, front, left, right);
    now = millis();
    runStartTime = lastControlTime = lastControlSampleTime = now;
    lastLeftProgressMs = lastRightProgressMs = now;
    runElapsedMs = actualMotorControlIntervalMs = maxObservedControlLoopDelayMs = 0;
    currentState = RUNNING;
    stopReason = "STRAIGHT";
    displayDirty = true;
}

void serviceMotorControl(uint32_t now) {
    if (currentState != RUNNING || now - lastControlTime < CONTROL_INTERVAL_MS) return;
    actualMotorControlIntervalMs = now - lastControlSampleTime;
    uint32_t delayMs = now - lastControlTime - CONTROL_INTERVAL_MS;
    maxObservedControlLoopDelayMs = max(maxObservedControlLoopDelayMs, delayMs);
    lastControlSampleTime = now;
    lastControlTime += CONTROL_INTERVAL_MS;
    if (now - lastControlTime >= CONTROL_INTERVAL_MS)
        lastControlTime += ((now - lastControlTime) / CONTROL_INTERVAL_MS) * CONTROL_INTERVAL_MS;
    float elapsedControlSeconds = actualMotorControlIntervalMs / 1000.0f;
    int32_t currentLeftTicks = Encoder_GetLeftTicks();
    int32_t currentRightTicks = Encoder_GetRightTicks();
    int32_t deltaLeft = currentLeftTicks - prevLeftTicks;
    int32_t deltaRight = currentRightTicks - prevRightTicks;
    float mmMovedLeft = ((float)deltaLeft / TICKS_PER_REV_LEFT) * WHEEL_CIRC_MM;
    float mmMovedRight = ((float)deltaRight / TICKS_PER_REV_RIGHT) * WHEEL_CIRC_MM;
    speedLeftMMps += speedFilterAlpha * (mmMovedLeft / elapsedControlSeconds - speedLeftMMps);
    speedRightMMps += speedFilterAlpha * (mmMovedRight / elapsedControlSeconds - speedRightMMps);
    prevLeftTicks = currentLeftTicks;
    prevRightTicks = currentRightTicks;
    // Signed odometry, just as in the original firmware. Never use abs() here.
    distanceTraveledInCell += (mmMovedLeft + mmMovedRight) / 2.0f;
    runElapsedMs = now - runStartTime;
    if (deltaLeft > 0) lastLeftProgressMs = now;
    if (deltaRight > 0) lastRightProgressMs = now;
    float distanceL = currentLeftTicks * WHEEL_CIRC_MM / TICKS_PER_REV_LEFT;
    float distanceR = currentRightTicks * WHEEL_CIRC_MM / TICKS_PER_REV_RIGHT;

    if (runElapsedMs >= MAX_RUN_TIME_MS) { stopRun("RUN TIMEOUT"); return; }
    if (distanceL < -ENCODER_WRONG_DIRECTION_MM || distanceR < -ENCODER_WRONG_DIRECTION_MM) {
        stopRun("ENCODER DIRECTION"); return;
    }
    if (now - lastLeftProgressMs >= ENCODER_STALL_TIMEOUT_MS ||
        now - lastRightProgressMs >= ENCODER_STALL_TIMEOUT_MS) {
        stopRun("ENCODER STALL"); return;
    }
    if (fabsf(distanceL - distanceR) > MAX_WHEEL_DISTANCE_DIFF_MM) {
        stopRun("WHEEL MISMATCH"); return;
    }
#if TUNING_USE_TOF
    if (!frontSafeToMove(now)) return;
#endif
    if (distanceTraveledInCell >= straightRunDistanceMM) {
        stopRun("DISTANCE REACHED", DONE); return;
    }

    desiredSpeedMMps = calculateForwardProfileSpeedMMps(distanceTraveledInCell);
    float frontApproachScale = 1.0f;
#if TUNING_USE_TOF
    frontApproachScale = FrontApproachScale(tofData.frontMM,
        EMERGENCY_FRONT_STOP_DISTANCE_MM, FRONT_SLOWDOWN_DISTANCE_MM);
    float frontSpeedLimitMMps = minimumProfileSpeedMMps +
        (targetSpeedMMps - minimumProfileSpeedMMps) * frontApproachScale;
    desiredSpeedMMps = min(desiredSpeedMMps, frontSpeedLimitMMps);
#endif
    feedForwardPwm = calculateForwardFeedForwardPwm(desiredSpeedMMps);
    speedPidTrimL = PID_Calculate(&leftPID, desiredSpeedMMps, speedLeftMMps);
    speedPidTrimR = PID_Calculate(&rightPID, desiredSpeedMMps, speedRightMMps);
    speedPidTrimL = constrain(speedPidTrimL, -maxSpeedPidTrimPwm, maxSpeedPidTrimPwm);
    speedPidTrimR = constrain(speedPidTrimR, -maxSpeedPidTrimPwm, maxSpeedPidTrimPwm);
    encoderCorrection = straightEncoderKp * (speedLeftMMps - speedRightMMps);
    wallCorrection = wallError = 0.0f;
#if TUNING_USE_TOF
    float lateralLeft = tofData.leftMM;
    float lateralRight = tofData.rightMM;
    leftWall = tofData.leftValid && lateralLeft > MIN_VALID_SIDE_TOF_MM &&
               lateralLeft < SIDE_WALL_DETECT_THRESHOLD_MM;
    rightWall = tofData.rightValid && lateralRight > MIN_VALID_SIDE_TOF_MM &&
                lateralRight < SIDE_WALL_DETECT_THRESHOLD_MM;
    if (leftWall && rightWall) wallError = (lateralLeft - lateralRight) / 2.0f;
    else if (leftWall) wallError = lateralLeft - SIDE_WALL_TARGET_DISTANCE_MM;
    else if (rightWall) wallError = SIDE_WALL_TARGET_DISTANCE_MM - lateralRight;
    if (leftWall || rightWall) wallCorrection = WallPID_CalculateFromError(wallError);
    else WallPID_Reset();
#endif
    float requestedPwmL = feedForwardPwm + speedPidTrimL - (encoderCorrection + wallCorrection);
    float requestedPwmR = feedForwardPwm + speedPidTrimR + (encoderCorrection + wallCorrection);
    requestedPwmL = constrain(requestedPwmL, minMovingPwmLeft, 255.0f);
    requestedPwmR = constrain(requestedPwmR, minMovingPwmRight, 255.0f);
    float frontPwmLimitL = minMovingPwmLeft + (255.0f - minMovingPwmLeft) * frontApproachScale;
    float frontPwmLimitR = minMovingPwmRight + (255.0f - minMovingPwmRight) * frontApproachScale;
    requestedPwmL = min(requestedPwmL, frontPwmLimitL);
    requestedPwmR = min(requestedPwmR, frontPwmLimitR);
    currentPwmL = moveToward(currentPwmL, requestedPwmL, maxForwardPwmStep);
    currentPwmR = moveToward(currentPwmR, requestedPwmR, maxForwardPwmStep);
    currentPwmL = min(currentPwmL, frontPwmLimitL);
    currentPwmR = min(currentPwmR, frontPwmLimitR);
    Motor_SetLeftSpeed((int16_t)currentPwmL);
    Motor_SetRightSpeed((int16_t)currentPwmR);
}

void flushTelemetryWhenStopped() {
    // Only command replies while stationary use a blocking write.
    if (telemetrySent < telemetryLength)
        Serial.write((const uint8_t*)telemetryBuffer + telemetrySent, telemetryLength - telemetrySent);
    telemetrySent = telemetryLength = 0;
}

void printHelp() {
    Serial.println("# DIP1 OFF for 100ms, then ON: start in 3s; OFF: stop; DIP2 ON: stop.");
    Serial.println("# Commands: show | set <exactVariableName> <value> | stop | help");
    Serial.println("# ! stops immediately without a newline. Other commands need a newline.");
    Serial.println("# show/set/help require a stopped robot. set changes RAM only; edit tuning_config.h to save.");
}

void printParameters() {
    for (const Parameter &p : parameters) {
        Serial.print("# "); Serial.print(p.name); Serial.print('='); Serial.println(*p.value, 6);
    }
}

void handleCommand(char* line) {
    char* command = strtok(line, " \t\r");
    if (!command) return;
    if (strcmp(command, "stop") == 0) { stopRun("SERIAL STOP"); return; }
    // Avoid both gain changes and blocking help output during the control loop.
    if (isActive()) return;
    flushTelemetryWhenStopped();
    if (strcmp(command, "help") == 0) { printHelp(); return; }
    if (strcmp(command, "show") == 0) { printParameters(); return; }
    if (strcmp(command, "set") != 0) { Serial.println("# ERROR: use help"); return; }
    char* name = strtok(nullptr, " \t\r");
    char* valueText = strtok(nullptr, " \t\r");
    char* extra = strtok(nullptr, " \t\r");
    if (!name || !valueText || extra) { Serial.println("# ERROR: set <name> <value>"); return; }
    char* end = nullptr;
    float value = strtof(valueText, &end);
    if (end == valueText || *end != '\0' || !isfinite(value)) {
        Serial.println("# ERROR: value must be a finite number"); return;
    }
    for (Parameter &p : parameters) {
        if (strcmp(name, p.name) != 0) continue;
        float previous = *p.value;
        *p.value = value;
        if (!parametersValid()) {
            *p.value = previous;
            Serial.println("# ERROR: out of range, speed target <= minimum, or target PWM < base PWM");
        } else {
            Serial.print("# SET "); Serial.print(name); Serial.print('='); Serial.println(value, 6);
            displayDirty = true;
        }
        return;
    }
    Serial.println("# ERROR: unknown variable; use show (names are case-sensitive)");
}

void serviceSerial() {
    static char line[96];
    static size_t used = 0;
    static bool overflow = false;
    // Bound work so a continuous stream cannot starve motor control.
    for (uint8_t count = 0; count < 32 && Serial.available(); ++count) {
        char c = (char)Serial.read();
        if (c == '!') { stopRun("SERIAL STOP"); used = 0; overflow = false; continue; }
        if (c == '\n' || c == '\r') {
            if (!overflow) { line[used] = '\0'; handleCommand(line); }
            used = 0; overflow = false;
        } else if (!overflow) {
            if (used < sizeof(line) - 1) line[used++] = c;
            else overflow = true; // Discard the whole oversized command.
        }
    }
}

void serviceTelemetry(uint32_t now) {
    if (telemetrySent < telemetryLength) {
        int available = Serial.availableForWrite();
        size_t count = available > 0 ? (size_t)available : 0;
        if (count > 32) count = 32;
        if (count > telemetryLength - telemetrySent) count = telemetryLength - telemetrySent;
        if (count) telemetrySent += Serial.write((const uint8_t*)telemetryBuffer + telemetrySent, count);
        return;
    }
    uint32_t interval = currentState == RUNNING ? TELEMETRY_INTERVAL_MS : IDLE_TELEMETRY_INTERVAL_MS;
    if (now - lastTelemetryTime < interval) return;
    lastTelemetryTime = now;
    unsigned front = 8190, left = 8190, right = 8190, validFlags = 0;
    uint32_t frontAgeMs = UINT32_MAX, tofUs = 0;
#if TUNING_USE_TOF
    front = tofData.frontMM; left = tofData.leftMM; right = tofData.rightMM;
    validFlags = (tofData.frontValid ? 1U : 0U) | (tofData.leftValid ? 2U : 0U) |
                 (tofData.rightValid ? 4U : 0U);
    if (tofData.lastValidFrontMs) frontAgeMs = now - tofData.lastValidFrontMs;
    tofUs = tofReadExecutionTimeUs;
#endif
    int length = snprintf(telemetryBuffer, sizeof(telemetryBuffer),
        "%lu,%s,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%ld,%ld,%u,%u,%u,%u,%u,%lu,%lu,%lu,%lu\n",
        (unsigned long)runElapsedMs, getStateLabel(), stopReason,
        (double)distanceTraveledInCell, (double)desiredSpeedMMps,
        (double)speedLeftMMps, (double)speedRightMMps, (double)currentPwmL, (double)currentPwmR,
        (double)feedForwardPwm, (double)speedPidTrimL, (double)speedPidTrimR,
        (double)encoderCorrection, (double)wallError, (double)wallCorrection,
        (long)prevLeftTicks, (long)prevRightTicks, front, left, right, validFlags,
        (leftWall ? 1U : 0U) | (rightWall ? 2U : 0U),
        (unsigned long)frontAgeMs, (unsigned long)actualMotorControlIntervalMs,
        (unsigned long)maxObservedControlLoopDelayMs, (unsigned long)tofUs);
    telemetryLength = length > 0 && (size_t)length < sizeof(telemetryBuffer) ? (size_t)length : 0;
    telemetrySent = 0;
}

void serviceDisplay(uint32_t now) {
    // A full OLED transfer would disturb the 1ms control period.
    // Keep the running screen during motion and refresh the result after stopping.
    if (currentState == RUNNING || (!displayDirty && now - lastDisplayTime < 500)) return;
    displayDirty = false;
    lastDisplayTime = now;
    uint16_t front = UINT16_MAX, left = 0, right = 0;
#if TUNING_USE_TOF
    front = tofData.frontValid ? tofData.frontMM : TOF_TIMEOUT_MM;
    left = tofData.leftValid ? tofData.leftMM : TOF_TIMEOUT_MM;
    right = tofData.rightValid ? tofData.rightMM : TOF_TIMEOUT_MM;
#endif
    TuningDisplay_Update(TUNING_USE_TOF ? "MOTOR + TOF TUNE" : "MOTOR PID TUNE",
        getStateLabel(), stopReason, distanceTraveledInCell, straightRunDistanceMM,
        speedLeftMMps, speedRightMMps, front, left, right);
}

void setup() {
    Motors_Init(); // Establish braking before peripheral initialization.
    Encoders_Init();
    pinMode(DIP_SWITCH_1_PIN, INPUT_PULLUP);
    pinMode(DIP_SWITCH_2_PIN, INPUT_PULLUP);
    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, HIGH);
    Serial.begin(115200); // UART1 PA9/PA10, explicitly selected in platformio.ini.
    TuningDisplay_Init();
#if TUNING_USE_TOF
    sensorInitOk = ToF_Init();
    lastToFTime = millis() - TOF_INTERVAL_MS;
    if (!sensorInitOk) stopRun("TOF INIT FAILED");
#endif
    // Starting with DIP1 ON must not launch the robot after an upload/reset.
    dipCandidate = digitalRead(DIP_SWITCH_1_PIN) == LOW;
    dipCandidateSince = millis();
    printHelp();
    printParameters();
    Serial.println("elapsed_ms,state,reason,distance_mm,desired_mmps,left_mmps,right_mmps,pwm_l,pwm_r,feedforward_pwm,pid_trim_l,pid_trim_r,encoder_correction,wall_error,wall_correction,ticks_l,ticks_r,front_mm,left_mm,right_mm,valid_flags,wall_flags,front_age_ms,control_dt_ms,max_control_delay_ms,tof_us");
}

void loop() {
    serviceSwitches(millis());
    serviceSerial();
    uint32_t now = millis();
    if (currentState == COUNTDOWN && now - countdownStartTime >= START_DELAY_MS)
        beginStraightRun(now);
    serviceMotorControl(millis());
#if TUNING_USE_TOF
    serviceToF(millis());
#endif
    serviceTelemetry(millis());
    serviceDisplay(millis());
    // PC13 is active LOW: blink while armed/counting down, solid during motion.
    bool ledOn = currentState == RUNNING ||
                 (currentState == COUNTDOWN && (millis() / 250U) % 2U == 0U);
    digitalWrite(STATUS_LED_PIN, ledOn ? LOW : HIGH);
}
