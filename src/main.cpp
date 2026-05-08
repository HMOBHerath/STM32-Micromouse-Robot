#include <Arduino.h>
#include "config.h"
#include "motors.h"
#include "encoders.h"
#include "pid.h"
#include "oled.h"

PID_Controller leftPID;
PID_Controller rightPID;

// ==========================================
// 🛠️ PID TUNING CONSTANTS
// ==========================================
float Kp = 1.0;
float Ki = 0.0;
float Kd = 0.1;
float targetSpeed = 30.0;      // Forward speed (ticks per PID interval)
float targetTurnSpeed = 15.0;  // Turn speed (slower for accuracy)

// ==========================================
// 📍 ODOMETRY & MAZE CONSTANTS
// ==========================================
const float WHEEL_CIRC_MM = 150.0;
const float CELL_SIZE_MM = 180.0;   // One cell = 180mm

// Turn geometry: arc each wheel must travel for a 90° pivot turn
const float TURN_90_MM = (PI * WHEEL_BASE_MM) / 4.0;
const int32_t TARGET_TURN_TICKS = (int32_t)((TURN_90_MM / WHEEL_CIRC_MM) * TICKS_PER_REV_LEFT);

// ==========================================
// 🎯 COMMAND SEQUENCE TABLE
// ==========================================
// Define the types of commands the robot can execute
enum CommandType {
    CMD_FORWARD,     // Move forward one cell (180mm)
    CMD_TURN_LEFT,   // Pivot left 90°
    CMD_TURN_RIGHT   // Pivot right 90°
};

// The full path the robot must follow:
// 3-forward, 1-right, 1-right, 2-forward, 1-left, 3-forward, 1-left, 1-left, 2-forward, 1-right, 1-forward
const CommandType commandSequence[] = {
    CMD_FORWARD, CMD_FORWARD,       // 2 forward
    CMD_TURN_RIGHT,CMD_FORWARD, CMD_TURN_RIGHT,              // 1 right +1 forward+ 1 right
    CMD_FORWARD, CMD_FORWARD,                    // 2 forward
    CMD_TURN_LEFT,                               // 1 left
    CMD_FORWARD, CMD_FORWARD, CMD_FORWARD,       // 3 forward
    CMD_TURN_LEFT, CMD_FORWARD, CMD_TURN_LEFT,                // 1 left + 1 left
    CMD_FORWARD, CMD_FORWARD,                    // 2 forward
    CMD_TURN_RIGHT,                              // 1 right
    CMD_FORWARD                                  // 1 forward
};

const int TOTAL_COMMANDS = sizeof(commandSequence) / sizeof(commandSequence[0]);
int currentCommandIndex = 0;

// ==========================================
// 🔄 STATE MACHINE (generic)
// ==========================================
enum RobotState {
    STATE_EXECUTING,   // Running the current command (forward or turn)
    STATE_PAUSING,     // 1-second pause between commands
    STATE_DONE         // All commands finished
};

RobotState currentState = STATE_EXECUTING;

// --- Odometry ---
float distanceTraveledInCell = 0.0;
int32_t accumulatedTurnTicksL = 0;
int32_t accumulatedTurnTicksR = 0;

// --- Timing ---
unsigned long lastPIDTime = 0;
unsigned long lastOLEDTime = 0;
unsigned long stateChangeTime = 0;
const int PID_INTERVAL = 30;
const int OLED_INTERVAL = 200;
const unsigned long PAUSE_DURATION = 1000; // 1-second pause between moves

// --- Encoder & Motor State ---
int32_t prevLeftTicks = 0;
int32_t prevRightTicks = 0;
float speedL = 0;
float speedR = 0;
float currentPwmL = 0;
float currentPwmR = 0;

// ==========================================
// 🔧 HELPER: Reset PID & motor state
// ==========================================
void resetMotorState() {
    Motors_StopAll();
    currentPwmL = 0;
    currentPwmR = 0;
    speedL = 0;
    speedR = 0;
    PID_Init(&leftPID, Kp, Ki, Kd);
    PID_Init(&rightPID, Kp, Ki, Kd);
    prevLeftTicks = Encoder_GetLeftTicks();
    prevRightTicks = Encoder_GetRightTicks();
}

// ==========================================
// 🔧 HELPER: Start executing the current command
// ==========================================
void startCurrentCommand() {
    resetMotorState();
    distanceTraveledInCell = 0.0;
    accumulatedTurnTicksL = 0;
    accumulatedTurnTicksR = 0;
    currentState = STATE_EXECUTING;
    stateChangeTime = millis();

    // Serial debug
    CommandType cmd = commandSequence[currentCommandIndex];
    Serial.print(">> Cmd ");
    Serial.print(currentCommandIndex + 1);
    Serial.print("/");
    Serial.print(TOTAL_COMMANDS);
    Serial.print(": ");
    if (cmd == CMD_FORWARD)     Serial.println("FORWARD");
    else if (cmd == CMD_TURN_LEFT)  Serial.println("TURN LEFT");
    else if (cmd == CMD_TURN_RIGHT) Serial.println("TURN RIGHT");
}

// ==========================================
// 🔧 HELPER: Get display label for current command
// ==========================================
const char* getCommandLabel() {
    if (currentCommandIndex >= TOTAL_COMMANDS) return "DONE!";
    switch (commandSequence[currentCommandIndex]) {
        case CMD_FORWARD:    return "FWD";
        case CMD_TURN_LEFT:  return "TRN L";
        case CMD_TURN_RIGHT: return "TRN R";
        default:             return "???";
    }
}

// ==========================================
// 🚀 SETUP
// ==========================================
void setup() {
    Motors_Init();
    Encoders_Init();

    Serial.begin(115200);
    delay(500);
    Serial.println("\n\n=== Micromouse: Sequence Run ===");
    Serial.print("Total commands: ");
    Serial.println(TOTAL_COMMANDS);

    OLED_Init();
    OLED_PrintStateTelemetry("READY", 0, (float)TOTAL_COMMANDS, 0, 0);

    PID_Init(&leftPID, Kp, Ki, Kd);
    PID_Init(&rightPID, Kp, Ki, Kd);

    // 3-second delay to place the mouse on the floor
    delay(3000);

    // Start the first command
    currentCommandIndex = 0;
    startCurrentCommand();
}

// ==========================================
// ♾️ MAIN LOOP
// ==========================================
void loop() {
    if (currentState == STATE_DONE) return;

    unsigned long currentMillis = millis();

    // =============================================
    // 1. PID LOOP (Every PID_INTERVAL ms)
    // =============================================
    if (currentMillis - lastPIDTime >= PID_INTERVAL) {
        lastPIDTime = currentMillis;

        // --- Read Encoders ---
        int32_t currentLeftTicks = Encoder_GetLeftTicks();
        int32_t currentRightTicks = Encoder_GetRightTicks();

        speedL = currentLeftTicks - prevLeftTicks;
        speedR = currentRightTicks - prevRightTicks;

        prevLeftTicks = currentLeftTicks;
        prevRightTicks = currentRightTicks;

        // =============================================
        // STATE: EXECUTING — Run the current command
        // =============================================
        if (currentState == STATE_EXECUTING) {
            CommandType cmd = commandSequence[currentCommandIndex];

            // ----- FORWARD -----
            if (cmd == CMD_FORWARD) {
                float mmMovedLeft = (speedL / TICKS_PER_REV_LEFT) * WHEEL_CIRC_MM;
                float mmMovedRight = (speedR / TICKS_PER_REV_RIGHT) * WHEEL_CIRC_MM;
                float mmMoved = (mmMovedLeft + mmMovedRight) / 2.0;
                distanceTraveledInCell += mmMoved;

                if (distanceTraveledInCell >= CELL_SIZE_MM) {
                    // Forward done → pause
                    resetMotorState();
                    currentState = STATE_PAUSING;
                    stateChangeTime = currentMillis;
                } else {
                    float pidOutL = PID_Calculate(&leftPID, targetSpeed, speedL);
                    float pidOutR = PID_Calculate(&rightPID, targetSpeed, speedR);

                    currentPwmL += pidOutL;
                    currentPwmR += pidOutR;

                    // Straight-line correction
                    float straightKp = 0.5;
                    float correction = straightKp * (speedL - speedR);
                    currentPwmL -= correction;
                    currentPwmR += correction;

                    currentPwmL = constrain(currentPwmL, -255, 255);
                    currentPwmR = constrain(currentPwmR, -255, 255);

                    Motor_SetLeftSpeed((int16_t)currentPwmL);
                    Motor_SetRightSpeed((int16_t)currentPwmR);
                }
            }

            // ----- TURN LEFT (left backward, right forward) -----
            else if (cmd == CMD_TURN_LEFT) {
                accumulatedTurnTicksL += abs((int)speedL);
                accumulatedTurnTicksR += abs((int)speedR);

                if (accumulatedTurnTicksL >= TARGET_TURN_TICKS || accumulatedTurnTicksR >= TARGET_TURN_TICKS) {
                    // Turn done → pause
                    resetMotorState();
                    currentState = STATE_PAUSING;
                    stateChangeTime = currentMillis;
                } else {
                    float pidOutL = PID_Calculate(&leftPID, -targetTurnSpeed, speedL);
                    float pidOutR = PID_Calculate(&rightPID, targetTurnSpeed, speedR);

                    currentPwmL += pidOutL;
                    currentPwmR += pidOutR;

                    currentPwmL = constrain(currentPwmL, -255, 255);
                    currentPwmR = constrain(currentPwmR, -255, 255);

                    Motor_SetLeftSpeed((int16_t)currentPwmL);
                    Motor_SetRightSpeed((int16_t)currentPwmR);
                }
            }

            // ----- TURN RIGHT (left forward, right backward) -----
            else if (cmd == CMD_TURN_RIGHT) {
                accumulatedTurnTicksL += abs((int)speedL);
                accumulatedTurnTicksR += abs((int)speedR);

                if (accumulatedTurnTicksL >= TARGET_TURN_TICKS || accumulatedTurnTicksR >= TARGET_TURN_TICKS) {
                    // Turn done → pause
                    resetMotorState();
                    currentState = STATE_PAUSING;
                    stateChangeTime = currentMillis;
                } else {
                    float pidOutL = PID_Calculate(&leftPID, targetTurnSpeed, speedL);
                    float pidOutR = PID_Calculate(&rightPID, -targetTurnSpeed, speedR);

                    currentPwmL += pidOutL;
                    currentPwmR += pidOutR;

                    currentPwmL = constrain(currentPwmL, -255, 255);
                    currentPwmR = constrain(currentPwmR, -255, 255);

                    Motor_SetLeftSpeed((int16_t)currentPwmL);
                    Motor_SetRightSpeed((int16_t)currentPwmR);
                }
            }
        }

        // =============================================
        // STATE: PAUSING — 1s pause, then next command
        // =============================================
        else if (currentState == STATE_PAUSING) {
            if (currentMillis - stateChangeTime >= PAUSE_DURATION) {
                currentCommandIndex++;

                if (currentCommandIndex >= TOTAL_COMMANDS) {
                    // All commands done!
                    resetMotorState();
                    currentState = STATE_DONE;
                    Serial.println(">> ALL COMMANDS COMPLETE!");
                } else {
                    // Start the next command
                    startCurrentCommand();
                }
            }
        }
    }

    // =============================================
    // 2. OLED TELEMETRY (Every 200ms)
    // =============================================
    if (currentMillis - lastOLEDTime >= OLED_INTERVAL) {
        lastOLEDTime = currentMillis;

        // Build a label like "FWD 3/17"
        char label[16];
        snprintf(label, sizeof(label), "%s %d/%d", getCommandLabel(), currentCommandIndex + 1, TOTAL_COMMANDS);

        switch (currentState) {
            case STATE_EXECUTING: {
                CommandType cmd = commandSequence[currentCommandIndex];
                if (cmd == CMD_FORWARD) {
                    OLED_PrintStateTelemetry(label, distanceTraveledInCell, CELL_SIZE_MM, speedL, speedR);
                } else {
                    OLED_PrintStateTelemetry(label, (float)accumulatedTurnTicksL, (float)TARGET_TURN_TICKS, speedL, speedR);
                }
                break;
            }
            case STATE_PAUSING:
                OLED_PrintStateTelemetry("PAUSE", (float)(currentMillis - stateChangeTime), (float)PAUSE_DURATION, 0, 0);
                break;
            case STATE_DONE:
                OLED_PrintStateTelemetry("DONE!", (float)TOTAL_COMMANDS, (float)TOTAL_COMMANDS, 0, 0);
                break;
        }
    }
}