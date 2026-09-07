#include "motors.h"
#include "config.h"

void Motors_Init(void) {
    analogWriteFrequency(MOTOR_PWM_FREQUENCY_HZ);

    // Initialize direction control pins
    pinMode(MOTOR_L_IN1, OUTPUT);
    pinMode(MOTOR_L_IN2, OUTPUT);
    pinMode(MOTOR_R_IN1, OUTPUT);
    pinMode(MOTOR_R_IN2, OUTPUT);
    
    // Initialize PWM pins
    pinMode(MOTOR_L_PWM, OUTPUT);
    pinMode(MOTOR_R_PWM, OUTPUT);
    
    // Initialize standby pin
    pinMode(MOTOR_STBY, OUTPUT);
    digitalWrite(MOTOR_STBY, HIGH); // Enable motors
    
    Motors_StopAll();
}

void Motor_SetLeftSpeed(int16_t speed) {
    // Constrain speed to valid range
    speed = constrain(speed, -255, 255);
    
    if (speed >= 0) {
        // Forward: IN1=HIGH, IN2=LOW
        digitalWrite(MOTOR_L_IN1, HIGH);
        digitalWrite(MOTOR_L_IN2, LOW);
        analogWrite(MOTOR_L_PWM, speed);
    } else {
        // Reverse: IN1=LOW, IN2=HIGH
        digitalWrite(MOTOR_L_IN1, LOW);
        digitalWrite(MOTOR_L_IN2, HIGH);
        analogWrite(MOTOR_L_PWM, -speed);
    }
}

void Motor_SetRightSpeed(int16_t speed) {
    // Constrain speed to valid range
    speed = constrain(speed, -255, 255);
    
    if (speed >= 0) {
        // Forward: IN1=HIGH, IN2=LOW
        digitalWrite(MOTOR_R_IN1, HIGH);
        digitalWrite(MOTOR_R_IN2, LOW);
        analogWrite(MOTOR_R_PWM, speed);
    } else {
        // Reverse: IN1=LOW, IN2=HIGH
        digitalWrite(MOTOR_R_IN1, LOW);
        digitalWrite(MOTOR_R_IN2, HIGH);
        analogWrite(MOTOR_R_PWM, -speed);
    }
}

void Motors_StopAll(void) {
    // Remove drive before changing direction inputs.
    analogWrite(MOTOR_L_PWM, 0);
    analogWrite(MOTOR_R_PWM, 0);

    // TB6612FNG short brake: IN1=IN2=HIGH, STBY=HIGH (PWM may be HIGH or LOW).
    // Keep this brake applied until a new motor command arrives.
    digitalWrite(MOTOR_L_IN1, HIGH);
    digitalWrite(MOTOR_L_IN2, HIGH);
    digitalWrite(MOTOR_R_IN1, HIGH);
    digitalWrite(MOTOR_R_IN2, HIGH);
    digitalWrite(MOTOR_STBY, HIGH);
}
