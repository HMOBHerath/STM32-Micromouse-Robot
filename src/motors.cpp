#include "motors.h"
#include "config.h"

void Motors_Init(void) {
    pinMode(MOTOR_L_DIR, OUTPUT);
    pinMode(MOTOR_R_DIR, OUTPUT);
    pinMode(MOTOR_L_PWM, OUTPUT);
    pinMode(MOTOR_R_PWM, OUTPUT);
    Motors_StopAll();
}

void Motor_SetLeftSpeed(int16_t speed) {
    if (speed >= 0) {
        digitalWrite(MOTOR_L_DIR, HIGH); // Forward
        analogWrite(MOTOR_L_PWM, speed);
    } else {
        digitalWrite(MOTOR_L_DIR, LOW);  // Reverse
        analogWrite(MOTOR_L_PWM, -speed); 
    }
}

void Motor_SetRightSpeed(int16_t speed) {
    if (speed >= 0) {
        digitalWrite(MOTOR_R_DIR, HIGH);
        analogWrite(MOTOR_R_PWM, speed);
    } else {
        digitalWrite(MOTOR_R_DIR, LOW);
        analogWrite(MOTOR_R_PWM, -speed);
    }
}

void Motors_StopAll(void) {
    analogWrite(MOTOR_L_PWM, 0);
    analogWrite(MOTOR_R_PWM, 0);
}