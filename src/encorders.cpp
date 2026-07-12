#include "encoders.h"
#include "config.h"

volatile int32_t leftTicks = 0;
volatile int32_t rightTicks = 0;

// Interrupt Service Routines (ISRs)
void leftEncoderISR() {
    // Read the B pin to determine direction
    if (digitalRead(ENC_L_A) == HIGH) {
        leftTicks++;
    } else {
        leftTicks--;
    }
}

void rightEncoderISR() {
    if (digitalRead(ENC_R_A) == HIGH) {
        rightTicks++;
    } else {
        rightTicks--;
    }
}

void Encoders_Init(void) {
    pinMode(ENC_L_A, INPUT_PULLUP);
    pinMode(ENC_L_B, INPUT_PULLUP);
    pinMode(ENC_R_A, INPUT_PULLUP);
    pinMode(ENC_R_B, INPUT_PULLUP);

    // Attach interrupts to the A channels
    attachInterrupt(digitalPinToInterrupt(ENC_L_B), leftEncoderISR, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC_R_B), rightEncoderISR, RISING);
}

int32_t Encoder_GetLeftTicks(void) {
    // Briefly disable interrupts while reading to prevent data corruption
    noInterrupts(); 
    int32_t ticks = leftTicks;
    interrupts();
    return ticks;
}

int32_t Encoder_GetRightTicks(void) {
    noInterrupts();
    int32_t ticks = rightTicks;
    interrupts();
    return ticks;
}

void Encoders_Reset(void) {
    noInterrupts();
    leftTicks = 0;
    rightTicks = 0;
    interrupts();
}