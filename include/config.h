#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// --- Motor Pins ---
#define MOTOR_L_PWM    PA8
#define MOTOR_R_PWM    PA9
#define MOTOR_L_DIR    PB12
#define MOTOR_R_DIR    PB13

// --- Encoder Pins ---
// Note: These must be pins that support external interrupts
#define ENC_L_A        PA0
#define ENC_L_B        PA1
#define ENC_R_A        PB4
#define ENC_R_B        PB5

// --- OLED Pins (I2C) ---
// Defining display properties.
#define SCREEN_WIDTH   128
#define SCREEN_HEIGHT  64
#define OLED_RESET     -1 // -1 if sharing Arduino reset pin
#define OLED_ADDR      0x3C

#endif // CONFIG_H