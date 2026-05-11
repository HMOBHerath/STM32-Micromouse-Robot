#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// --- Motor Pins (IN1/IN2 Dual Control + PWM) ---
// Left Motor
#define MOTOR_L_IN1    PA4
#define MOTOR_L_IN2    PA5
#define MOTOR_L_PWM    PA6

// Right Motor
#define MOTOR_R_IN1    PB13
#define MOTOR_R_IN2    PB12
#define MOTOR_R_PWM    PB14

// Standby Pin
#define MOTOR_STBY     PA7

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
#define OLED_SDA       PB7
#define OLED_SCL       PB6

// --- Robot Geometry ---
#define WHEEL_BASE_MM 80.0f   // Distance between left and right wheels (mm)

// --- Encoder Resolution (ticks per revolution) ---
// These might be different for each motor due to gear ratios
#define TICKS_PER_REV_LEFT   357   // Left motor encoder ticks per revolution
#define TICKS_PER_REV_RIGHT  355   // Right motor encoder ticks per revolution
// UPDATE THESE VALUES if your encoders have different resolutions!

#define TOF_SDA_PIN  PB3// Change to your actual secondary SDA pin
#define TOF_SCL_PIN  PB10 // Change to your actual secondary SCL pin

// --- ToF XSHUT Pins ---
#define XSHUT_FRONT PA3
#define XSHUT_LEFT  PB9
#define XSHUT_RIGHT PA2

// --- New ToF Addresses ---
#define TOF_ADDR_FRONT 0x30
#define TOF_ADDR_LEFT  0x31
#define TOF_ADDR_RIGHT 0x32

#endif // CONFIG_H