#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// Each DIP switch connects its GPIO to GND when ON (active LOW).
#define DIP_SWITCH_1_PIN PB1
#define DIP_SWITCH_2_PIN PB15
#define STATUS_LED_PIN PC13  // F411 Black Pill onboard LED

// --- Motor Pins (IN1/IN2 Dual Control + PWM) ---
// Left Motor
#define MOTOR_L_IN1    PA5
#define MOTOR_L_IN2    PA4
#define MOTOR_L_PWM    PA6

// Right Motor
#define MOTOR_R_IN1    PB12
#define MOTOR_R_IN2    PB13
#define MOTOR_R_PWM    PB14

// Standby Pin
#define MOTOR_STBY     PA7

// Run motor PWM above the audible range and reduce low-frequency torque ripple.
#define MOTOR_PWM_FREQUENCY_HZ 20000U

// --- Encoder Pins ---
// Note: These must be pins that support external interrupts
#define ENC_L_A        PA1
#define ENC_L_B        PA0
#define ENC_R_A        PB5
#define ENC_R_B        PB4

// --- OLED Pins (I2C) ---
// Defining display properties.
#define SCREEN_WIDTH   128
#define SCREEN_HEIGHT  64
#define OLED_RESET     -1 // -1 if sharing Arduino reset pin
#define OLED_ADDR      0x3C
#define OLED_SDA       PB7
#define OLED_SCL       PB6

// --- Robot Geometry ---
#define WHEEL_BASE_MM 75.5   // Distance between left and right wheels (mm)

// --- Encoder Resolution (ticks per revolution) ---
// These might be different for each motor due to gear ratios
#define TICKS_PER_REV_LEFT   202 // Left motor encoder ticks per revolution
#define TICKS_PER_REV_RIGHT  205   // Right motor encoder ticks per revolution
// UPDATE THESE VALUES if your encoders have different resolutions!

#define TOF_SDA_PIN  PB3// Change to your actual secondary SDA pin
#define TOF_SCL_PIN  PB10 // Change to your actual secondary SCL pin

// --- ToF XSHUT Pins ---
#define XSHUT_FRONT PB9
#define XSHUT_LEFT  PA3
#define XSHUT_RIGHT PA2

// --- New ToF Addresses ---
#define TOF_ADDR_FRONT 0x30
#define TOF_ADDR_LEFT  0x32
#define TOF_ADDR_RIGHT 0x31

// --- ToF Timing ---
// VL53L0X practical fast mode for micromouse wall sensing.
#define TOF_TIMING_BUDGET_US          20000
#define TOF_INTERMEASUREMENT_PERIOD_MS 20

#endif // CONFIG_H
