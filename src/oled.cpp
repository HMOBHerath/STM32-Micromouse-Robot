#include "oled.h"
#include "config.h"
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

void OLED_Init(void) {
    Wire.begin();
    if(!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
        for(;;); // Halt if OLED fails
    }
    display.clearDisplay();
    display.setTextSize(1);      
    display.setTextColor(SSD1306_WHITE); 
    display.display();
}

void OLED_PrintPIDTelemetry(float kp, float kd, float target, float speedL, float speedR, float pwmL, float pwmR) {
    display.clearDisplay();
    
    // --- ROW 1: Title ---
    display.setCursor(0, 0);
    display.println("--- PID Dashboard ---");
    
    // --- ROW 2: Tuning Constants ---
    display.setCursor(0, 12);
    display.print("Kp:"); display.print(kp, 2); 
    display.print(" Kd:"); display.println(kd, 2);
    
    // --- ROW 3: Target Speed ---
    display.setCursor(0, 24);
    display.print("Target Spd: "); display.println(target, 0);
    
    // --- ROW 4: Actual Speed ---
    display.setCursor(0, 40);
    display.print("Spd L:"); display.print(speedL, 0);
    display.print(" R:"); display.println(speedR, 0);
    
    // --- ROW 5: Motor Power (PWM) ---
    display.setCursor(0, 52);
    display.print("PWM L:"); display.print(pwmL, 0);
    display.print(" R:"); display.println(pwmR, 0);
    
    display.display();
}