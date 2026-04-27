#include "oled.h"
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

// Create the OLED object
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

void OLED_Init() {
  // ======================================================
  // STM32 Blackpill I2C1 Setup
  // ======================================================
  Wire.setSDA(PB7);
  Wire.setSCL(PB6);
  Wire.begin();
  Wire.setClock(400000); // 400kHz fast mode
  delay(100);

  // Initialize the OLED at address 0x3C
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED allocation failed");
    while (1); // Stop if OLED not found
  }
    display.clearDisplay();
}

void OLED_PrintPIDTelemetry(float Kp, float Kd, float targetSpeed, float speedL, float speedR, float pwmL, float pwmR, float distance, bool isMoving) {
 // Define our custom line height
  // Size 1 text is 8px tall. Let's add a 4px gap, making the total jump 12px.
  int lineHeight = 12; 
  int yPos = 0; // Start at the very top (Y=0)

  // --- Line 1 ---
  display.setCursor(0, yPos); 
  display.print("Tg:"); display.print(targetSpeed, 0);
  display.print(" P:"); display.print(Kp, 1);
  display.print(" D:"); display.print(Kd, 1);
  // Notice we use print() at the end, NOT println()

  // --- Line 2 ---
  yPos += lineHeight; // Move down by 12 pixels
  display.setCursor(0, yPos); 
  display.print("Spd L:"); display.print(speedL, 0);
  display.print("  R:"); display.print(speedR, 0);

  // --- Line 3 ---
  yPos += lineHeight; // Move down by 12 pixels
  display.setCursor(0, yPos);
  display.print("Pwm L:"); display.print(pwmL, 0);
  display.print("  R:"); display.print(pwmR, 0);

  // --- Line 4 ---
  yPos += lineHeight; // Move down by 12 pixels
  display.setCursor(0, yPos);
  display.print("Dist: "); 
  display.print(distance, 1); 
  display.print(" mm");

  // --- Line 5 ---
  yPos += lineHeight; // Move down by 12 pixels
  display.setCursor(0, yPos);
  display.print("State: ");
  if (isMoving) {
    display.setTextColor(BLACK, WHITE); 
    display.print("MOVING");
    display.setTextColor(WHITE); 
  } else {
    display.print("STOPPED");
  }

  // Push all the drawing to the screen
  display.display();
}