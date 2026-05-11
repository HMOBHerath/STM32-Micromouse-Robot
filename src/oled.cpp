#include "oled.h"
#include "config.h"
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// Create the OLED object
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

void OLED_Init() {
  // ======================================================
  // STM32 Blackpill I2C1 Setup
  // ======================================================
  Wire.setSDA(OLED_SDA);
  Wire.setSCL(OLED_SCL);
  Wire.begin();
  Wire.setClock(400000); // 400kHz fast mode
  delay(100);

  // Initialize the OLED at the configured I2C address
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("OLED allocation failed");
    while (1); // Stop if OLED not found
  }

  display.clearDisplay();
  display.display();
}

// ======================================================
// PRINT ONLY TOF DATA
// ======================================================
void OLED_PrintToFTelemetry(uint16_t front, uint16_t left, uint16_t right) {
  display.clearDisplay();
  display.setCursor(0, 0);
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  
  display.println("--- SENSOR DATA ---");
  
  // Front Sensor
  display.print("FRONT: ");
  if(front > 8000) display.println("OUT OF RANGE");
  else { display.print(front); display.println(" mm"); }

  // Left Sensor
  display.print("LEFT : ");
  if(left > 8000) display.println("OUT OF RANGE");
  else { display.print(left); display.println(" mm"); }

  // Right Sensor
  display.print("RIGHT: ");
  if(right > 8000) display.println("OUT OF RANGE");
  else { display.print(right); display.println(" mm"); }

  display.display();
}