#include "oled.h"
#include "config.h" // Ensure this contains your OLED_SDA, OLED_SCL, SCREEN_WIDTH, etc.
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// 1. Actually Create the OLED object (This fixes the 'display' error)
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// 2. Initialize the OLED (This fixes the 'OLED_Init()' error)
void OLED_Init() {
  // STM32 Blackpill I2C1 Setup
  Wire.setSDA(OLED_SDA);
  Wire.setSCL(OLED_SCL);
  Wire.begin();
  Wire.setClock(400000); // 400kHz fast mode
  delay(100);

  // Initialize the OLED at the configured I2C address
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    // If you don't have Serial running, this will just lock up the board if the OLED is unplugged
    while (1); 
  }

  display.clearDisplay();
  display.display();
}

// 3. Print the Data
void OLED_PrintToFTelemetry(uint16_t front, uint16_t left, uint16_t right) {
  // The straight-line threshold for a wall
  const float WALL_THRESHOLD = 120.0; 

  display.clearDisplay();
  display.setCursor(0, 0);
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  
  display.println("--- RAW SENSOR DATA ---");
  display.println(""); 
  
  // --- FRONT SENSOR (Straight) ---
  display.print("F: ");
  if(front > 8000) display.print("OUT ");
  else { display.print(front); display.print("mm "); }
  
  if(front < WALL_THRESHOLD) display.println("[WALL]"); 
  else display.println("[OPEN]");

  // --- LEFT SENSOR (45 Degrees) ---
  display.print("L: ");
  if(left > 8000) display.print("OUT ");
  else { display.print(left); display.print("mm "); }
  
  // Apply 0.707 trig math to determine if the raw reading counts as a wall
  if((left * 0.707) < WALL_THRESHOLD) display.println("[WALL]"); 
  else display.println("[OPEN]");

  // --- RIGHT SENSOR (45 Degrees) ---
  display.print("R: ");
  if(right > 8000) display.print("OUT ");
  else { display.print(right); display.print("mm "); }
  
  // Apply 0.707 trig math to determine if the raw reading counts as a wall
  if((right * 0.707) < WALL_THRESHOLD) display.println("[WALL]"); 
  else display.println("[OPEN]");

  display.display();
}