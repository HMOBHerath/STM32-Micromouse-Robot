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
  display.print("R: ");
  if(left > 8000) display.print("OUT ");
  else { display.print(left); display.print("mm "); }
  
  // Raw reading - no trig correction needed
  if((left) < WALL_THRESHOLD) display.println("[WALL]"); 
  else display.println("[OPEN]");

  // --- RIGHT SENSOR (45 Degrees) ---
  display.print("L: ");
  if(right> 8000) display.print("OUT ");
  else { display.print(right); display.print("mm "); }
  
  // Raw reading - no trig correction needed
  if(right< WALL_THRESHOLD) display.println("[WALL]"); 
  else display.println("[OPEN]");

  display.display();
}

// 4. Draw Visual Maze with Walls, Flood Values, and Robot Position
void OLED_PrintMaze(uint8_t robotX, uint8_t robotY, uint8_t heading) {
  // Access global maze data from floodfill.cpp (declared extern in floodfill.h)
  extern uint8_t walls[5][5];
  extern uint8_t distances[5][5];
  
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  
  // --- Maze Grid Layout ---
  // 5x5 maze, 12px per cell = 60px. Fits on left side of 128x64 OLED.
  const int CELL = 12;
  const int OX = 1;   // Maze offset X
  const int OY = 1;   // Maze offset Y
  const int MSIZE = 5;
  
  for (int cx = 0; cx < MSIZE; cx++) {
    for (int cy = 0; cy < MSIZE; cy++) {
      // Screen coords (Y flipped so North/+Y is UP on screen)
      int sx = OX + cx * CELL;
      int sy = OY + (MSIZE - 1 - cy) * CELL;
      
      // Draw walls as lines
      uint8_t w = walls[cx][cy];
      if (w & 0x01) display.drawLine(sx, sy, sx + CELL, sy, SSD1306_WHITE);             // NORTH (top)
      if (w & 0x04) display.drawLine(sx, sy + CELL, sx + CELL, sy + CELL, SSD1306_WHITE); // SOUTH (bottom)
      if (w & 0x08) display.drawLine(sx, sy, sx, sy + CELL, SSD1306_WHITE);             // WEST (left)
      if (w & 0x02) display.drawLine(sx + CELL, sy, sx + CELL, sy + CELL, SSD1306_WHITE); // EAST (right)
      
      // Draw flood distance value inside cell (skip 255/unreachable)
      uint8_t d = distances[cx][cy];
      if (d < 255) {
        // Center the number in the cell
        int tx = sx + 3;
        int ty = sy + 2;
        if (d >= 10) tx = sx + 1; // Shift left for 2-digit numbers
        display.setCursor(tx, ty);
        display.print(d);
      }
    }
  }
  
  // --- Draw Robot Position (filled circle) ---
  int rx = OX + robotX * CELL + CELL / 2;
  int ry = OY + (MSIZE - 1 - robotY) * CELL + CELL / 2;
  display.fillCircle(rx, ry, 3, SSD1306_INVERSE); // Inverted so it's visible on any background
  
  // --- Draw Target Cell (hollow square) ---
  int tgtSx = OX + 2 * CELL + 2;  // TARGET_X=2
  int tgtSy = OY + (MSIZE - 1 - 2) * CELL + 2;  // TARGET_Y=2
  display.drawRect(tgtSx, tgtSy, CELL - 3, CELL - 3, SSD1306_WHITE);
  
  // --- Right Panel: Text Info ---
  int panelX = 66;
  
  display.setCursor(panelX, 0);
  display.print("MAZE SOLVE");
  
  display.setCursor(panelX, 12);
  display.print("Pos:(");
  display.print(robotX);
  display.print(",");
  display.print(robotY);
  display.print(")");
  
  display.setCursor(panelX, 24);
  display.print("Dir: ");
  const char* dirNames[] = {"N", "E", "S", "W"};
  if (heading < 4) display.print(dirNames[heading]);
  else display.print("?");
  
  // Show heading arrow
  display.setCursor(panelX + 36, 24);
  const char* arrows[] = {"^", ">", "v", "<"};
  if (heading < 4) display.print(arrows[heading]);
  
  display.setCursor(panelX, 36);
  display.print("Val: ");
  uint8_t val = distances[robotX][robotY];
  if (val == 255) display.print("INF");
  else display.print(val);
  
  display.setCursor(panelX, 48);
  display.print("Tgt:(2,2)");
  
  display.display();
}