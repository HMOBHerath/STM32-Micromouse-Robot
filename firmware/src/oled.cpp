#include "oled.h"
#include "config.h" // Ensure this contains your OLED_SDA, OLED_SCL, SCREEN_WIDTH, etc.
#include "floodfill.h"
#include "tof.h"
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

// INF means a successful no-target response; errors must not look like open space.
void OLED_PrintFrontStatus(uint8_t robotX, uint8_t robotY, const char* status,
                          uint16_t frontMM, bool frontValid, bool frontRecent) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(status);
  display.setCursor(0, 16);
  display.print("Cell: ");
  display.print(robotX);
  display.print(",");
  display.print(robotY);
  display.setCursor(0, 32);
  display.print("Front: ");
  if (!frontValid) display.print("ERROR");
  else if (!frontRecent) display.print("STALE");
  else if (frontMM >= TOF_TIMEOUT_MM) display.print("INF");
  else {
    display.print(frontMM);
    display.print(" mm");
  }
  display.setCursor(0, 48);
  display.print("Infinity: ");
  if (!frontValid || !frontRecent) display.print("?");
  else display.print(frontMM >= TOF_TIMEOUT_MM ? "YES" : "NO");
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

// Display TOF reading time in microseconds
void OLED_PrintTOFTime(uint32_t timeUs) {
  display.clearDisplay();
  display.setCursor(0, 0);
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  
  display.println("TOF Time");
  display.println("");
  
  display.print(timeUs);
  display.println(" us");
  
  display.display();
}

// Display individual TOF sensor reading times
void OLED_PrintTOFSensorTimes(uint32_t timeFrontUs, uint32_t timeLeftUs, uint32_t timeRightUs) {
  display.clearDisplay();
  display.setCursor(0, 0);
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  
  display.println("--- TOF Sensor Times ---");
  display.println("");
  
  display.print("Front: ");
  display.print(timeFrontUs);
  display.println(" us");
  
  display.print("Left:  ");
  display.print(timeLeftUs);
  display.println(" us");
  
  display.print("Right: ");
  display.print(timeRightUs);
  display.println(" us");
  
  // Calculate and display total
  uint32_t totalTime = timeFrontUs + timeLeftUs + timeRightUs;
  display.println("");
  display.print("Total: ");
  display.print(totalTime);
  display.println(" us");
  
  display.display();
}

// 4. Readable real-time position screen for the 128x64 OLED
void OLED_PrintPosition(uint8_t robotX, uint8_t robotY, uint8_t heading, const char* status,
                        float distanceMM, int32_t leftTicks, int32_t rightTicks) {
  extern uint8_t distances[MAZE_SIZE][MAZE_SIZE];

  const char* dirNames[] = {"N", "E", "S", "W"};
  const char* arrows[] = {"^", ">", "v", "<"};

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(status);

  display.setCursor(76, 0);
  display.print("Dir:");
  if (heading < 4) {
    display.print(dirNames[heading]);
    display.print(" ");
    display.print(arrows[heading]);
  } else {
    display.print("?");
  }

  display.setTextSize(2);
  display.setCursor(0, 15);
  display.print("X:");
  display.print(robotX);

  display.setCursor(0, 37);
  display.print("Y:");
  display.print(robotY);

  display.setTextSize(1);
  display.setCursor(76, 18);
  display.print("Flood");
  display.setCursor(76, 30);
  if (robotX < MAZE_SIZE && robotY < MAZE_SIZE) {
    uint8_t val = distances[robotX][robotY];
    if (val == 255) display.print("INF");
    else display.print(val);
  } else {
    display.print("?");
  }

  display.setCursor(64, 42);
  display.print("mm:");
  display.print(distanceMM, 0);
  display.setCursor(0, 56);
  display.print("L:");
  display.print(leftTicks);
  display.setCursor(64, 56);
  display.print("R:");
  display.print(rightTicks);

  display.display();
}

// 4. Draw Visual Maze with Walls, Flood Values, and Robot Position
void OLED_PrintMaze(uint8_t robotX, uint8_t robotY, uint8_t heading) {
  // Access global maze data from floodfill.cpp (declared extern in floodfill.h)
  extern uint8_t walls[MAZE_SIZE][MAZE_SIZE];
  extern uint8_t distances[MAZE_SIZE][MAZE_SIZE];
  
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  
  // --- Maze Grid Layout ---
  // Scale the maze to fit the OLED for different maze sizes.
  const int CELL = (MAZE_SIZE <= 5) ? 12 : 3;
  const int OX = 1;   // Maze offset X
  const int OY = 1;   // Maze offset Y
  const int MSIZE = MAZE_SIZE;
  
  for (int cx = 0; cx < MSIZE; cx++) {
    for (int cy = 0; cy < MSIZE; cy++) {
      // Screen coords (Y flipped so North/+Y is UP on screen)
      int sx = OX + cx * CELL;
      int sy = OY + (MSIZE - 1 - cy) * CELL;
      
      // Draw walls as lines
      uint8_t w = walls[cx][cy];
      if (w & WALL_NORTH) display.drawLine(sx, sy, sx + CELL, sy, SSD1306_WHITE);             // NORTH (top)
      if (w & WALL_SOUTH) display.drawLine(sx, sy + CELL, sx + CELL, sy + CELL, SSD1306_WHITE); // SOUTH (bottom)
      if (w & WALL_WEST) display.drawLine(sx, sy, sx, sy + CELL, SSD1306_WHITE);             // WEST (left)
      if (w & WALL_EAST) display.drawLine(sx + CELL, sy, sx + CELL, sy + CELL, SSD1306_WHITE); // EAST (right)
      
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
  int robotRadius = (CELL >= 6) ? 3 : 1;
  display.fillCircle(rx, ry, robotRadius, SSD1306_INVERSE); // Inverted so it's visible on any background
  
  int targetSize = (CELL >= 6) ? (CELL - 3) : 1;
  for (int tgtX = GOAL_MIN_COORD; tgtX <= GOAL_MAX_COORD; tgtX++) {
    for (int tgtY = GOAL_MIN_COORD; tgtY <= GOAL_MAX_COORD; tgtY++) {
      int tgtSx = OX + tgtX * CELL + 1;
      int tgtSy = OY + (MSIZE - 1 - tgtY) * CELL + 1;
      display.drawRect(tgtSx, tgtSy, targetSize, targetSize, SSD1306_WHITE);
    }
  }
  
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
  display.print("Tgt:(");
  display.print(GOAL_MIN_COORD);
  display.print("-");
  display.print(GOAL_MAX_COORD);
  display.print(")");
  
  display.display();
}
