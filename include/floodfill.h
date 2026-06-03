#ifndef FLOODFILL_H
#define FLOODFILL_H

#include <Arduino.h>

// ==========================================
// 🗺️ MAZE CONFIGURATION
// ==========================================
#define MAZE_SIZE 5
#define TARGET_X 2
#define TARGET_Y 2

// ==========================================
// 🧭 DIRECTION DEFINITIONS
// ==========================================
#define DIR_NORTH 0
#define DIR_EAST  1
#define DIR_SOUTH 2
#define DIR_WEST  3

// ==========================================
// 🧱 WALL BITMASK DEFINITIONS
// ==========================================
#define WALL_NORTH 0b00000001
#define WALL_EAST  0b00000010
#define WALL_SOUTH 0b00000100
#define WALL_WEST  0b00001000

// ==========================================
// 📊 GLOBAL MAZE DATA (defined in floodfill.cpp)
// ==========================================
extern uint8_t distances[MAZE_SIZE][MAZE_SIZE];
extern uint8_t walls[MAZE_SIZE][MAZE_SIZE];

// ==========================================
// 🔧 BFS QUEUE CELL STRUCT
// ==========================================
struct Cell {
    uint8_t x;
    uint8_t y;
};

// ==========================================
// 📌 FUNCTION PROTOTYPES
// ==========================================

// Initialize the maze: set boundary walls, clear internal walls, calculate initial distances
void FloodFill_Init();

// Update wall data for the current cell based on ToF sensor readings and robot heading
void FloodFill_UpdateWalls(uint8_t currentX, uint8_t currentY, uint8_t heading, bool wallFront, bool wallLeft, bool wallRight);

// Recalculate all flood distances via BFS from the target cell
void FloodFill_CalculateDistances();

// Find the best neighbor cell to move to from (currentX, currentY).
// Writes the result into nextX, nextY. Returns true if a valid move exists.
bool FloodFill_GetNextCell(uint8_t currentX, uint8_t currentY, uint8_t &nextX, uint8_t &nextY);

// Check if the given position is the goal cell
bool FloodFill_IsGoalReached(uint8_t x, uint8_t y);

#endif