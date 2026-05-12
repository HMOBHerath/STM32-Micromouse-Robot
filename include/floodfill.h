#ifndef FLOODFILL_H
#define FLOODFILL_H

#include <Arduino.h>

#define MAZE_SIZE 5
#define TARGET_X 2
#define TARGET_Y 2

#define DIR_NORTH 0
#define DIR_EAST  1
#define DIR_SOUTH 2
#define DIR_WEST  3

#define WALL_NORTH 0b00000001
#define WALL_EAST  0b00000010
#define WALL_SOUTH 0b00000100
#define WALL_WEST  0b00001000

struct Cell {
    uint8_t x;
    uint8_t y;
};

void FloodFill_Init();
void FloodFill_UpdateWalls(uint8_t currentX, uint8_t currentY, uint8_t heading, bool wallFront, bool wallLeft, bool wallRight);
void FloodFill_CalculateDistances();

#endif