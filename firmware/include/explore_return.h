#pragma once
#include "floodfill.h"

// Total cell crossings allowed for exploration on the return leg.
constexpr uint16_t RETURN_EXPLORATION_MOVE_LIMIT = 64;
extern uint8_t exploredPassages[MAZE_SIZE][MAZE_SIZE];
extern uint8_t knownOpenPassages[MAZE_SIZE][MAZE_SIZE];
void ExploreReturn_Init();
void ExploreReturn_Observe(uint8_t x, uint8_t y, uint8_t direction, bool valid, bool wall);
void ExploreReturn_RecordMove(uint8_t x, uint8_t y, uint8_t direction);
void ExploreReturn_Begin();
bool ExploreReturn_GetNextCell(uint8_t x, uint8_t y, uint8_t &nextX, uint8_t &nextY);
