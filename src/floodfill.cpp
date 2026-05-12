#include "floodfill.h"

uint8_t distances[MAZE_SIZE][MAZE_SIZE]; 
uint8_t walls[MAZE_SIZE][MAZE_SIZE];     

Cell queue[MAZE_SIZE * MAZE_SIZE];
int qHead = 0;
int qTail = 0;

void enqueue(uint8_t x, uint8_t y) {
    queue[qTail].x = x;
    queue[qTail].y = y;
    qTail++;
}

Cell dequeue() {
    Cell c = queue[qHead];
    qHead++;
    return c;
}

bool isQueueEmpty() {
    return qHead == qTail;
}

void FloodFill_Init() {
    for (int x = 0; x < MAZE_SIZE; x++) {
        for (int y = 0; y < MAZE_SIZE; y++) {
            distances[x][y] = 255; 
            walls[x][y] = 0;       
            if (y == MAZE_SIZE - 1) walls[x][y] |= WALL_NORTH;
            if (x == MAZE_SIZE - 1) walls[x][y] |= WALL_EAST;
            if (y == 0)             walls[x][y] |= WALL_SOUTH;
            if (x == 0)             walls[x][y] |= WALL_WEST;
        }
    }
    FloodFill_CalculateDistances(); 
}

void FloodFill_UpdateWalls(uint8_t currentX, uint8_t currentY, uint8_t heading, bool wallFront, bool wallLeft, bool wallRight) {
    uint8_t detectedWalls = 0;
    if (heading == DIR_NORTH) {
        if (wallFront) detectedWalls |= WALL_NORTH;
        if (wallRight) detectedWalls |= WALL_EAST;
        if (wallLeft)  detectedWalls |= WALL_WEST;
    } 
    else if (heading == DIR_EAST) {
        if (wallFront) detectedWalls |= WALL_EAST;
        if (wallRight) detectedWalls |= WALL_SOUTH;
        if (wallLeft)  detectedWalls |= WALL_NORTH;
    }
    else if (heading == DIR_SOUTH) {
        if (wallFront) detectedWalls |= WALL_SOUTH;
        if (wallRight) detectedWalls |= WALL_WEST;
        if (wallLeft)  detectedWalls |= WALL_EAST;
    }
    else if (heading == DIR_WEST) {
        if (wallFront) detectedWalls |= WALL_WEST;
        if (wallRight) detectedWalls |= WALL_NORTH;
        if (wallLeft)  detectedWalls |= WALL_SOUTH;
    }

    walls[currentX][currentY] |= detectedWalls;
    if ((detectedWalls & WALL_NORTH) && currentY < MAZE_SIZE - 1) walls[currentX][currentY + 1] |= WALL_SOUTH;
    if ((detectedWalls & WALL_EAST)  && currentX < MAZE_SIZE - 1) walls[currentX + 1][currentY] |= WALL_WEST;
    if ((detectedWalls & WALL_SOUTH) && currentY > 0)             walls[currentX][currentY - 1] |= WALL_NORTH;
    if ((detectedWalls & WALL_WEST)  && currentX > 0)             walls[currentX - 1][currentY] |= WALL_EAST;
}

void FloodFill_CalculateDistances() {
    for (int x = 0; x < MAZE_SIZE; x++) {
        for (int y = 0; y < MAZE_SIZE; y++) {
            distances[x][y] = 255; 
        }
    }
    qHead = 0;
    qTail = 0;
    distances[TARGET_X][TARGET_Y] = 0;
    enqueue(TARGET_X, TARGET_Y);

    while (!isQueueEmpty()) {
        Cell current = dequeue();
        uint8_t cx = current.x;
        uint8_t cy = current.y;
        uint8_t currentDist = distances[cx][cy];

        if (!(walls[cx][cy] & WALL_NORTH) && distances[cx][cy + 1] == 255) {
            distances[cx][cy + 1] = currentDist + 1; enqueue(cx, cy + 1);
        }
        if (!(walls[cx][cy] & WALL_EAST) && distances[cx + 1][cy] == 255) {
            distances[cx + 1][cy] = currentDist + 1; enqueue(cx + 1, cy);
        }
        if (!(walls[cx][cy] & WALL_SOUTH) && distances[cx][cy - 1] == 255) {
            distances[cx][cy - 1] = currentDist + 1; enqueue(cx, cy - 1);
        }
        if (!(walls[cx][cy] & WALL_WEST) && distances[cx - 1][cy] == 255) {
            distances[cx - 1][cy] = currentDist + 1; enqueue(cx - 1, cy);
        }
    }
}