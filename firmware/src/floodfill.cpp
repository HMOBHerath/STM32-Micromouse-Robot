#include "floodfill.h"

// ==========================================
// 📊 MAZE DATA ARRAYS
// ==========================================
uint8_t distances[MAZE_SIZE][MAZE_SIZE];  // Flood fill distance values
uint8_t walls[MAZE_SIZE][MAZE_SIZE];      // Wall bitmask for each cell

// ==========================================
// 🔄 BFS QUEUE (static, used only inside this file)
// ==========================================
static Cell queue[MAZE_SIZE * MAZE_SIZE];
static int qHead = 0;
static int qTail = 0;

static void enqueue(uint8_t x, uint8_t y) {
    queue[qTail].x = x;
    queue[qTail].y = y;
    qTail++;
}

static Cell dequeue() {
    Cell c = queue[qHead];
    qHead++;
    return c;
}

static bool isQueueEmpty() {
    return qHead == qTail;
}

// ==========================================
// 🏁 INITIALIZATION
// ==========================================
// Sets all distances to 255 (unvisited), clears all internal walls,
// marks the 4 outer boundary walls, then runs BFS to compute initial distances.
void FloodFill_Init() {
    for (int x = 0; x < MAZE_SIZE; x++) {
        for (int y = 0; y < MAZE_SIZE; y++) {
            distances[x][y] = 255;
            walls[x][y] = 0;

            // Mark outer boundary walls
            if (y == MAZE_SIZE - 1) walls[x][y] |= WALL_NORTH;
            if (x == MAZE_SIZE - 1) walls[x][y] |= WALL_EAST;
            if (y == 0)             walls[x][y] |= WALL_SOUTH;
            if (x == 0)             walls[x][y] |= WALL_WEST;
        }
    }

    FloodFill_CalculateDistances();
}

// ==========================================
// 🧱 WALL UPDATE
// ==========================================
// Translates sensor readings (front/left/right relative to heading) into absolute
// wall directions, then updates both the current cell and the neighboring cell
// that shares the wall.
void FloodFill_UpdateWalls(uint8_t currentX, uint8_t currentY, uint8_t heading,
                           bool wallFront, bool wallLeft, bool wallRight) {
    // Lookup table: for each heading, map front/left/right to absolute wall flags
    // Index: [heading][0=front, 1=left, 2=right]
    static const uint8_t wallMap[4][3] = {
        // NORTH: front=N, left=W, right=E
        { WALL_NORTH, WALL_WEST, WALL_EAST },
        // EAST:  front=E, left=N, right=S
        { WALL_EAST, WALL_NORTH, WALL_SOUTH },
        // SOUTH: front=S, left=E, right=W
        { WALL_SOUTH, WALL_EAST, WALL_WEST },
        // WEST:  front=W, left=S, right=N
        { WALL_WEST, WALL_SOUTH, WALL_NORTH }
    };

    uint8_t detectedWalls = 0;
    if (wallFront) detectedWalls |= wallMap[heading][0];
    if (wallLeft)  detectedWalls |= wallMap[heading][1];
    if (wallRight) detectedWalls |= wallMap[heading][2];

    // Apply walls to current cell
    walls[currentX][currentY] |= detectedWalls;

    // Mirror walls onto neighboring cells (with boundary guards)
    if ((detectedWalls & WALL_NORTH) && currentY < MAZE_SIZE - 1) {
        walls[currentX][currentY + 1] |= WALL_SOUTH;
    }
    if ((detectedWalls & WALL_EAST) && currentX < MAZE_SIZE - 1) {
        walls[currentX + 1][currentY] |= WALL_WEST;
    }
    if ((detectedWalls & WALL_SOUTH) && currentY > 0) {
        walls[currentX][currentY - 1] |= WALL_NORTH;
    }
    if ((detectedWalls & WALL_WEST) && currentX > 0) {
        walls[currentX - 1][currentY] |= WALL_EAST;
    }
}

// ==========================================
// 🌊 BFS FLOOD DISTANCE CALCULATION
// ==========================================
// Runs BFS from the 2x2 center goal outward. Each cell gets the minimum number
// of moves needed to reach the goal. Walls block expansion.
// FIX: Explicit boundary checks on EVERY neighbor access, not just relying on wall flags.
void FloodFill_CalculateDistances() {
    // Reset all distances
    for (int x = 0; x < MAZE_SIZE; x++) {
        for (int y = 0; y < MAZE_SIZE; y++) {
            distances[x][y] = 255;
        }
    }

    // Reset BFS queue
    qHead = 0;
    qTail = 0;

    // Seed the 2x2 center goal cells for an even-sized maze like 16x16.
    for (uint8_t x = GOAL_MIN_COORD; x <= GOAL_MAX_COORD; x++) {
        for (uint8_t y = GOAL_MIN_COORD; y <= GOAL_MAX_COORD; y++) {
            distances[x][y] = 0;
            enqueue(x, y);
        }
    }

    while (!isQueueEmpty()) {
        Cell current = dequeue();
        uint8_t cx = current.x;
        uint8_t cy = current.y;
        uint8_t currentDist = distances[cx][cy];

        // Expand NORTH: check boundary AND wall
        if (cy < MAZE_SIZE - 1 && !(walls[cx][cy] & WALL_NORTH)) {
            if (distances[cx][cy + 1] == 255) {
                distances[cx][cy + 1] = currentDist + 1;
                enqueue(cx, cy + 1);
            }
        }

        // Expand EAST: check boundary AND wall
        if (cx < MAZE_SIZE - 1 && !(walls[cx][cy] & WALL_EAST)) {
            if (distances[cx + 1][cy] == 255) {
                distances[cx + 1][cy] = currentDist + 1;
                enqueue(cx + 1, cy);
            }
        }

        // Expand SOUTH: check boundary AND wall
        if (cy > 0 && !(walls[cx][cy] & WALL_SOUTH)) {
            if (distances[cx][cy - 1] == 255) {
                distances[cx][cy - 1] = currentDist + 1;
                enqueue(cx, cy - 1);
            }
        }

        // Expand WEST: check boundary AND wall
        if (cx > 0 && !(walls[cx][cy] & WALL_WEST)) {
            if (distances[cx - 1][cy] == 255) {
                distances[cx - 1][cy] = currentDist + 1;
                enqueue(cx - 1, cy);
            }
        }
    }
}

// ==========================================
// 🧭 GET NEXT CELL (NAVIGATION DECISION)
// ==========================================
// Finds the accessible neighbor of (currentX, currentY) with the lowest flood distance.
// Returns true if a valid move was found, false if stuck (all neighbors walled off).
bool FloodFill_GetNextCell(uint8_t currentX, uint8_t currentY, uint8_t &nextX, uint8_t &nextY) {
    uint8_t minDist = 255;
    bool found = false;

    // Check NORTH neighbor
    if (currentY < MAZE_SIZE - 1 && !(walls[currentX][currentY] & WALL_NORTH)) {
        if (distances[currentX][currentY + 1] < minDist) {
            minDist = distances[currentX][currentY + 1];
            nextX = currentX;
            nextY = currentY + 1;
            found = true;
        }
    }

    // Check EAST neighbor
    if (currentX < MAZE_SIZE - 1 && !(walls[currentX][currentY] & WALL_EAST)) {
        if (distances[currentX + 1][currentY] < minDist) {
            minDist = distances[currentX + 1][currentY];
            nextX = currentX + 1;
            nextY = currentY;
            found = true;
        }
    }

    // Check SOUTH neighbor
    if (currentY > 0 && !(walls[currentX][currentY] & WALL_SOUTH)) {
        if (distances[currentX][currentY - 1] < minDist) {
            minDist = distances[currentX][currentY - 1];
            nextX = currentX;
            nextY = currentY - 1;
            found = true;
        }
    }

    // Check WEST neighbor
    if (currentX > 0 && !(walls[currentX][currentY] & WALL_WEST)) {
        if (distances[currentX - 1][currentY] < minDist) {
            minDist = distances[currentX - 1][currentY];
            nextX = currentX - 1;
            nextY = currentY;
            found = true;
        }
    }

    return found;
}

// ==========================================
// 🏁 GOAL CHECK
// ==========================================
bool FloodFill_IsGoalReached(uint8_t x, uint8_t y) {
    return (x >= GOAL_MIN_COORD && x <= GOAL_MAX_COORD &&
            y >= GOAL_MIN_COORD && y <= GOAL_MAX_COORD);
}
