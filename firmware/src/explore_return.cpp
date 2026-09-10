#include "explore_return.h"
#include <string.h>

uint8_t exploredPassages[MAZE_SIZE][MAZE_SIZE];
uint8_t knownOpenPassages[MAZE_SIZE][MAZE_SIZE];
static uint16_t returnMoves;
static bool returning;
static bool headingHome;

static bool neighbor(uint8_t x, uint8_t y, uint8_t d, uint8_t &nx, uint8_t &ny) {
    int xx = x + (d == DIR_EAST) - (d == DIR_WEST);
    int yy = y + (d == DIR_NORTH) - (d == DIR_SOUTH);
    if (xx < 0 || yy < 0 || xx >= MAZE_SIZE || yy >= MAZE_SIZE) return false;
    nx = xx; ny = yy;
    return true;
}

void ExploreReturn_Init() {
    memset(exploredPassages, 0, sizeof(exploredPassages));
    memset(knownOpenPassages, 0, sizeof(knownOpenPassages));
    returnMoves = 0;
    returning = headingHome = false;
}

void ExploreReturn_Observe(uint8_t x, uint8_t y, uint8_t d, bool valid, bool wall) {
    uint8_t nx, ny;
    if (!valid || !neighbor(x, y, d, nx, ny)) return;
    uint8_t bit = 1U << d, opposite = 1U << ((d + 2) % 4);
    if (wall) {
        knownOpenPassages[x][y] &= ~bit;
        knownOpenPassages[nx][ny] &= ~opposite;
    } else {
        knownOpenPassages[x][y] |= bit;
        knownOpenPassages[nx][ny] |= opposite;
    }
}

void ExploreReturn_RecordMove(uint8_t x, uint8_t y, uint8_t d) {
    uint8_t nx, ny;
    if (!neighbor(x, y, d, nx, ny)) return;
    exploredPassages[x][y] |= 1U << d;
    exploredPassages[nx][ny] |= 1U << ((d + 2) % 4);
    ExploreReturn_Observe(x, y, d, true, false);
    if (returning && returnMoves < RETURN_EXPLORATION_MOVE_LIMIT) ++returnMoves;
}

void ExploreReturn_Begin() {
    returning = true;
    headingHome = false;
    returnMoves = 0;
}

// BFS over travelled passages finds the nearest unexplored open exit, or home.
// Carry each cell's first step to avoid a recursive path reconstruction.
static bool findStep(uint8_t x, uint8_t y, bool explore, uint8_t &nx, uint8_t &ny) {
    static Cell queue[MAZE_SIZE * MAZE_SIZE];
    static uint8_t firstDirection[MAZE_SIZE][MAZE_SIZE];
    memset(firstDirection, 255, sizeof(firstDirection));
    uint16_t head = 0, tail = 0;
    queue[tail++] = {x, y};
    firstDirection[x][y] = 4;
    while (head < tail) {
        Cell c = queue[head++];
        if (!explore && c.x == 0 && c.y == 0) {
            return neighbor(x, y, firstDirection[c.x][c.y], nx, ny);
        }
        for (uint8_t d = 0; d < 4; ++d) {
            uint8_t tx, ty;
            uint8_t bit = 1U << d;
            if (!neighbor(c.x, c.y, d, tx, ty) || (walls[c.x][c.y] & bit) ||
                (walls[tx][ty] & (1U << ((d + 2) % 4)))) continue;
            uint8_t first = (c.x == x && c.y == y) ? d : firstDirection[c.x][c.y];
            if (explore && (knownOpenPassages[c.x][c.y] & bit) &&
                !(exploredPassages[c.x][c.y] & bit)) {
                return neighbor(x, y, first, nx, ny);
            }
            if ((exploredPassages[c.x][c.y] & bit) && firstDirection[tx][ty] == 255) {
                firstDirection[tx][ty] = first;
                queue[tail++] = {tx, ty};
            }
        }
    }
    return false;
}

bool ExploreReturn_GetNextCell(uint8_t x, uint8_t y, uint8_t &nx, uint8_t &ny) {
    if (x == 0 && y == 0) return false;
    if (!headingHome && returnMoves < RETURN_EXPLORATION_MOVE_LIMIT &&
        findStep(x, y, true, nx, ny)) return true;
    headingHome = true;
    return findStep(x, y, false, nx, ny);
}
