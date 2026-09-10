#include "fast_run.h"
#include "explore_return.h"

bool FastRun_Plan(RouteReplay &route) {
    constexpr uint16_t NO_PARENT = UINT16_MAX;
    static uint16_t parent[MAZE_SIZE * MAZE_SIZE];
    static uint8_t direction[MAZE_SIZE * MAZE_SIZE];
    static uint16_t queue[MAZE_SIZE * MAZE_SIZE];
    route.reset();
    for (uint16_t &p : parent) p = NO_PARENT;
    uint16_t head = 0, tail = 0, goal = NO_PARENT;
    queue[tail++] = 0;
    parent[0] = 0;
    while (head < tail) {
        uint16_t cell = queue[head++];
        uint8_t x = cell % MAZE_SIZE, y = cell / MAZE_SIZE;
        if (FloodFill_IsGoalReached(x, y)) { goal = cell; break; }
        for (uint8_t d = 0; d < 4; ++d) {
            int nx = x + (d == DIR_EAST) - (d == DIR_WEST);
            int ny = y + (d == DIR_NORTH) - (d == DIR_SOUTH);
            if (nx < 0 || ny < 0 || nx >= MAZE_SIZE || ny >= MAZE_SIZE) continue;
            uint8_t bit = 1U << d, opposite = 1U << ((d + 2) % 4);
            if ((walls[x][y] & bit) || (walls[nx][ny] & opposite) ||
                !((knownOpenPassages[x][y] | exploredPassages[x][y]) & bit) ||
                !((knownOpenPassages[nx][ny] | exploredPassages[nx][ny]) & opposite)) continue;
            uint16_t next = ny * MAZE_SIZE + nx;
            if (parent[next] != NO_PARENT) continue;
            parent[next] = cell;
            direction[next] = d;
            queue[tail++] = next;
        }
    }
    if (goal == NO_PARENT) return false;
    // Record center-to-start in reverse so replay travels start-to-center.
    for (uint16_t cell = goal; cell != 0; cell = parent[cell])
        route.recordMove((direction[cell] + 2) % 4);
    route.beginReturn();
    return route.healthy();
}
