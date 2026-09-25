#include <cassert>
#include <cstring>
#include "fast_run.h"
#include "explore_return.h"

static void knownRoute() {
    FloodFill_Init();
    ExploreReturn_Init();
    for (uint8_t y = 0; y < GOAL_MIN_COORD; ++y) ExploreReturn_RecordMove(0, y, DIR_NORTH);
    for (uint8_t x = 0; x < GOAL_MIN_COORD; ++x) ExploreReturn_RecordMove(x, GOAL_MIN_COORD, DIR_EAST);
}

int main() {
    RouteReplay route;
    FloodFill_Init(); ExploreReturn_Init();
    // An optimistic flood path through unknown cells must not be a fast route.
    assert(!FastRun_Plan(route));
    knownRoute();
    uint8_t savedWalls[MAZE_SIZE][MAZE_SIZE], savedOpen[MAZE_SIZE][MAZE_SIZE];
    memcpy(savedWalls, walls, sizeof(walls));
    memcpy(savedOpen, knownOpenPassages, sizeof(knownOpenPassages));
    assert(FastRun_Plan(route));
    assert(route.straightCells(0, 0, DIR_NORTH) == GOAL_MIN_COORD);
    uint8_t x = 0, y = 0, nx, ny;
    uint8_t outboundDirections[MAZE_SIZE * MAZE_SIZE];
    unsigned length = 0;
    while (!route.finished()) {
        assert(route.nextCell(x, y, nx, ny));
        uint8_t d = nx > x ? DIR_EAST : nx < x ? DIR_WEST : ny > y ? DIR_NORTH : DIR_SOUTH;
        assert(knownOpenPassages[x][y] & (1U << d));
        outboundDirections[length] = d;
        route.recordMove(d);
        x = nx; y = ny;
        assert(++length <= MAZE_SIZE * MAZE_SIZE - 1);
    }
    assert(FloodFill_IsGoalReached(x, y) && length == 2 * GOAL_MIN_COORD);
    assert(route.reverseCompletedRoute());
    unsigned returnLength = 0;
    while (!route.finished()) {
        assert(route.nextCell(x, y, nx, ny));
        uint8_t d = nx > x ? DIR_EAST : nx < x ? DIR_WEST : ny > y ? DIR_NORTH : DIR_SOUTH;
        assert(knownOpenPassages[x][y] & (1U << d));
        assert(d == (outboundDirections[length - 1 - returnLength] + 2) % 4);
        route.recordMove(d);
        x = nx; y = ny;
        assert(++returnLength <= MAZE_SIZE * MAZE_SIZE - 1);
    }
    assert(x == 0 && y == 0 && returnLength == length);
    assert(memcmp(savedWalls, walls, sizeof(walls)) == 0);
    assert(memcmp(savedOpen, knownOpenPassages, sizeof(knownOpenPassages)) == 0);
    // Reject even a one-sided wall conflict on the only known path.
    walls[0][1] |= WALL_SOUTH;
    assert(!FastRun_Plan(route));
    knownRoute();
    // A sensed opening also qualifies, but must be shared and not walled.
    memset(exploredPassages, 0, sizeof(exploredPassages));
    assert(FastRun_Plan(route));
    knownOpenPassages[0][1] &= ~WALL_SOUTH;
    assert(!FastRun_Plan(route));
}
