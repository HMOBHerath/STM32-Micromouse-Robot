// g++ -std=c++11 -I test/host_stubs -I include test/explore_return_test.cpp src/explore_return.cpp src/floodfill.cpp
#include <cassert>
#include <cstring>
#include "explore_return.h"
#include "route_replay.h"

static void reset() { FloodFill_Init(); ExploreReturn_Init(); }
static void travel(uint8_t x, uint8_t y, uint8_t d) { ExploreReturn_RecordMove(x, y, d); }

int main() {
    uint8_t nx, ny;
    reset();
    RouteReplay route;
    // A loop visits start twice. Replay must preserve it, not choose a shortcut.
    const uint8_t path[] = {DIR_NORTH, DIR_EAST, DIR_SOUTH, DIR_WEST, DIR_NORTH, DIR_NORTH};
    uint8_t rx = 0, ry = 0;
    for (uint8_t d : path) {
        route.recordMove(d);
        rx += (d == DIR_EAST) - (d == DIR_WEST);
        ry += (d == DIR_NORTH) - (d == DIR_SOUTH);
    }
    route.beginReturn();
    assert(route.straightCells(rx, ry, DIR_SOUTH) == 2);
    assert(route.straightCells(rx, ry, DIR_EAST) == 0);
    for (int i = 5; i >= 0; --i) {
        assert(!route.finished());
        assert(route.nextCell(rx, ry, nx, ny));
        uint8_t expected = (path[i] + 2) % 4;
        assert(int(nx) == int(rx) + (expected == DIR_EAST) - (expected == DIR_WEST));
        assert(int(ny) == int(ry) + (expected == DIR_NORTH) - (expected == DIR_SOUTH));
        // Repeated planning during turns must not consume a move.
        assert(route.nextCell(rx, ry, nx, ny));
        route.recordMove(expected);
        rx = nx; ry = ny;
    }
    assert(rx == 0 && ry == 0 && route.finished());
    assert(!route.nextCell(rx, ry, nx, ny));
    route.reset();
    route.recordMove(DIR_NORTH);
    route.beginReturn();
    walls[0][1] |= WALL_SOUTH;
    assert(!route.nextCell(0, 1, nx, ny));
    assert(!route.finished());
    route.recordMove(DIR_EAST);
    assert(!route.healthy());
    route.reset();
    for (unsigned i = 0; i < RouteReplay::CAPACITY; ++i) route.recordMove(DIR_NORTH);
    assert(route.healthy());
    route.recordMove(DIR_NORTH);
    assert(!route.healthy());
    reset();
    travel(0, 0, DIR_NORTH);
    travel(0, 1, DIR_NORTH);
    // An invalid reading must not create a frontier.
    ExploreReturn_Observe(0, 2, DIR_EAST, false, false);
    ExploreReturn_Begin();
    assert(ExploreReturn_GetNextCell(0, 2, nx, ny) && nx == 0 && ny == 1);
    assert(exploredPassages[0][1] & WALL_SOUTH);
    assert(!ExploreReturn_GetNextCell(0, 0, nx, ny));

    reset();
    travel(0, 0, DIR_NORTH);
    travel(0, 1, DIR_NORTH);
    uint8_t savedWalls[MAZE_SIZE][MAZE_SIZE];
    memcpy(savedWalls, walls, sizeof(walls));
    ExploreReturn_Observe(0, 2, DIR_EAST, true, false);
    ExploreReturn_Begin();
    // Prefer a new branch even though it increases distance from home.
    assert(ExploreReturn_GetNextCell(0, 2, nx, ny) && nx == 1 && ny == 2);
    travel(0, 2, DIR_EAST);
    // A dead end returns over the stored route without clearing it.
    assert(ExploreReturn_GetNextCell(1, 2, nx, ny) && nx == 0 && ny == 2);
    assert(memcmp(savedWalls, walls, sizeof(walls)) == 0);
    assert(exploredPassages[0][0] & WALL_NORTH);

    reset();
    travel(0, 0, DIR_NORTH);
    travel(0, 1, DIR_NORTH);
    ExploreReturn_Observe(0, 1, DIR_EAST, true, false);
    ExploreReturn_Begin();
    // Route over a known passage to a remote frontier.
    assert(ExploreReturn_GetNextCell(0, 2, nx, ny) && nx == 0 && ny == 1);
    travel(0, 2, DIR_SOUTH);
    assert(ExploreReturn_GetNextCell(0, 1, nx, ny) && nx == 1 && ny == 1);
    // Once the budget expires, take the travelled path home.
    for (unsigned i = 1; i < RETURN_EXPLORATION_MOVE_LIMIT; ++i)
        travel(0, 1, DIR_NORTH);
    assert(ExploreReturn_GetNextCell(0, 1, nx, ny) && nx == 0 && ny == 0);

    reset();
    travel(0, 0, DIR_NORTH);
    ExploreReturn_Observe(0, 1, DIR_EAST, true, false);
    FloodFill_UpdateWalls(0, 1, DIR_EAST, true, false, false);
    ExploreReturn_Begin();
    assert(ExploreReturn_GetNextCell(0, 1, nx, ny) && nx == 0 && ny == 0);
    // Conflicting walls must stop navigation rather than cross a blocked passage.
    walls[0][1] |= WALL_SOUTH;
    assert(!ExploreReturn_GetNextCell(0, 1, nx, ny));

    // End-to-end open-maze return: discover new passages and terminate within
    // the exploration allowance plus a simple known path (at most 255 edges).
    reset();
    for (uint8_t y = 0; y < 7; ++y) travel(0, y, DIR_NORTH);
    for (uint8_t x = 0; x < 7; ++x) travel(x, 7, DIR_EAST);
    ExploreReturn_Begin();
    uint8_t x = 7, y = 7;
    unsigned moves = 0;
    bool usedNewPassage = false;
    while (x != 0 || y != 0) {
        for (uint8_t d = 0; d < 4; ++d)
            ExploreReturn_Observe(x, y, d, true, walls[x][y] & (1U << d));
        assert(ExploreReturn_GetNextCell(x, y, nx, ny));
        uint8_t d = nx > x ? DIR_EAST : nx < x ? DIR_WEST : ny > y ? DIR_NORTH : DIR_SOUTH;
        usedNewPassage |= !(exploredPassages[x][y] & (1U << d));
        travel(x, y, d);
        x = nx; y = ny;
        assert(++moves <= RETURN_EXPLORATION_MOVE_LIMIT + MAZE_SIZE * MAZE_SIZE - 1);
    }
    assert(usedNewPassage);
    assert(exploredPassages[0][0] & WALL_NORTH);
}
