#pragma once
#include "floodfill.h"

// Keep every outbound crossing, including loops and dead-end backtracking.
// A full log stops the run instead of silently losing its return route.
class RouteReplay {
public:
    static constexpr uint16_t CAPACITY = 4096;
    void reset() { count = replayLength = 0; returning = false; valid = true; }
    void beginReturn() { replayLength = count; returning = true; }
    bool healthy() const { return valid; }
    bool finished() const { return returning && valid && count == 0; }
    // After a replay has been fully consumed, rebuild it in place so the next
    // replay follows the exact same cells in the opposite direction.
    bool reverseCompletedRoute() {
        if (!valid || !returning || count != 0) {
            valid = false;
            return false;
        }
        for (uint16_t left = 0; left < replayLength / 2; ++left) {
            uint16_t right = replayLength - 1 - left;
            uint8_t leftStep = steps[left];
            steps[left] = (steps[right] + 2) % 4;
            steps[right] = (leftStep + 2) % 4;
        }
        if (replayLength % 2 != 0) {
            uint16_t middle = replayLength / 2;
            steps[middle] = (steps[middle] + 2) % 4;
        }
        count = replayLength;
        return true;
    }
    uint16_t straightCells(uint8_t x, uint8_t y, uint8_t heading) const {
        if (!valid || !returning) return 0;
        uint16_t length = 0;
        for (uint16_t i = count; i > 0; --i) {
            uint8_t d = (steps[i - 1] + 2) % 4;
            if (d != heading) break;
            int nx = x + (d == DIR_EAST) - (d == DIR_WEST);
            int ny = y + (d == DIR_NORTH) - (d == DIR_SOUTH);
            if (nx < 0 || ny < 0 || nx >= MAZE_SIZE || ny >= MAZE_SIZE ||
                (walls[x][y] & (1U << d)) || (walls[nx][ny] & (1U << ((d + 2) % 4)))) break;
            ++length;
            x = nx; y = ny;
        }
        return length;
    }
    void recordMove(uint8_t direction) {
        if (!valid) return;
        if (direction > DIR_WEST) { valid = false; return; }
        if (returning) {
            if (count == 0 || direction != ((steps[count - 1] + 2) % 4)) valid = false;
            else --count;
        } else if (count == CAPACITY) {
            valid = false;
        } else {
            steps[count++] = direction;
        }
    }
    bool nextCell(uint8_t x, uint8_t y, uint8_t &nx, uint8_t &ny) const {
        if (!valid || !returning || count == 0) return false;
        uint8_t d = (steps[count - 1] + 2) % 4;
        int xx = x + (d == DIR_EAST) - (d == DIR_WEST);
        int yy = y + (d == DIR_NORTH) - (d == DIR_SOUTH);
        if (xx < 0 || yy < 0 || xx >= MAZE_SIZE || yy >= MAZE_SIZE ||
            (walls[x][y] & (1U << d)) || (walls[xx][yy] & (1U << ((d + 2) % 4)))) return false;
        nx = xx; ny = yy;
        return true;
    }
private:
    uint8_t steps[CAPACITY];
    uint16_t count = 0;
    uint16_t replayLength = 0;
    bool returning = false;
    bool valid = true;
};
