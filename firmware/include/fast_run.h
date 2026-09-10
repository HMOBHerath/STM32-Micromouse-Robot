#pragma once
#include "route_replay.h"

// Build a shortest known-open route from (0,0) to a center cell.
// Uses a separate replay buffer; leaves maze and exploration history intact.
bool FastRun_Plan(RouteReplay &route);
