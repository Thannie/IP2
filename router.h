#ifndef ROUTER_H
#define ROUTER_H

#include <stdbool.h>
#include "consts.h"

typedef enum {
    NORTH = 0,
    EAST = 1,
    SOUTH = 2,
    WEST = 3
} Direction;

typedef struct {
    int row;
    int col;
    Direction direction;
} State;

typedef struct {
    int g;
    int f;
    State parent;
    int status; // 0 = unvisited, 1 = open, 2 = closed
} Node;

typedef struct {
    int grid[GRID_SIZE][GRID_SIZE];
    Node nodes[GRID_SIZE][GRID_SIZE][DIRECTIONS];
} AStarState;

// public grid
void init_grid(AStarState *state);

// public routing
State astar_search(AStarState *state, State start, State target);
State get_next_move(AStarState *state, State start, State end_state);
char get_command(State current, State next);

#endif // ROUTER_H