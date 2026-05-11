#ifndef CONSTS_H
#define CONSTS_H
#include <stdbool.h>

// set to true if the robot sends a 'D' response for the 'x' command.
// set to false if 'x' is combined with 'l' or 'r' and only returns one 'D'.
#define wait_for_d_on_x true

#define PORT_NAME "COM3"
#define TIME_BETWEEN_MOVES_MS 1000
#define TIME_BETWEEN_CHECKS_MS 0.1

#define HEAVY_DISTANCE_COST 10
#define LIGHT_TURN_COST 8

#define MAX_QUEUED_STATIONS 20
#define MAX_QUEUE_SIZE 2 // 1 executing + 1 queued in robot's buffer

#define GRID_SIZE 13
#define DIRECTIONS 4

#endif