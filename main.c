#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include "leelib.h"
#include "router.h"
#include "communications.h"
#include "win_serial_comm.h"
#include "consts.h"

// FIXME: Obstacle detection is still wonky. Suppose F -> O -> X, R -> O -> X, R -- looks like it could be an endless loop
// TODO: Make sure that two exit commands right after each other does not confuse the robot.
// TODO: Make sure that this is properly implemented: The order of stations matter 9 6 3 could become 9 3 6
// FIXME: may be in the future 4 different obstacle commands:
// 1 for immediate, 1 for one over, 1 for two over and one for three over.

// FIXME: Go straight first then turn instead of turn then go straight
// will provide better obstacle detection

// FIXME: sends N when arrived at the station

HANDLE h_serial = INVALID_HANDLE_VALUE;
int simulation_mode = 0;
const char direction_chars[] = {'N', 'E', 'S', 'W'};

// data structs for command queue

typedef struct {
    char cmd;
    State resulting_state;
    bool is_exit; 
} CommandItem;

CommandItem in_flight[MAX_QUEUE_SIZE];
int flight_head = 0;
int flight_count = 0;

void push_flight(CommandItem item) {
    in_flight[(flight_head + flight_count) % MAX_QUEUE_SIZE] = item;
    flight_count++;
}

CommandItem pop_flight() {
    CommandItem item = in_flight[flight_head];
    flight_head = (flight_head + 1) % MAX_QUEUE_SIZE;
    flight_count--;
    return item;
}

CommandItem peek_flight() {
    return in_flight[flight_head];
}

bool is_same_state(State a, State b) {
    return a.row == b.row && a.col == b.col && a.direction == b.direction;
}

// ui functions

void clear_terminal_screen() {
    printf("\033[2J\033[H");
}

bool is_robot_at(int row, int col, State robot) {
    return row == robot.row && col == robot.col;
}

bool is_target_at(int row, int col, State target) {
    return row == target.row && col == target.col;
}

bool is_crossing(int row, int col) {
    return row % 2 == 0 && col % 2 == 0;
}

bool is_horizontal_road(int row) {
    return row % 2 == 0;
}

bool is_valid_road(int row, int col) {
    bool is_outer_ring = (row == 0 || row == 12 || row == 1 || row == 11) && (col == 4 || col == 6 || col == 8);
    bool is_vertical_outer_ring = (col == 0 || col == 12 || col == 1 || col == 11) && (row == 4 || row == 6 || row == 8);
    bool is_inner_grid = row >= 2 && row <= 10 && col >= 2 && col <= 10 && (row % 2 == 0 || col % 2 == 0);
    
    return is_outer_ring || is_vertical_outer_ring || is_inner_grid;
}

void print_robot(State robot) {
    if (robot.direction == NORTH) printf(" ^ ");
    else if (robot.direction == EAST) printf(" > ");
    else if (robot.direction == SOUTH) printf(" v ");
    else if (robot.direction == WEST) printf(" < ");
}

bool try_print_station(int row, int col) {
    if (row == 12 && col == 4) { printf(" 1 "); return true; }
    if (row == 12 && col == 6) { printf(" 2 "); return true; }
    if (row == 12 && col == 8) { printf(" 3 "); return true; }
    if (row == 8 && col == 12) { printf(" 4 "); return true; }
    if (row == 6 && col == 12) { printf(" 5 "); return true; }
    if (row == 4 && col == 12) { printf(" 6 "); return true; }
    if (row == 0 && col == 8) { printf(" 7 "); return true; }
    if (row == 0 && col == 6) { printf(" 8 "); return true; }
    if (row == 0 && col == 4) { printf(" 9 "); return true; }
    if (row == 4 && col == 0) { printf("10 "); return true; }
    if (row == 6 && col == 0) { printf("11 "); return true; }
    if (row == 8 && col == 0) { printf("12 "); return true; }
    return false;
}

bool is_road_blocked(AStarState *state, int row, int col) {
    return state->grid[row][col] == -1;
}

void print_blocked_road_or_empty_space(int row, int col) {
    if (is_valid_road(row, col)) {
        printf(" X ");
    } else {
        printf("   ");
    }
}

void print_path(int row, int col) {
    if (is_crossing(row, col)) {
        printf(" + ");
    } else if (is_horizontal_road(row)) {
        printf("---");
    } else {
        printf(" | ");
    }
}

void print_maze(AStarState *state, State robot, State target) {
    printf("\n");
    for (int row = 0; row < GRID_SIZE; row++) {
        for (int col = 0; col < GRID_SIZE; col++) {
            if (is_robot_at(row, col, robot)) print_robot(robot);
            else if (is_target_at(row, col, target)) printf(" T ");
            else if (try_print_station(row, col)) continue;
            else if (is_road_blocked(state, row, col)) print_blocked_road_or_empty_space(row, col);
            else print_path(row, col);
        }
        printf("\n");
    }
}

void update_display(AStarState *state, State robot, State target, const char *status_msg) {
    clear_terminal_screen();
    printf("=============================\n");
    print_maze(state, robot, target);
    printf("STATUS: %s\n", status_msg);
    printf("=============================\n\n");
}

void wait_for_user_to_press_enter() {
    int c;
    while ((c = getchar()) != '\n' && c != EOF);
    getchar();
}

bool get_station_coordinates(int station_id, int *row, int *col) {
    switch(station_id) {
        case 1:  *row = 12; *col = 4;  return true;
        case 2:  *row = 12; *col = 6;  return true;
        case 3:  *row = 12; *col = 8;  return true;
        case 4:  *row = 8;  *col = 12; return true;
        case 5:  *row = 6;  *col = 12; return true;
        case 6:  *row = 4;  *col = 12; return true;
        case 7:  *row = 0;  *col = 8;  return true;
        case 8:  *row = 0;  *col = 6;  return true;
        case 9:  *row = 0;  *col = 4;  return true;
        case 10: *row = 4;  *col = 0;  return true;
        case 11: *row = 6;  *col = 0;  return true;
        case 12: *row = 8;  *col = 0;  return true;
        default: return false;
    }
}

int read_station_sequence_from_user(int queue[], int max_size) {
    printf("\nEnter sequence of stations (e.g. '12 9 3'):\n");
    char buffer[256];
    if (!fgets(buffer, sizeof(buffer), stdin)) return 0;
    
    int count = 0;
    char *token = strtok(buffer, " \t\n");
    while (token != NULL && count < max_size) {
        queue[count++] = atoi(token);
        token = strtok(NULL, " \t\n");
    }
    return count;
}

// logic functions

bool check_for_trailing_obstacle(HANDLE h_serial) {
    char peek_b;
    if (h_serial != INVALID_HANDLE_VALUE && readByteWin(h_serial, &peek_b)) {
        if (peek_b == 'O' || peek_b == 'o') {
            return true;
        }
        unget_robot_response(peek_b); // restore queued response
    }
    return false;
}

bool is_turning_command(char cmd) {
    return cmd == 'l' || cmd == 'r' || cmd == 'u';
}

bool is_facing_outwards(int station_id, int dir) {
    if (station_id >= 1 && station_id <= 3 && dir == SOUTH) return true;
    if (station_id >= 4 && station_id <= 6 && dir == EAST) return true;
    if (station_id >= 7 && station_id <= 9 && dir == NORTH) return true;
    if (station_id >= 10 && station_id <= 12 && dir == WEST) return true;
    return false;
}

// TODO: ensure the logic was properly fixed
void turn_around_at_station(HANDLE h_serial, AStarState *state, State *actual_robot, State target, char *status_msg) {
    sprintf(status_msg, "Turning around to face the grid...");
    update_display(state, *actual_robot, target, status_msg);

    // we send a go back command, so the robot will go back to the crossing
    // then we update its state

    // if pointing North we know that we need to add 2 its row
    // South subtracts 2, and so on
    send_to_robot(h_serial, 'b');
    
    // now we internally update its state
    // Note: since row 0 is North, moving backwards from North means row += 2
    if (actual_robot->direction == NORTH) {
        actual_robot->row += 2;
    } else if (actual_robot->direction == SOUTH) {
        actual_robot->row -= 2;
    } else if (actual_robot->direction == EAST) {
        actual_robot->col -= 2;
    } else if (actual_robot->direction == WEST) {
        actual_robot->col += 2;
    }

    bool robot_has_backed = false;
    while (!robot_has_backed) {
        char response = get_robot_response(h_serial);
        if (response == 'D' || response == 'd') {
            robot_has_backed = true;
            printf("The robot has backed into the crossing.\n");
        }
    }
}

void handle_intermediate_station_logic(HANDLE h_serial, int target_station_id, char *status_msg, AStarState *state, 
    State *actual_robot, State target, bool *first_forward_omitted) {
    
    sprintf(status_msg, "Intermediate Station %d Reached. Press Enter to continue...", target_station_id);
    
    update_display(state, *actual_robot, target, status_msg);
    wait_for_user_to_press_enter();

    turn_around_at_station(h_serial, state, actual_robot, target, status_msg);
    
    *first_forward_omitted = false;
}

void build_command_sequence(AStarState *state, State start, State end_state, CommandItem *path, int *path_len) {
    State sequence[256];
    int seq_len = 0;
    State curr = end_state;

    // backtrack to find states
    while (!is_same_state(curr, start)) {
        sequence[seq_len++] = curr;
        curr = state->nodes[curr.row][curr.col][curr.direction].parent;
    }

    // reverse to get path from start to target
    for (int i = 0; i < seq_len / 2; i++) {
        State tmp = sequence[i];
        sequence[i] = sequence[seq_len - 1 - i];
        sequence[seq_len - 1 - i] = tmp;
    }

    *path_len = 0;
    State prev = start;
    
    // convert states into command steps
    for (int i = 0; i < seq_len; i++) {
        State next = sequence[i];
        char cmd = get_command(prev, next);
        
        if (is_turning_command(cmd)) {
            // include 'x' in the tracking pipeline ONLY if it returns its own 'D'
            if ((cmd == 'l' || cmd == 'r') && wait_for_d_on_x) {
                path[*path_len].cmd = 'x';
                path[*path_len].resulting_state = prev; // 'x' does not logically change cell
                (*path_len)++;
            }
            
            // turn command purely rotates the robot in place
            path[*path_len].cmd = cmd;
            path[*path_len].resulting_state = prev; 
            path[*path_len].resulting_state.direction = next.direction;
            (*path_len)++;
            
            // follow up with the forward move to physically enter the new cell
            path[*path_len].cmd = 'f';
            path[*path_len].resulting_state = next;
            (*path_len)++;
        } else {
            // already facing correct direction, just move forward
            path[*path_len].cmd = cmd; 
            path[*path_len].resulting_state = next;
            (*path_len)++;
        }
        
        prev = next;
    }
}

// TSP functions
void swap_ints(int *a, int *b) {
    int temp = *a;
    *a = *b;
    *b = temp;
}

void permute_and_evaluate(AStarState *original_state, State current_robot, int *stations, int start, int end, int *best_cost, int *best_order) {
    if (start == end) {
        AStarState sim_state = *original_state; 
        int cost = 0;
        State sim_robot = current_robot;
        
        for (int i = 0; i <= end; i++) {
            State target;
            if (!get_station_coordinates(stations[i], &target.row, &target.col)) {
                return; 
            }
            State result = astar_search(&sim_state, sim_robot, target);
            if (result.row == -1) {
                return; 
            }
            cost += sim_state.nodes[result.row][result.col][result.direction].g;
            sim_robot = result;
            
            // logically back up the robot into the crossing
            if (sim_robot.direction == NORTH) {
                sim_robot.row += 2;
            } else if (sim_robot.direction == SOUTH) {
                sim_robot.row -= 2;
            } else if (sim_robot.direction == EAST) {
                sim_robot.col -= 2;
            } else if (sim_robot.direction == WEST) {
                sim_robot.col += 2;
            }
        }

        if (cost < *best_cost) {
            *best_cost = cost;
            for (int i = 0; i <= end; i++) {
                best_order[i] = stations[i];
            }
        }
    } else {
        for (int i = start; i <= end; i++) {
            swap_ints(&stations[start], &stations[i]);
            permute_and_evaluate(original_state, current_robot, stations, start + 1, end, best_cost, best_order);
            swap_ints(&stations[start], &stations[i]); 
        }
    }
}

void optimize_remaining_stations(AStarState *state, State actual_robot, int station_queue[], bool visited[], int num_stations) {
    int unvisited[MAX_QUEUED_STATIONS];
    int unvisited_count = 0;
    // we use 1, beacause the start station should never change
    for (int i = 1; i < num_stations; i++) { 
        if (!visited[i]) {
            unvisited[unvisited_count++] = station_queue[i];
        }
    }
    
    if (unvisited_count <= 1) return; 

    int best_cost = 99999999;
    int best_order[MAX_QUEUED_STATIONS];
    
    permute_and_evaluate(state, actual_robot, unvisited, 0, unvisited_count - 1, &best_cost, best_order);
    
    int order_idx = 0;
    for (int i = 1; i < num_stations; i++) {
        if (!visited[i]) {
            station_queue[i] = best_order[order_idx++];
        }
    }
}

// main loop
// bug discovered with u turn as first move needs to be investigated.
int main(void) {
    AStarState state = {0};
    init_grid(&state);

    clear_terminal_screen();

    h_serial = setup_serial_connection(PORT_NAME);

    int station_queue[MAX_QUEUED_STATIONS];
    int num_stations = read_station_sequence_from_user(station_queue, MAX_QUEUED_STATIONS);

    if (num_stations < 2) {
        printf("Error: Need at least a start station and one destination!\n");
        return 1;
    }

    printf("\nEnter starting orientation (0=N, 1=E, 2=S, 3=W): ");
    int start_dir;
    scanf("%d", &start_dir);

    int start_row, start_col;
    if (!get_station_coordinates(station_queue[0], &start_row, &start_col)) {
        printf("Error: Invalid start station ID.\n");
        return 1;
    }

    State actual_robot = {start_row, start_col, (Direction)start_dir};
    char status_msg[256] = "Initialized.";
    bool first_forward_omitted = false; 

    wait_for_handshake(h_serial);

    printf("Press Enter to start sequence: ");
    wait_for_user_to_press_enter();

    // if placed facing outwards, turnaround immediately just like an intermediate station
    // this logic is incorrect
    if (is_facing_outwards(station_queue[0], start_dir)) {
        State dummy_target = actual_robot; // Local dummy target for display
        turn_around_at_station(h_serial, &state, &actual_robot, dummy_target, status_msg);
        sprintf(status_msg, "Start turnaround complete. Ready to move.");
    }

    bool visited[MAX_QUEUED_STATIONS] = {false};
    visited[0] = true; // start station is implicitly visited

    CommandItem planned_path[256];
    int planned_path_len = 0;
    int current_cmd_idx = 0;
    
    flight_count = 0;
    flight_head = 0;

    int current_target_id = -1;
    State target = {0, 0, NORTH};

    while (true) {
        // 1. path calculation
        bool needs_path = (current_cmd_idx == planned_path_len && flight_count == 0);
        
        if (needs_path) {
            // Check if we just reached the target
            if (current_target_id != -1 && is_target_at(actual_robot.row, actual_robot.col, target)) {
                for (int i = 1; i < num_stations; i++) {
                    if (station_queue[i] == current_target_id) visited[i] = true;
                }
                
                int unvisited_count = 0;
                for (int i = 1; i < num_stations; i++) {
                    if (!visited[i]) unvisited_count++;
                }

                if (unvisited_count == 0) {
                    send_to_robot(h_serial, 'x'); 
                    sprintf(status_msg, "Final Station %d Reached. Sequence Complete!", current_target_id);
                    update_display(&state, actual_robot, target, status_msg);
                    break;
                } else {
                    handle_intermediate_station_logic(h_serial, current_target_id, status_msg, 
                        &state, &actual_robot, target, &first_forward_omitted);
                }
                current_target_id = -1; // Force re-evaluation of target
            }

            // Optimize remaining unvisited stations
            optimize_remaining_stations(&state, actual_robot, station_queue, visited, num_stations);
            
            int next_unvisited_idx = -1;
            for (int i = 1; i < num_stations; i++) {
                if (!visited[i]) {
                    next_unvisited_idx = i;
                    break;
                }
            }
            
            if (next_unvisited_idx == -1) break; // Safety fallback
            
            int new_target_id = station_queue[next_unvisited_idx];
            
            if (new_target_id != current_target_id) {
                current_target_id = new_target_id;
                get_station_coordinates(current_target_id, &target.row, &target.col);
                sprintf(status_msg, "Targeting Station %d...", current_target_id);
            }

            State end_state = astar_search(&state, actual_robot, target);
            if (end_state.row == -1) {
                sprintf(status_msg, "Oops, no valid route exists to Station %d.", current_target_id);
                update_display(&state, actual_robot, target, status_msg);
                return 1; 
            }

            build_command_sequence(&state, actual_robot, end_state, planned_path, &planned_path_len);
            current_cmd_idx = 0;

            // handle first command omission logic
            if (!first_forward_omitted && planned_path_len > 0 && planned_path[0].cmd == 'f') {
                first_forward_omitted = true;
                actual_robot = planned_path[0].resulting_state;
                current_cmd_idx++;
                sprintf(status_msg, "Omitted first 'f' command. Internally moved to cell (%d, %d).", actual_robot.row, actual_robot.col);
            }
        }

        // 2. queue: fill hardware buffer
        while (flight_count < MAX_QUEUE_SIZE && current_cmd_idx < planned_path_len) {
            CommandItem next_cmd = planned_path[current_cmd_idx++];
            
            // if 'x' doesn't return a 'D', we send it blindly just before 'l' or 'r'
            if (!wait_for_d_on_x && (next_cmd.cmd == 'l' || next_cmd.cmd == 'r')) {
                send_to_robot(h_serial, 'x');
            }
            
            send_to_robot(h_serial, next_cmd.cmd);
            push_flight(next_cmd);
            
            sprintf(status_msg, "Sent '%c'. Pipelined commands in flight: %d", next_cmd.cmd, flight_count);
        }

        // 3. execution / receiving stage
        if (flight_count > 0) {
            char response = get_robot_response(h_serial);

            // analyze trailing logic
            if (response == 'D' || response == 'd') {
                Sleep(50);
                if (check_for_trailing_obstacle(h_serial)) {
                    response = 'O'; 
                }
            }

            if (response == 'D' || response == 'd') {
                CommandItem finished = pop_flight();
                
                if (finished.cmd == 'x') {
                    sprintf(status_msg, "Exited node.");
                } else if (finished.cmd == 'b') {
                    // robot reversed back to the crossing. 
                    // state remains identical to what it was before the obstacle.
                    sprintf(status_msg, "Reversed back to crossing (%d, %d).", actual_robot.row, actual_robot.col);
                } else if (is_turning_command(finished.cmd)) {
                    actual_robot.direction = finished.resulting_state.direction;
                    sprintf(status_msg, "Rotated to face %c.", direction_chars[actual_robot.direction]);
                } else {
                    actual_robot = finished.resulting_state;
                    sprintf(status_msg, "Successfully moved to cell (%d, %d).", actual_robot.row, actual_robot.col);
                }
                update_display(&state, actual_robot, target, status_msg);
            }
            else if (response == 'W' || response == 'w') {
                CommandItem executing = peek_flight();
                
                // SAFETY CATCH: Obstacles can only block forward movement.
                if (executing.cmd != 'f') {
                    sprintf(status_msg, "WARNING: Hardware sent 'W' during a turn ('%c'). Ignoring...", executing.cmd);
                    update_display(&state, actual_robot, target, status_msg);
                    continue; 
                }

                // NORMAL LONG-RANGE RADAR LOGIC
                int dr[] = {-1, 0, 1, 0}; 
                int dc[] = {0, 1, 0, -1};
                int far_road_row = executing.resulting_state.row + dr[executing.resulting_state.direction];
                int far_road_col = executing.resulting_state.col + dc[executing.resulting_state.direction];
                
                state.grid[far_road_row][far_road_col] = -1;
                sprintf(status_msg, "RADAR: Wall seen ahead at (%d, %d)! Rerouting...", far_road_row, far_road_col);

                planned_path_len = 0;
                current_cmd_idx = 0;
                flight_count = 1; // retain executing command safely bringing it to the crossing
                update_display(&state, actual_robot, target, status_msg);
            }
            else if (response == 'O' || response == 'o') {
                CommandItem failed = peek_flight();

                if (failed.cmd == 'f') {
                    // flush pipeline completely as the forward move failed
                    flight_count = 0;
                    flight_head = 0;
                    planned_path_len = 0; 
                    current_cmd_idx = 0;

                    state.grid[failed.resulting_state.row][failed.resulting_state.col] = -1;
                    sprintf(status_msg, "OBSTACLE at (%d, %d)! Reversing to crossing...", failed.resulting_state.row, failed.resulting_state.col);

                    send_to_robot(h_serial, 'b'); 
                    
                    CommandItem reverse_cmd;
                    reverse_cmd.cmd = 'b';
                    reverse_cmd.resulting_state = actual_robot; // logically stays the same
                    push_flight(reverse_cmd);
                    
                } else {
                    // Do not flush in-flight pipeline, let hardware finish previously queued items.
                    // Only clear the planned path so we recalculate when the queue empties.
                    planned_path_len = 0; 
                    current_cmd_idx = 0;

                    // The non-forward command completed but detected an obstacle ahead, 
                    // so we pop it and apply its state change.
                    CommandItem finished = pop_flight();
                    if (is_turning_command(finished.cmd)) {
                        actual_robot.direction = finished.resulting_state.direction;
                    }

                    int dr[] = {-1, 0, 1, 0}; 
                    int dc[] = {0, 1, 0, -1};
                    int obs_row = actual_robot.row + dr[actual_robot.direction];
                    int obs_col = actual_robot.col + dc[actual_robot.direction];
                    if (obs_row >= 0 && obs_row < GRID_SIZE && obs_col >= 0 && obs_col < GRID_SIZE) {
                        state.grid[obs_row][obs_col] = -1;
                    }
                    sprintf(status_msg, "OBSTACLE DETECTED at (%d, %d)! Noted.", obs_row, obs_col);
                }

                update_display(&state, actual_robot, target, status_msg);
            }
            else if (response == 'A' || response == 'a') {
                sprintf(status_msg, "Move was acknowledged (safely entered queue).");
                update_display(&state, actual_robot, target, status_msg);
            }
        }
    }

    return 0;
}
