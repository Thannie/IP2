#include "router.h"
#include <stdlib.h>
#include <stdbool.h>
#include "consts.h"


#define HEAP_CAPACITY (GRID_SIZE * GRID_SIZE * DIRECTIONS * 4) // 4 reinsertions

int abs_val(int x) { return x < 0 ? -x : x; }
int manhattan_dist(State p1, State p2) { return abs_val(p1.row - p2.row) + abs_val(p1.col - p2.col); }

typedef struct {
    State state;
    int f;
} HeapEntry;

typedef struct {
    HeapEntry data[HEAP_CAPACITY];
    int size;
} MinHeap;

void swap_heap_entries(HeapEntry *a, HeapEntry *b) {
    HeapEntry temp = *a;
    *a = *b;
    *b = temp;
}

static void sift_heap_up(MinHeap *heap, int index) {
    while (index > 0) {
        int parent = (index - 1) / 2;
        if (heap->data[parent].f <= heap->data[index].f) break;
        swap_heap_entries(&heap->data[parent], &heap->data[index]);
        index = parent;
    }
}

static void sift_heap_down(MinHeap *heap, int index) {
    while (true) {
        int left  = 2 * index + 1;
        int right = 2 * index + 2;
        int smallest = index;

        if (left  < heap->size && heap->data[left].f  < heap->data[smallest].f) smallest = left;
        if (right < heap->size && heap->data[right].f < heap->data[smallest].f) smallest = right;
        if (smallest == index) break;

        swap_heap_entries(&heap->data[smallest], &heap->data[index]);
        index = smallest;
    }
}

static void heap_push(MinHeap *heap, State state, int f) {
    int index = heap->size++;
    heap->data[index] = (HeapEntry){state, f};
    sift_heap_up(heap, index);
}

static HeapEntry heap_pop(MinHeap *heap) {
    HeapEntry top = heap->data[0];
    heap->data[0] = heap->data[--heap->size];
    sift_heap_down(heap, 0);
    return top;
}

int get_initial_cell_value(int i, int j) {
    bool is_station_road = ((i == 0 || i == 12 || i == 1 || i == 11) && (j == 4 || j == 6 || j == 8));
    bool is_vertical_station_road = ((j == 0 || j == 12 || j == 1 || j == 11) && (i == 4 || i == 6 || i == 8));
    bool is_inner_grid_road = (i >= 2 && i <= 10 && j >= 2 && j <= 10 && (i % 2 == 0 || j % 2 == 0));
    
    if (is_station_road || is_vertical_station_road || is_inner_grid_road) return 0;
    return -1;
}

void init_grid(AStarState *state) {
    for (int row = 0; row < GRID_SIZE; row++) {
        for (int col = 0; col < GRID_SIZE; col++) {
            state->grid[row][col] = get_initial_cell_value(row, col);
        }
    }
}

void reset_search_nodes(AStarState *state) {
    for (int row = 0; row < GRID_SIZE; row++) {
        for (int col = 0; col < GRID_SIZE; col++) {
            for (int direction = 0; direction < DIRECTIONS; direction++) {
                state->nodes[row][col][direction].g = 0;
                state->nodes[row][col][direction].f = 0;
                state->nodes[row][col][direction].parent = (State){-1, -1, NORTH};
                state->nodes[row][col][direction].status = 0;
            }
        }
    }
}

bool is_node_closed(Node *node) {
    return node->status == 2;
}

bool has_reached_target(State current, State target) {
    return current.row == target.row && current.col == target.col;
}

int calculate_minimal_turns(Direction current_dir, Direction next_dir) {
    int turn_diff = abs_val(next_dir - current_dir);
    return (turn_diff > 2) ? 1 : turn_diff;
}

int calculate_move_cost(Direction current_dir, Direction next_dir) {
    int turns = calculate_minimal_turns(current_dir, next_dir);

    
    return HEAVY_DISTANCE_COST + (turns * LIGHT_TURN_COST);
}

State astar_search(AStarState *state, State start, State target) {
    reset_search_nodes(state);

    MinHeap heap = {.size = 0};

    int start_f = manhattan_dist(start, target) * HEAVY_DISTANCE_COST;
    state->nodes[start.row][start.col][start.direction].g = 0;
    state->nodes[start.row][start.col][start.direction].f = start_f;
    state->nodes[start.row][start.col][start.direction].status = 1;
    heap_push(&heap, start, start_f);

    int dr[] = {-1, 0, 1, 0}; 
    int dc[] = {0, 1, 0, -1};

    while (heap.size > 0) {
        HeapEntry entry = heap_pop(&heap);
        State current = entry.state;

        Node *current_node = &state->nodes[current.row][current.col][current.direction];
        
        if (is_node_closed(current_node)) continue;
        current_node->status = 2;

        if (has_reached_target(current, target)) return current; 

        for (int next_dir = 0; next_dir < DIRECTIONS; next_dir++) {
            int next_row = current.row + dr[next_dir];
            int next_col = current.col + dc[next_dir];

            bool out_of_bounds = next_row < 0 || next_row >= GRID_SIZE || next_col < 0 || next_col >= GRID_SIZE;
            if (out_of_bounds || state->grid[next_row][next_col] == -1) continue;

            Node *neighbor = &state->nodes[next_row][next_col][next_dir];
            if (is_node_closed(neighbor)) continue;

            int move_cost = calculate_move_cost(current.direction, next_dir);
            int tentative_g = current_node->g + move_cost;

            if (neighbor->status == 0 || tentative_g < neighbor->g) {
                neighbor->parent = current;
                neighbor->g = tentative_g;
                neighbor->f = tentative_g + (manhattan_dist((State){next_row, next_col, next_dir}, target) * HEAVY_DISTANCE_COST);
                neighbor->status = 1;
                heap_push(&heap, (State){next_row, next_col, next_dir}, neighbor->f);
            }
        }
    }

    return (State){-1, -1, NORTH};
}

bool states_are_equal(State a, State b) {
    return a.row == b.row && a.col == b.col && a.direction == b.direction;
}

State get_next_move(AStarState *state, State start, State end_state) {
    State current = end_state;
    State next_move = current;

    while (!states_are_equal(current, start)) {
        next_move = current;
        current = state->nodes[current.row][current.col][current.direction].parent;
    }
    return next_move;
}

char get_command(State current, State next) {
    if (next.direction == current.direction) return 'f'; 
    if (next.direction == (current.direction + 1) % DIRECTIONS) return 'r'; 
    if (next.direction == (current.direction + 3) % DIRECTIONS) return 'l'; 
    return 'u'; 
}
