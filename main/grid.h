#pragma once
#include <stdbool.h>
#include <stdint.h>

#define GRID_SIDE 21
#define GRID_CENTER (GRID_SIDE / 2)
#define GRID_COUNT (GRID_SIDE * GRID_SIDE)

typedef enum { CELL_UNKNOWN, CELL_FREE, CELL_BLOCKED } cell_t;
typedef enum { NORTH, EAST, SOUTH, WEST } heading_t;
typedef struct { int x, y; } cell_pos_t;
typedef struct {
    uint8_t cells[GRID_COUNT];
    uint8_t scans[GRID_COUNT];
} grid_t;

enum { GRID_HEADINGS = 4, GRID_STATES = GRID_COUNT * GRID_HEADINGS };
typedef struct {
    int step_ms, left_ms, right_ms;
} grid_travel_time_t;
typedef struct {
    uint32_t cost[GRID_STATES];
    uint16_t heap[GRID_STATES], heap_position[GRID_STATES];
    uint8_t first_heading[GRID_STATES];
    unsigned heap_size;
} grid_route_workspace_t;
typedef struct {
    cell_pos_t step, target;
    heading_t scan_heading;
} grid_route_t;

bool grid_contains(cell_pos_t cell);
bool grid_equal(cell_pos_t a, cell_pos_t b);
cell_pos_t grid_offset(cell_pos_t from, heading_t heading);
heading_t grid_bearing(cell_pos_t from, cell_pos_t toward);
heading_t grid_heading_by_turn(heading_t from, unsigned order);
cell_t grid_get(const grid_t *grid, cell_pos_t cell);
void grid_set(grid_t *grid, cell_pos_t cell, cell_t state);
uint8_t grid_scans(const grid_t *grid, cell_pos_t cell);
uint8_t grid_pending_scans(const grid_t *grid, cell_pos_t cell, uint8_t skipped);
void grid_revalidate_scans(grid_t *grid);
void grid_mark_scanned(grid_t *grid, cell_pos_t cell, heading_t heading);
void grid_observe(grid_t *grid, cell_pos_t start, heading_t heading, int cm, int cell_cm,
                  int clearance_cm, bool preserve_obstacles);
int grid_turn_time(heading_t from, heading_t toward, grid_travel_time_t travel);
bool grid_find_route(const grid_t *grid, cell_pos_t start, heading_t facing, const cell_pos_t *goal,
                     const uint8_t *skipped, grid_travel_time_t travel,
                     grid_route_workspace_t *workspace, grid_route_t *route);
bool grid_find_unvisited(const grid_t *grid, cell_pos_t start, heading_t facing, const uint8_t *visits,
                         const uint8_t *skipped, grid_travel_time_t travel,
                         grid_route_workspace_t *workspace, grid_route_t *route);
