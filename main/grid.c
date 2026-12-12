#include "grid.h"
#include <stddef.h>

static int index_of(cell_pos_t cell) { return cell.y * GRID_SIDE + cell.x; }
static cell_pos_t from_index(int i) { return (cell_pos_t){i % GRID_SIDE, i / GRID_SIDE}; }

bool grid_contains(cell_pos_t cell)
{
    return cell.x >= 0 && cell.x < GRID_SIDE && cell.y >= 0 && cell.y < GRID_SIDE;
}

bool grid_equal(cell_pos_t a, cell_pos_t b) { return a.x == b.x && a.y == b.y; }

cell_pos_t grid_offset(cell_pos_t from, heading_t heading)
{
    static const int dx[] = {0, 1, 0, -1};
    static const int dy[] = {-1, 0, 1, 0};
    return (cell_pos_t){from.x + dx[heading], from.y + dy[heading]};
}

heading_t grid_bearing(cell_pos_t from, cell_pos_t toward)
{
    if (toward.x > from.x) return EAST;
    if (toward.x < from.x) return WEST;
    return toward.y > from.y ? SOUTH : NORTH;
}

heading_t grid_heading_by_turn(heading_t from, unsigned order)
{
    static const int turns[] = {0, 1, 3, 2};
    return (from + turns[order]) % 4;
}

cell_t grid_get(const grid_t *grid, cell_pos_t cell)
{
    return grid_contains(cell) ? (cell_t)grid->cells[index_of(cell)] : CELL_BLOCKED;
}

void grid_set(grid_t *grid, cell_pos_t cell, cell_t state)
{
    if (grid_contains(cell)) grid->cells[index_of(cell)] = state;
}

uint8_t grid_scans(const grid_t *grid, cell_pos_t cell)
{
    return grid_contains(cell) ? grid->scans[index_of(cell)] : 15;
}

uint8_t grid_pending_scans(const grid_t *grid, cell_pos_t cell, uint8_t skipped)
{
    uint8_t pending = 0;
    uint8_t scanned = grid_scans(grid, cell) | skipped;
    for (heading_t heading = NORTH; heading <= WEST; ++heading) {
        if (!(scanned & (1u << heading)) && grid_get(grid, grid_offset(cell, heading)) == CELL_UNKNOWN) {
            pending |= 1u << heading;
        }
    }
    return pending;
}

void grid_revalidate_scans(grid_t *grid)
{
    // Older maps could mark a timed-out scan complete without ever observing
    // its first cell. A successful metric scan always sets that cell's state.
    for (int i = 0; i < GRID_COUNT; ++i) {
        if (!grid->scans[i]) continue;
        for (heading_t heading = NORTH; heading <= WEST; ++heading) {
            cell_pos_t neighbor = grid_offset(from_index(i), heading);
            if (grid_get(grid, neighbor) == CELL_UNKNOWN) {
                grid->scans[i] &= (uint8_t)~(1u << heading);
            }
        }
    }
}

void grid_mark_scanned(grid_t *grid, cell_pos_t cell, heading_t heading)
{
    if (grid_contains(cell)) grid->scans[index_of(cell)] |= (uint8_t)(1u << heading);
}

void grid_observe(grid_t *grid, cell_pos_t start, heading_t heading, int cm, int cell_cm,
                  int clearance_cm, bool preserve_obstacles)
{
    if (cm <= 0 || cell_cm <= 0) return;
    cell_pos_t cell = start;
    for (int i = 1; i < GRID_SIDE; ++i) {
        cell = grid_offset(cell, heading);
        if (!grid_contains(cell)) break;
        if (preserve_obstacles && grid_get(grid, cell) == CELL_BLOCKED) break;
        if (i * cell_cm + clearance_cm <= cm) {
            grid_set(grid, cell, CELL_FREE);
        } else {
            // Treat any cell without traversal clearance as blocked along this ray.
            grid_set(grid, cell, CELL_BLOCKED);
            break;
        }
    }
}

int grid_turn_time(heading_t from, heading_t toward, grid_travel_time_t travel)
{
    int delta = (toward + GRID_HEADINGS - from) % GRID_HEADINGS;
    if (delta == 0) return 0;
    if (delta == 1) return travel.right_ms;
    if (delta == 3) return travel.left_ms;
    return 2 * (travel.left_ms < travel.right_ms ? travel.left_ms : travel.right_ms);
}

static void heap_place(grid_route_workspace_t *work, unsigned index, uint16_t state)
{
    work->heap[index] = state;
    work->heap_position[state] = index;
}

static void heap_offer(grid_route_workspace_t *work, uint16_t state)
{
    unsigned index = work->heap_position[state];
    if (index == UINT16_MAX) index = work->heap_size++;
    while (index) {
        unsigned parent = (index - 1) / 2;
        uint16_t above = work->heap[parent];
        if (work->cost[above] <= work->cost[state]) break;
        heap_place(work, index, above);
        index = parent;
    }
    heap_place(work, index, state);
}

static uint16_t heap_pop(grid_route_workspace_t *work)
{
    uint16_t minimum = work->heap[0];
    uint16_t last = work->heap[--work->heap_size];
    if (work->heap_size) {
        unsigned index = 0;
        while (2 * index + 1 < work->heap_size) {
            unsigned child = 2 * index + 1;
            if (child + 1 < work->heap_size && work->cost[work->heap[child + 1]] < work->cost[work->heap[child]]) {
                ++child;
            }
            if (work->cost[last] <= work->cost[work->heap[child]]) break;
            heap_place(work, index, work->heap[child]);
            index = child;
        }
        heap_place(work, index, last);
    }
    work->heap_position[minimum] = UINT16_MAX;
    return minimum;
}

static bool find_route(const grid_t *grid, cell_pos_t start, heading_t facing, const cell_pos_t *goal,
                       const uint8_t *visits, const uint8_t *skipped, grid_travel_time_t travel,
                       grid_route_workspace_t *work, grid_route_t *route)
{
    if (grid_get(grid, start) != CELL_FREE || (goal && grid_get(grid, *goal) != CELL_FREE)) return false;
    for (int i = 0; i < GRID_STATES; ++i) {
        work->cost[i] = UINT32_MAX;
        work->heap_position[i] = UINT16_MAX;
    }
    work->heap_size = 0;
    uint16_t root = index_of(start) * GRID_HEADINGS + facing;
    work->cost[root] = 0;
    heap_offer(work, root);
    uint32_t best = UINT32_MAX;
    while (work->heap_size) {
        uint16_t state = heap_pop(work);
        uint32_t elapsed = work->cost[state];
        if (elapsed >= best) break;
        int index = state / GRID_HEADINGS;
        heading_t arrival = state % GRID_HEADINGS;
        cell_pos_t cell = from_index(index);
        cell_pos_t first = state == root ? start : grid_offset(start, work->first_heading[state]);
        if (goal && grid_equal(cell, *goal)) {
            *route = (grid_route_t){.step = first, .target = cell};
            return true;
        }
        uint8_t unavailable = skipped ? skipped[index] : 0;
        uint8_t pending = goal || visits ? 0 : grid_pending_scans(grid, cell, unavailable);
        for (unsigned i = 0; i < GRID_HEADINGS; ++i) {
            heading_t direction = grid_heading_by_turn(arrival, i);
            uint32_t oriented = elapsed + grid_turn_time(arrival, direction, travel);
            if ((pending & (1u << direction)) && oriented < best) {
                best = oriented;
                *route = (grid_route_t){.step = first, .target = cell, .scan_heading = direction};
            }
            if (unavailable & (1u << direction)) continue;
            cell_pos_t neighbor = grid_offset(cell, direction);
            cell_t kind = grid_get(grid, neighbor);
            if (kind == CELL_BLOCKED) continue;
            uint32_t cost = oriented + travel.step_ms;
            // Roaming may approach an unknown cell, but can never plan through it.
            if (visits && !visits[index_of(neighbor)]) {
                if (cost < best) {
                    best = cost;
                    *route = (grid_route_t){.step = state == root ? neighbor : first, .target = neighbor};
                }
                continue;
            }
            if (kind != CELL_FREE) continue;
            uint16_t next = index_of(neighbor) * GRID_HEADINGS + direction;
            if (cost >= best || cost >= work->cost[next]) continue;
            work->cost[next] = cost;
            work->first_heading[next] = state == root ? direction : work->first_heading[state];
            heap_offer(work, next);
        }
    }
    return best != UINT32_MAX;
}

bool grid_find_route(const grid_t *grid, cell_pos_t start, heading_t facing, const cell_pos_t *goal,
                     const uint8_t *skipped, grid_travel_time_t travel,
                     grid_route_workspace_t *work, grid_route_t *route)
{
    return find_route(grid, start, facing, goal, NULL, skipped, travel, work, route);
}

bool grid_find_unvisited(const grid_t *grid, cell_pos_t start, heading_t facing, const uint8_t *visits,
                         const uint8_t *skipped, grid_travel_time_t travel,
                         grid_route_workspace_t *work, grid_route_t *route)
{
    return find_route(grid, start, facing, NULL, visits, skipped, travel, work, route);
}
