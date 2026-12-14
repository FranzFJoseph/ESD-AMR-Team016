#include "amr_plan.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define GRID_WORDS ((AMR_MAP_CELLS + 31) / 32)
#define GRID_BLOCKS ((GRID_WORDS + 31) / 32)
#define PREFERRED_EXTRA_MM 50
#define OPEN_BUCKETS 3u
#define REJECT_RADIUS_M (3.0f * AMR_CELL_M)
/* Same-f successors that step toward the goal. Depth-first order reaches the
 * goal before the rest of the equal-f contour is expanded. */
#define HOT_CAP 512u
/* Grid corners before string-pull. A long diagonal records one corner per
 * cell; the published path is shortened to NAV_MAX_WAYPOINTS afterwards. */
#define RAW_CORNER_CAP 1024u

typedef struct {
    uint32_t words[GRID_WORDS];
    uint32_t blocks[GRID_BLOCKS];
} GridBits;

static GridBits clearance;
static GridBits preferred;
static GridBits closed;
static GridBits open[OPEN_BUCKETS];
static uint8_t parent[(AMR_MAP_CELLS + 3) / 4];
static uint16_t hot[HOT_CAP];
static unsigned hot_count;
static NavPoint smooth_raw[RAW_CORNER_CAP + 1u];
static NavPoint smooth_kept[NAV_MAX_WAYPOINTS];

static struct {
    int radius_mm, hard_cells, preferred_cells;
    int8_t hard[AMR_MAP_SIZE], preferred[AMR_MAP_SIZE];
} footprint;

/* Neighbors are indexed so the opposite direction is (direction ^ 1). */
static const int8_t dx[4] = {1, -1, 0, 0};
static const int8_t dy[4] = {0, 0, 1, -1};
static int absolute(int value)
{
    return value < 0 ? -value : value;
}

static int manhattan(int x1, int y1, int x2, int y2)
{
    return absolute(x1 - x2) + absolute(y1 - y2);
}

static unsigned cell_index(int x, int y)
{
    return (unsigned)y * AMR_MAP_SIZE + (unsigned)x;
}

typedef struct {
    int x, y, end_x, end_y;
    unsigned dir_x, dir_y;
    float at_x, at_y, delta_x, delta_y;
} SegmentCells;

static bool segment_cells(NavPoint from, NavPoint to, SegmentCells *cells)
{
    if (!AmrMapWorldToCell(from.x_m, from.y_m, &cells->x, &cells->y) ||
        !AmrMapWorldToCell(to.x_m, to.y_m, &cells->end_x, &cells->end_y)) return false;

    const float from_x = (from.x_m - AMR_MAP_ORIGIN_M) / AMR_CELL_M;
    const float from_y = (from.y_m - AMR_MAP_ORIGIN_M) / AMR_CELL_M;
    const float to_x = (to.x_m - AMR_MAP_ORIGIN_M) / AMR_CELL_M;
    const float to_y = (to.y_m - AMR_MAP_ORIGIN_M) / AMR_CELL_M;
    cells->dir_x = cells->end_x > cells->x ? 0u : 1u;
    cells->dir_y = cells->end_y > cells->y ? 2u : 3u;
    cells->delta_x = cells->x == cells->end_x ? 0.0f : 1.0f / fabsf(to_x - from_x);
    cells->delta_y = cells->y == cells->end_y ? 0.0f : 1.0f / fabsf(to_y - from_y);
    const float edge_x = cells->x + (cells->dir_x == 0u ? 1 : 0);
    const float edge_y = cells->y + (cells->dir_y == 2u ? 1 : 0);
    cells->at_x = fabsf(edge_x - from_x) * cells->delta_x;
    cells->at_y = fabsf(edge_y - from_y) * cells->delta_y;
    return true;
}

static bool next_cell_step(SegmentCells *cells, AmrPlanBlockedStep *step)
{
    if (cells->x == cells->end_x && cells->y == cells->end_y) return false;
    const bool cross_x = cells->x != cells->end_x &&
                         (cells->y == cells->end_y || cells->at_x <= cells->at_y);
    const unsigned direction = cross_x ? cells->dir_x : cells->dir_y;
    *step = (AmrPlanBlockedStep){(uint16_t)cell_index(cells->x, cells->y), (uint8_t)direction};
    cells->x += dx[direction];
    cells->y += dy[direction];
    if (cross_x) cells->at_x += cells->delta_x;
    else cells->at_y += cells->delta_y;
    return true;
}

static bool step_blocked(AmrPlanBlockedStep step, const AmrPlanBlockedStep *blocked,
                         uint8_t count)
{
    for (unsigned i = 0; i < count; ++i) {
        if (blocked[i].cell == step.cell && blocked[i].direction == step.direction) return true;
    }
    return false;
}

static bool valid_path(const NavPose *pose, const NavPath *path, uint16_t index)
{
    return pose != NULL && path != NULL && index < path->count &&
           path->count <= NAV_MAX_WAYPOINTS;
}

bool AmrPlanFirstStep(const NavPose *pose, const NavPath *path, uint16_t waypoint_index,
                       AmrPlanBlockedStep *step)
{
    if (step == NULL || !valid_path(pose, path, waypoint_index)) return false;
    NavPoint from = {pose->x_m, pose->y_m};
    bool skipping_reached = true;
    for (unsigned i = waypoint_index; i < path->count; ++i) {
        const NavPoint to = path->points[i];
        const float tolerance = i + 1u == path->count ? NAV_ENDPOINT_TOLERANCE_M :
                                                       NAV_WAYPOINT_TOLERANCE_M;
        SegmentCells cells;
        if (!segment_cells(from, to, &cells)) return false;
        if (skipping_reached && hypotf(to.x_m - from.x_m, to.y_m - from.y_m) <= tolerance) continue;
        skipping_reached = false;
        if (next_cell_step(&cells, step)) return true;
        from = to;
    }
    return false;
}

bool AmrPlanPathAvoids(const NavPose *pose, const NavPath *path, uint16_t waypoint_index,
                        const AmrPlanBlockedStep *blocked, uint8_t blocked_count)
{
    if (!valid_path(pose, path, waypoint_index) || (blocked == NULL && blocked_count != 0u)) return false;
    NavPoint from = {pose->x_m, pose->y_m};
    for (unsigned i = waypoint_index; i < path->count; ++i) {
        const NavPoint to = path->points[i];
        SegmentCells cells;
        if (!segment_cells(from, to, &cells)) return false;
        AmrPlanBlockedStep step;
        while (next_cell_step(&cells, &step)) {
            if (step_blocked(step, blocked, blocked_count)) return false;
        }
        from = to;
    }
    return true;
}

static bool bits_has(const GridBits *bits, unsigned index)
{
    return (bits->words[index / 32u] & (UINT32_C(1) << (index % 32u))) != 0;
}

static void bits_add(GridBits *bits, unsigned index)
{
    unsigned word = index / 32u;
    bits->words[word] |= UINT32_C(1) << (index % 32u);
    bits->blocks[word / 32u] |= UINT32_C(1) << (word % 32u);
}

static void bits_remove(GridBits *bits, unsigned index)
{
    unsigned word = index / 32u;
    bits->words[word] &= ~(UINT32_C(1) << (index % 32u));
    if (bits->words[word] == 0) {
        bits->blocks[word / 32u] &= ~(UINT32_C(1) << (word % 32u));
    }
}

/* Word updates used while building clearance. Block summaries are rebuilt once. */
static void bits_mark(GridBits *bits, unsigned index)
{
    bits->words[index / 32u] |= UINT32_C(1) << (index % 32u);
}

static void bits_unmark(GridBits *bits, unsigned index)
{
    bits->words[index / 32u] &= ~(UINT32_C(1) << (index % 32u));
}

static void bits_index_blocks(GridBits *bits)
{
    memset(bits->blocks, 0, sizeof bits->blocks);
    for (unsigned word = 0; word < GRID_WORDS; ++word) {
        if (bits->words[word] != 0) {
            bits->blocks[word / 32u] |= UINT32_C(1) << (word % 32u);
        }
    }
}

static void hot_reset(void)
{
    hot_count = 0u;
}

static void hot_push(unsigned cell)
{
    if (hot_count < HOT_CAP) hot[hot_count++] = (uint16_t)cell;
}

static bool hot_pop(unsigned bucket, unsigned *cell)
{
    while (hot_count > 0u) {
        unsigned candidate = hot[--hot_count];
        if (bits_has(&open[bucket], candidate)) {
            *cell = candidate;
            return true;
        }
    }
    return false;
}

static bool bits_first(const GridBits *bits, unsigned *index)
{
    for (unsigned block = 0; block < GRID_BLOCKS; ++block) {
        if (bits->blocks[block] != 0) {
            unsigned word = block * 32u + (unsigned)__builtin_ctz(bits->blocks[block]);
            *index = word * 32u + (unsigned)__builtin_ctz(bits->words[word]);
            return true;
        }
    }
    return false;
}

static void set_parent(unsigned index, unsigned direction)
{
    unsigned shift = 2u * (index % 4u);
    parent[index / 4u] = (uint8_t)((parent[index / 4u] & ~(3u << shift)) |
                                    (direction << shift));
}

/* Occupied cells are squares. Use the distance to a cell's nearest edge. */
static int clearance_span(int row, int radius, int extent)
{
    const int y = row == 0 ? 0 : AMR_CELL_MM * row - AMR_CELL_MM / 2;
    for (int col = extent; col >= 0; --col) {
        const int x = col == 0 ? 0 : AMR_CELL_MM * col - AMR_CELL_MM / 2;
        if (x * x + y * y <= radius * radius) return col;
    }
    return -1;
}

static void init_footprint(void)
{
    if (footprint.radius_mm != 0) return;
    footprint.radius_mm = (int)NavBodyClearanceRadiusMm();
    const int preferred_radius = footprint.radius_mm + PREFERRED_EXTRA_MM;
    footprint.hard_cells = (footprint.radius_mm + AMR_CELL_MM / 2) / AMR_CELL_MM;
    footprint.preferred_cells = (preferred_radius + AMR_CELL_MM / 2) / AMR_CELL_MM;
    for (int row = 0; row <= footprint.preferred_cells; ++row) {
        footprint.hard[row] = (int8_t)clearance_span(row, footprint.radius_mm, footprint.hard_cells);
        footprint.preferred[row] = (int8_t)clearance_span(row, preferred_radius, footprint.preferred_cells);
    }
}

static bool inside_clearance_border(int x, int y)
{
    return x >= footprint.hard_cells && y >= footprint.hard_cells &&
           x < AMR_MAP_SIZE - footprint.hard_cells && y < AMR_MAP_SIZE - footprint.hard_cells;
}

static void build_clearance(const AmrMap *map)
{
    memset(&clearance, 0, sizeof clearance);
    for (int y = footprint.hard_cells; y < (int)AMR_MAP_SIZE - footprint.hard_cells; ++y) {
        unsigned begin = cell_index(footprint.hard_cells, y);
        unsigned end = cell_index((int)AMR_MAP_SIZE - footprint.hard_cells, y);
        for (unsigned index = begin; index < end; ++index) bits_mark(&clearance, index);
    }
    preferred = clearance;
    for (int y = 0; y < (int)AMR_MAP_SIZE; ++y) {
        for (int x = 0; x < (int)AMR_MAP_SIZE; ++x) {
            if (AmrMapCell(map, x, y) != AMR_CELL_OCCUPIED) continue;
            for (int row = -footprint.preferred_cells; row <= footprint.preferred_cells; ++row) {
                int abs_row = absolute(row);
                int soft_width = footprint.preferred[abs_row];
                int hard_width = footprint.hard[abs_row];
                for (int col = -soft_width; col <= soft_width; ++col) {
                    if (inside_clearance_border(x + col, y + row)) {
                        unsigned index = cell_index(x + col, y + row);
                        bits_unmark(&preferred, index);
                        if (absolute(col) <= hard_width) bits_unmark(&clearance, index);
                    }
                }
            }
        }
    }
    bits_index_blocks(&clearance);
    bits_index_blocks(&preferred);
}

static bool footprint_clear(const AmrMap *map, NavPoint at, int x, int y)
{
    const float radius = 0.001f * footprint.radius_mm;
    if (at.x_m - radius < AMR_MAP_ORIGIN_M || at.x_m + radius >= AMR_MAP_LIMIT_M ||
        at.y_m - radius < AMR_MAP_ORIGIN_M || at.y_m + radius >= AMR_MAP_LIMIT_M) return false;

    const int extent = footprint.hard_cells + 1;
    for (int row = y - extent; row <= y + extent; ++row) {
        for (int col = x - extent; col <= x + extent; ++col) {
            if (AmrMapCell(map, col, row) != AMR_CELL_OCCUPIED) continue;
            const NavPoint centre = AmrMapCellCenter(col, row);
            const float x_gap = fmaxf(0.0f, fabsf(at.x_m - centre.x_m) - 0.5f * AMR_CELL_M);
            const float y_gap = fmaxf(0.0f, fabsf(at.y_m - centre.y_m) - 0.5f * AMR_CELL_M);
            if (x_gap * x_gap + y_gap * y_gap <= radius * radius) return false;
        }
    }
    return true;
}

static bool is_frontier(const AmrMap *map, int x, int y,
                        const NavPoint *rejected, uint8_t rejected_count)
{
    bool unknown_neighbor = false;
    for (unsigned i = 0; i < 4; ++i) {
        int nx = x + dx[i];
        int ny = y + dy[i];
        if (inside_clearance_border(nx, ny) && bits_has(&clearance, cell_index(nx, ny)) &&
            AmrMapCell(map, nx, ny) == AMR_CELL_UNKNOWN) {
            unknown_neighbor = true;
            break;
        }
    }
    if (!unknown_neighbor) return false;

    NavPoint center = AmrMapCellCenter(x, y);
    for (unsigned i = 0; i < rejected_count; ++i) {
        float x_m = center.x_m - rejected[i].x_m;
        float y_m = center.y_m - rejected[i].y_m;
        if (x_m * x_m + y_m * y_m <= REJECT_RADIUS_M * REJECT_RADIUS_M) return false;
    }
    return true;
}

static NavPoint cell_center(unsigned cell)
{
    return AmrMapCellCenter((int)(cell % AMR_MAP_SIZE), (int)(cell / AMR_MAP_SIZE));
}

/* Corners land in smooth_raw[1..count]. The walk starts at the goal, so the
 * buffer is reversed before return. Failing here used to throw away a route
 * that merely had more than NAV_MAX_WAYPOINTS bends. */
static bool reconstruct(unsigned start, unsigned target, NavPoint endpoint, unsigned *count)
{
    unsigned cell = target;
    unsigned previous_direction = 4;
    unsigned corners = 0;
    unsigned steps = 0;
    smooth_raw[1u + corners++] = endpoint;
    while (cell != start) {
        if (++steps > AMR_MAP_CELLS || corners >= RAW_CORNER_CAP) return false;
        unsigned direction = (parent[cell / 4u] >> (2u * (cell % 4u))) & 3u;
        int x = (int)(cell % AMR_MAP_SIZE);
        int y = (int)(cell / AMR_MAP_SIZE);
        int next_x = x + dx[direction];
        int next_y = y + dy[direction];
        if (next_x < 0 || next_y < 0 || next_x >= AMR_MAP_SIZE || next_y >= AMR_MAP_SIZE) return false;
        if (previous_direction != 4u && direction != previous_direction) {
            smooth_raw[1u + corners++] = AmrMapCellCenter(x, y);
        }
        previous_direction = direction;
        cell = cell_index(next_x, next_y);
    }
    for (unsigned i = 0; i < corners / 2u; ++i) {
        unsigned j = corners - i - 1u;
        NavPoint tmp = smooth_raw[1u + i];
        smooth_raw[1u + i] = smooth_raw[1u + j];
        smooth_raw[1u + j] = tmp;
    }
    *count = corners;
    return true;
}

static bool path_is_clear(const AmrMap *map, const NavPose *pose, const NavPath *path,
                          uint16_t waypoint_index, bool allow_unknown);

static bool segment_is_clear(const AmrMap *map, NavPoint from, NavPoint to,
                             const AmrPlanBlockedStep *blocked, uint8_t blocked_count)
{
    const NavPose pose = {from.x_m, from.y_m, 0.0f};
    const NavPath segment = {.count = 1u, .points = {to}};
    /* Unknown cells are still drivable. Occupied cells and the body footprint
     * are not, so a chord can cut a staircase without crossing a mapped wall. */
    if (!path_is_clear(map, &pose, &segment, 0u, true)) return false;
    return blocked_count == 0u || AmrPlanPathAvoids(&pose, &segment, 0u, blocked, blocked_count);
}

/* Replace grid corners with the longest collision-free chords. The endpoint stays. */
static bool shorten_path(const AmrMap *map, const NavPose *pose, unsigned raw_count,
                         const AmrPlanBlockedStep *blocked, uint8_t blocked_count, NavPath *path)
{
    if (raw_count == 0u) return false;
    smooth_raw[0] = (NavPoint){pose->x_m, pose->y_m};
    const unsigned count = raw_count + 1u;
    unsigned kept = 0u;
    unsigned anchor = 0u;
    while (anchor + 1u < count) {
        unsigned next = count - 1u;
        while (next > anchor + 1u &&
               !segment_is_clear(map, smooth_raw[anchor], smooth_raw[next], blocked, blocked_count)) {
            --next;
        }
        if (next == anchor + 1u &&
            !segment_is_clear(map, smooth_raw[anchor], smooth_raw[next], blocked, blocked_count)) {
            return false;
        }
        if (kept == NAV_MAX_WAYPOINTS) return false;
        smooth_kept[kept++] = smooth_raw[next];
        anchor = next;
    }
    memcpy(path->points, smooth_kept, kept * sizeof *smooth_kept);
    path->count = (uint16_t)kept;
    return true;
}

static bool path_accepts_blocks(const NavPose *pose, const NavPath *path,
                                const AmrPlanBlockedStep *blocked, uint8_t blocked_count)
{
    return blocked_count == 0u || AmrPlanPathAvoids(pose, path, 0u, blocked, blocked_count);
}

static void smooth_departure(const AmrMap *map, const NavPose *pose, NavPath *path,
                             const AmrPlanBlockedStep *blocked, uint8_t blocked_count)
{
    if (path->count < 2u) return;
    const NavPoint first = path->points[0], second = path->points[1];
    const float dx = first.x_m - pose->x_m, dy = first.y_m - pose->y_m;
    const float sx = second.x_m - first.x_m, sy = second.y_m - first.y_m;
    const float lead = hypotf(dx, dy), length = hypotf(sx, sy);
    if (lead <= NAV_WAYPOINT_TOLERANCE_M || lead > 1.5f * AMR_CELL_M ||
        length < 2.0f * AMR_CELL_M) return;
    const float nose_x = cosf(pose->yaw_rad), nose_y = sinf(pose->yaw_rad);
    if (dx * nose_x + dy * nose_y >= 0.8f * lead ||
        sx * nose_x + sy * nose_y < 0.8f * length) return;

    /* Join the forward segment at a visible point, rather than pivoting to
     * reach a grid-cell centre a few centimetres to the side of the axle. */
    for (float distance = 4.0f * AMR_CELL_M; distance >= 2.0f * AMR_CELL_M; distance -= AMR_CELL_M) {
        const float fraction = distance / length;
        if (fraction >= 1.0f) continue;
        const NavPoint join = {first.x_m + fraction * sx, first.y_m + fraction * sy};
        const NavPath entry = {.count = 1u, .points = {join}};
        if (!path_is_clear(map, pose, &entry, 0u, false)) continue;
        path->points[0] = join;
        if (path_accepts_blocks(pose, path, blocked, blocked_count)) return;
        path->points[0] = first;
    }
}

static bool build_path(const AmrMap *map, NavPath *path, const NavPose *pose, unsigned start,
                        unsigned target, NavPoint endpoint, const AmrPlanBlockedStep *blocked,
                        uint8_t blocked_count)
{
    unsigned raw_count = 0;
    if (!reconstruct(start, target, endpoint, &raw_count)) return false;
    if (!shorten_path(map, pose, raw_count, blocked, blocked_count, path) &&
        raw_count <= NAV_MAX_WAYPOINTS) {
        memcpy(path->points, &smooth_raw[1], raw_count * sizeof(NavPoint));
        path->count = (uint16_t)raw_count;
    }
    if (path->count != 0u && path_accepts_blocks(pose, path, blocked, blocked_count)) {
        smooth_departure(map, pose, path, blocked, blocked_count);
        return true;
    }
    path->count = 0u;
    return false;
}

AmrPlanResult AmrPlanRouteAvoiding(const AmrMap *map, const NavPose *pose, NavPoint goal,
                                   bool allow_frontiers, const NavPoint *rejected,
                                   uint8_t rejected_count, const AmrPlanBlockedStep *blocked,
                                   uint8_t blocked_count, NavPath *path)
{
    if (path == NULL) return AMR_PLAN_NONE;
    path->count = 0;
    int sx, sy, gx, gy;
    if (map == NULL || pose == NULL || (rejected == NULL && rejected_count != 0) ||
        (blocked == NULL && blocked_count != 0u) ||
        !AmrMapWorldToCell(pose->x_m, pose->y_m, &sx, &sy) ||
        !AmrMapWorldToCell(goal.x_m, goal.y_m, &gx, &gy) ||
        AmrMapCell(map, sx, sy) == AMR_CELL_OCCUPIED) return AMR_PLAN_NONE;

    init_footprint();
    /* A fully observed straight line skips A*. Unknown cells wait for the search. */
    if (AmrMapCell(map, gx, gy) == AMR_CELL_FREE) {
        path->count = 1u;
        path->points[0] = goal;
        if (path_is_clear(map, pose, path, 0u, false) &&
            path_accepts_blocks(pose, path, blocked, blocked_count)) {
            return AMR_PLAN_GOAL;
        }
        path->count = 0u;
    }
    if (!footprint_clear(map, (NavPoint){pose->x_m, pose->y_m}, sx, sy)) return AMR_PLAN_NONE;
    build_clearance(map);
    unsigned start = cell_index(sx, sy);
    unsigned target = cell_index(gx, gy);
    const AmrCell goal_cell = AmrMapCell(map, gx, gy);
    bool target_clear = bits_has(&clearance, target) && goal_cell != AMR_CELL_OCCUPIED &&
                        footprint_clear(map, goal, gx, gy);
    if (!target_clear && !allow_frontiers) return AMR_PLAN_NONE;

    memset(&closed, 0, sizeof closed);
    memset(open, 0, sizeof open);
    hot_reset();
    unsigned bucket = 0;
    bits_add(&open[0], start);
    int priority = manhattan(sx, sy, gx, gy);
    unsigned best_frontier = start;
    int best_score = INT32_MAX;
    int best_heuristic = INT32_MAX;

    /* A step costs 1 with preferred clearance or 3 in the margin next to it.
       With Manhattan h, f = g + h only increases by 0, 2, or 4. */
    for (;;) {
        unsigned cell;
        unsigned skipped = 0;
        if (!hot_pop(bucket, &cell)) {
            while (!bits_first(&open[bucket], &cell)) {
                if (++skipped == OPEN_BUCKETS) break;
                bucket = (bucket + 1u) % OPEN_BUCKETS;
                priority += 2;
                hot_reset();
            }
        }
        /* Frontier score adds a nonnegative goal distance to the queue priority. */
        if (skipped == OPEN_BUCKETS || (!target_clear && priority > best_score)) break;
        bits_remove(&open[bucket], cell);
        bits_add(&closed, cell);
        int x = (int)(cell % AMR_MAP_SIZE);
        int y = (int)(cell / AMR_MAP_SIZE);
        if (cell == target && target_clear) {
            return build_path(map, path, pose, start, cell, goal, blocked, blocked_count) ?
                   AMR_PLAN_GOAL : AMR_PLAN_NONE;
        }

        int h = manhattan(x, y, gx, gy);
        int score = priority + h;
        if (allow_frontiers && manhattan(x, y, sx, sy) >= 2 &&
            (score < best_score || (score == best_score && h < best_heuristic)) &&
            is_frontier(map, x, y, rejected, rejected_count)) {
            best_frontier = cell;
            best_score = score;
            best_heuristic = h;
        }
        for (unsigned i = 0; i < 4; ++i) {
            int nx = x + dx[i];
            int ny = y + dy[i];
            if (!inside_clearance_border(nx, ny)) continue;
            unsigned neighbor = cell_index(nx, ny);
            const AmrCell next_cell = AmrMapCell(map, nx, ny);
            if (bits_has(&closed, neighbor) || !bits_has(&clearance, neighbor) ||
                next_cell == AMR_CELL_OCCUPIED ||
                step_blocked((AmrPlanBlockedStep){(uint16_t)cell, (uint8_t)i}, blocked, blocked_count)) continue;
            /* Unknown space costs the same as the wall margin, so a known free
             * corridor wins, but an unscanned goal is still reachable. */
            const bool known_preferred = next_cell == AMR_CELL_FREE && bits_has(&preferred, neighbor);
            unsigned next_offset = (manhattan(nx, ny, gx, gy) < h ? 0u : 1u) +
                                   (known_preferred ? 0u : 1u);
            unsigned offset = 0;
            for (; offset < OPEN_BUCKETS; ++offset) {
                unsigned candidate = (bucket + offset) % OPEN_BUCKETS;
                if (!bits_has(&open[candidate], neighbor)) continue;
                if (offset > next_offset) bits_remove(&open[candidate], neighbor);
                break;
            }
            if (offset <= next_offset) continue;
            set_parent(neighbor, i ^ 1u);
            bits_add(&open[(bucket + next_offset) % OPEN_BUCKETS], neighbor);
            if (next_offset == 0u) hot_push(neighbor);
        }
    }
    if (best_frontier == start) return AMR_PLAN_NONE;
    return build_path(map, path, pose, start, best_frontier, cell_center(best_frontier),
                      blocked, blocked_count) ? AMR_PLAN_FRONTIER : AMR_PLAN_NONE;
}

AmrPlanResult AmrPlanRoute(const AmrMap *map, const NavPose *pose, NavPoint goal,
                           bool allow_frontiers, const NavPoint *rejected,
                           uint8_t rejected_count, NavPath *path)
{
    return AmrPlanRouteAvoiding(map, pose, goal, allow_frontiers, rejected,
                               rejected_count, NULL, 0u, path);
}

static bool cell_clear(const AmrMap *map, int x, int y, bool allow_unknown)
{
    const AmrCell cell = AmrMapCell(map, x, y);
    if (!inside_clearance_border(x, y) || cell == AMR_CELL_OCCUPIED) return false;
    if (!allow_unknown && cell != AMR_CELL_FREE) return false;
    for (int row = -footprint.hard_cells; row <= footprint.hard_cells; ++row) {
        int half_width = footprint.hard[absolute(row)];
        for (int col = -half_width; col <= half_width; ++col) {
            if (AmrMapCell(map, x + col, y + row) == AMR_CELL_OCCUPIED) return false;
        }
    }
    return true;
}

uint16_t AmrPlanClearPrefix(const AmrMap *map, const NavPose *pose, const NavPath *path,
                            uint16_t waypoint_index, bool require_observed)
{
    int x, y;
    if (map == NULL || !valid_path(pose, path, waypoint_index) ||
        !AmrMapWorldToCell(pose->x_m, pose->y_m, &x, &y) ||
        AmrMapCell(map, x, y) == AMR_CELL_OCCUPIED ||
        (require_observed && AmrMapCell(map, x, y) != AMR_CELL_FREE)) return waypoint_index;

    init_footprint();
    NavPoint from = {pose->x_m, pose->y_m};
    if (!footprint_clear(map, from, x, y)) return waypoint_index;
    for (uint16_t i = waypoint_index; i < path->count; ++i) {
        NavPoint to = path->points[i];
        int tx, ty;
        if (!AmrMapWorldToCell(to.x_m, to.y_m, &tx, &ty)) return i;
        float span = fmaxf(fabsf(to.x_m - from.x_m), fabsf(to.y_m - from.y_m));
        unsigned samples = (unsigned)ceilf(span / (0.5f * AMR_CELL_M));
        for (unsigned sample = 1; sample <= samples; ++sample) {
            float fraction = (float)sample / (float)samples;
            const NavPoint at = {from.x_m + fraction * (to.x_m - from.x_m),
                                 from.y_m + fraction * (to.y_m - from.y_m)};
            int nx, ny;
            if (sample == samples) {
                nx = tx;
                ny = ty;
            } else if (!AmrMapWorldToCell(at.x_m, at.y_m, &nx, &ny)) {
                return i;
            }
            if (!footprint_clear(map, at, nx, ny)) return i;
            if (nx == x && ny == y) continue;
            if (nx != x && ny != y &&
                (!cell_clear(map, x, ny, !require_observed) || !cell_clear(map, nx, y, !require_observed))) {
                return i;
            }
            if (!cell_clear(map, nx, ny, !require_observed)) return i;
            x = nx;
            y = ny;
        }
        from = to;
    }
    return path->count;
}

static bool path_is_clear(const AmrMap *map, const NavPose *pose, const NavPath *path,
                          uint16_t waypoint_index, bool allow_unknown)
{
    return valid_path(pose, path, waypoint_index) &&
           AmrPlanClearPrefix(map, pose, path, waypoint_index, !allow_unknown) == path->count;
}

bool AmrPlanPathClear(const AmrMap *map, const NavPose *pose,
                      const NavPath *path, uint16_t waypoint_index)
{
    return path_is_clear(map, pose, path, waypoint_index, true);
}
