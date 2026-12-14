#include "amr_plan.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define GRID_WORDS ((AMR_MAP_CELLS + 31) / 32)
#define GRID_BLOCKS ((GRID_WORDS + 31) / 32)
/* If the exact exit cell kisses a mapped wall, stop at a clear cell this
 * close instead of reporting no route. Two grid cells stay inside one maze cell. */
#define GOAL_APPROACH_CELLS 2
/* Step cost grows by 2 for each missing cell of wall clearance, up to this
 * cap. f therefore moves in steps of 2, and the bucket count is one more
 * than the largest step. */
#define CENTER_GAP_CELLS 5
#define CENTER_DEFICIT_CAP 3u
#define OPEN_BUCKETS 6u
/* A shortcut may cross unknown space, but not the cells against a wall. */
#define ROUTE_MIN_GAP 3u
/* A chord counts as axis-aligned when the short side is under this. */
#define AXIS_SLACK_M (0.55f * AMR_CELL_M)
/* Snap a leg onto the corridor centre only when the free channel is about
 * one maze pitch wide. A plaza has no single centre line. */
#define CHANNEL_MAX_M 0.72f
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
static GridBits closed;
static uint8_t wall_gap[AMR_MAP_CELLS];
static GridBits open[OPEN_BUCKETS];
static uint8_t parent[(AMR_MAP_CELLS + 3) / 4];
static uint16_t hot[HOT_CAP];
static unsigned hot_count;
static NavPoint smooth_raw[RAW_CORNER_CAP + 1u];
static NavPoint smooth_kept[NAV_MAX_WAYPOINTS];
static NavPoint centered_points[NAV_MAX_WAYPOINTS];
static NavPath centered_path;

static struct {
    int radius_mm, hard_cells;
    int8_t hard[AMR_MAP_SIZE];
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
    footprint.radius_mm = AMR_PLAN_CLEARANCE_MM;
    footprint.hard_cells = (footprint.radius_mm + AMR_CELL_MM / 2) / AMR_CELL_MM;
    for (int row = 0; row <= footprint.hard_cells; ++row) {
        footprint.hard[row] = (int8_t)clearance_span(row, footprint.radius_mm, footprint.hard_cells);
    }
}

static bool inside_clearance_border(int x, int y)
{
    return x >= footprint.hard_cells && y >= footprint.hard_cells &&
           x < AMR_MAP_SIZE - footprint.hard_cells && y < AMR_MAP_SIZE - footprint.hard_cells;
}

/* Manhattan distance in cells to the nearest occupied cell or map edge. */
static void build_wall_gap(const AmrMap *map)
{
    for (int y = 0; y < (int)AMR_MAP_SIZE; ++y) {
        for (int x = 0; x < (int)AMR_MAP_SIZE; ++x) {
            const unsigned index = cell_index(x, y);
            if (AmrMapCell(map, x, y) == AMR_CELL_OCCUPIED) {
                wall_gap[index] = 0u;
                continue;
            }
            const int from_left = x == 0 ? 0 : (int)wall_gap[index - 1u] + 1;
            const int from_above = y == 0 ? 0 : (int)wall_gap[index - AMR_MAP_SIZE] + 1;
            const int gap = from_left < from_above ? from_left : from_above;
            wall_gap[index] = (uint8_t)(gap > 255 ? 255 : gap);
        }
    }
    for (int y = (int)AMR_MAP_SIZE - 1; y >= 0; --y) {
        for (int x = (int)AMR_MAP_SIZE - 1; x >= 0; --x) {
            const unsigned index = cell_index(x, y);
            const int from_right = x + 1 == (int)AMR_MAP_SIZE ? 0 : (int)wall_gap[index + 1u] + 1;
            const int from_below = y + 1 == (int)AMR_MAP_SIZE ? 0 : (int)wall_gap[index + AMR_MAP_SIZE] + 1;
            int gap = wall_gap[index];
            if (from_right < gap) gap = from_right;
            if (from_below < gap) gap = from_below;
            wall_gap[index] = (uint8_t)gap;
        }
    }
}

/* Zero on the corridor centreline. Farther into open unknown space is as
 * costly as hugging the wall, so the route does not drift off the axis. */
static unsigned center_deficit(int x, int y)
{
    const unsigned gap = wall_gap[cell_index(x, y)];
    const unsigned delta = gap > CENTER_GAP_CELLS ? gap - CENTER_GAP_CELLS :
                           CENTER_GAP_CELLS - gap;
    return delta > CENTER_DEFICIT_CAP ? CENTER_DEFICIT_CAP : delta;
}

static void build_clearance(const AmrMap *map)
{
    memset(&clearance, 0, sizeof clearance);
    for (int y = footprint.hard_cells; y < (int)AMR_MAP_SIZE - footprint.hard_cells; ++y) {
        unsigned begin = cell_index(footprint.hard_cells, y);
        unsigned end = cell_index((int)AMR_MAP_SIZE - footprint.hard_cells, y);
        for (unsigned index = begin; index < end; ++index) bits_mark(&clearance, index);
    }
    for (int y = 0; y < (int)AMR_MAP_SIZE; ++y) {
        for (int x = 0; x < (int)AMR_MAP_SIZE; ++x) {
            if (AmrMapCell(map, x, y) != AMR_CELL_OCCUPIED) continue;
            for (int row = -footprint.hard_cells; row <= footprint.hard_cells; ++row) {
                int hard_width = footprint.hard[absolute(row)];
                for (int col = -hard_width; col <= hard_width; ++col) {
                    if (inside_clearance_border(x + col, y + row)) {
                        bits_unmark(&clearance, cell_index(x + col, y + row));
                    }
                }
            }
        }
    }
    bits_index_blocks(&clearance);
    build_wall_gap(map);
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
static void center_route(const AmrMap *map, const NavPose *pose, NavPath *path,
                         const AmrPlanBlockedStep *blocked, uint8_t blocked_count);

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

/* True when the chord stays off the wall margin. Unknown cells are allowed. */
static bool line_keeps_gap(NavPoint from, NavPoint to)
{
    const float span = fmaxf(fabsf(to.x_m - from.x_m), fabsf(to.y_m - from.y_m));
    unsigned samples = (unsigned)ceilf(span / (0.5f * AMR_CELL_M));
    if (samples < 1u) samples = 1u;
    for (unsigned sample = 0; sample <= samples; ++sample) {
        const float fraction = (float)sample / (float)samples;
        const float x_m = from.x_m + fraction * (to.x_m - from.x_m);
        const float y_m = from.y_m + fraction * (to.y_m - from.y_m);
        int x, y;
        if (!AmrMapWorldToCell(x_m, y_m, &x, &y)) return false;
        if (wall_gap[cell_index(x, y)] < ROUTE_MIN_GAP) return false;
    }
    return true;
}

/* Long chords may be diagonal. They are kept only when they do not skim a wall.
 * The single step between corners always stays, so a narrow gap is still usable. */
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
               ((fabsf(smooth_raw[next].x_m - smooth_raw[anchor].x_m) > AXIS_SLACK_M &&
                 fabsf(smooth_raw[next].y_m - smooth_raw[anchor].y_m) > AXIS_SLACK_M) ||
                !line_keeps_gap(smooth_raw[anchor], smooth_raw[next]) ||
                !segment_is_clear(map, smooth_raw[anchor], smooth_raw[next], blocked, blocked_count))) {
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
        center_route(map, pose, path, blocked, blocked_count);
        return true;
    }
    path->count = 0u;
    return false;
}

/* The exit point itself can sit inside a mapped wall. A clear cell within
 * two steps is still inside the same maze cell, so the last turn can finish
 * there instead of the search reporting no route. */
static bool approachable_goal(const AmrMap *map, int gx, int gy, int *ax, int *ay, NavPoint *at)
{
    int best = INT32_MAX;
    bool found = false;
    for (int y = gy - GOAL_APPROACH_CELLS; y <= gy + GOAL_APPROACH_CELLS; ++y) {
        for (int x = gx - GOAL_APPROACH_CELLS; x <= gx + GOAL_APPROACH_CELLS; ++x) {
            if (x < 0 || y < 0 || x >= (int)AMR_MAP_SIZE || y >= (int)AMR_MAP_SIZE) continue;
            if (!inside_clearance_border(x, y)) continue;
            const int score = manhattan(x, y, gx, gy);
            if (score == 0 || score > GOAL_APPROACH_CELLS || score >= best) continue;
            const unsigned cell = cell_index(x, y);
            if (!bits_has(&clearance, cell) || AmrMapCell(map, x, y) == AMR_CELL_OCCUPIED) continue;
            const NavPoint centre = AmrMapCellCenter(x, y);
            if (!footprint_clear(map, centre, x, y)) continue;
            *ax = x;
            *ay = y;
            *at = centre;
            best = score;
            found = true;
        }
    }
    return found;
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
    if (!footprint_clear(map, (NavPoint){pose->x_m, pose->y_m}, sx, sy)) return AMR_PLAN_NONE;
    build_clearance(map);
    /* An observed straight line skips A* when it does not skim a wall.
     * A line along the wall margin waits for the search, which prefers the middle. */
    if (AmrMapCell(map, gx, gy) == AMR_CELL_FREE &&
        (fabsf(goal.x_m - pose->x_m) <= AXIS_SLACK_M ||
         fabsf(goal.y_m - pose->y_m) <= AXIS_SLACK_M) &&
        line_keeps_gap((NavPoint){pose->x_m, pose->y_m}, goal)) {
        path->count = 1u;
        path->points[0] = goal;
        if (path_is_clear(map, pose, path, 0u, false) &&
            path_accepts_blocks(pose, path, blocked, blocked_count)) {
            center_route(map, pose, path, blocked, blocked_count);
            if (path->count != 0u &&
                path->points[path->count - 1u].x_m == goal.x_m &&
                path->points[path->count - 1u].y_m == goal.y_m &&
                path_is_clear(map, pose, path, 0u, false) &&
                path_accepts_blocks(pose, path, blocked, blocked_count)) {
                return AMR_PLAN_GOAL;
            }
        }
        path->count = 0u;
    }
    unsigned start = cell_index(sx, sy);
    unsigned target = cell_index(gx, gy);
    const AmrCell goal_cell = AmrMapCell(map, gx, gy);
    bool target_clear = bits_has(&clearance, target) && goal_cell != AMR_CELL_OCCUPIED &&
                        footprint_clear(map, goal, gx, gy);
    if (!target_clear) {
        int ax, ay;
        NavPoint at;
        if (approachable_goal(map, gx, gy, &ax, &ay, &at)) {
            gx = ax;
            gy = ay;
            goal = at;
            target = cell_index(gx, gy);
            target_clear = true;
        }
    }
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

    /* Toward the goal on the centreline is cheapest. A blocked axis steps into
       the nearest unknown cell before any known detour. */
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
            const bool closer = manhattan(nx, ny, gx, gy) < h;
            const unsigned deficit = center_deficit(nx, ny);
            /* 0: centreline toward the goal. 1: nearest unknown around a block.
             * 2..4: off-axis progress. 5: a known detour. */
            unsigned next_offset = 5u;
            if (closer && deficit == 0u) next_offset = 0u;
            else if (!closer && next_cell == AMR_CELL_UNKNOWN) next_offset = 1u;
            else if (closer) next_offset = 1u + deficit;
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

uint16_t AmrPlanOccupiedPrefix(const AmrMap *map, const NavPose *pose, const NavPath *path,
                               uint16_t waypoint_index)
{
    int x, y;
    if (map == NULL || !valid_path(pose, path, waypoint_index) ||
        !AmrMapWorldToCell(pose->x_m, pose->y_m, &x, &y) ||
        AmrMapCell(map, x, y) == AMR_CELL_OCCUPIED) return waypoint_index;
    NavPoint from = {pose->x_m, pose->y_m};
    for (uint16_t i = waypoint_index; i < path->count; ++i) {
        const NavPoint to = path->points[i];
        int tx, ty;
        if (!AmrMapWorldToCell(to.x_m, to.y_m, &tx, &ty)) return i;
        const float span = fmaxf(fabsf(to.x_m - from.x_m), fabsf(to.y_m - from.y_m));
        unsigned samples = (unsigned)ceilf(span / (0.5f * AMR_CELL_M));
        if (samples < 1u) samples = 1u;
        for (unsigned sample = 1; sample <= samples; ++sample) {
            const float fraction = (float)sample / (float)samples;
            int nx, ny;
            if (sample == samples) {
                nx = tx;
                ny = ty;
            } else if (!AmrMapWorldToCell(from.x_m + fraction * (to.x_m - from.x_m),
                                          from.y_m + fraction * (to.y_m - from.y_m), &nx, &ny)) {
                return i;
            }
            if (AmrMapCell(map, nx, ny) == AMR_CELL_OCCUPIED) return i;
        }
        from = to;
    }
    return path->count;
}

static bool point_drivable(const AmrMap *map, float x_m, float y_m)
{
    int x, y;
    if (!AmrMapWorldToCell(x_m, y_m, &x, &y)) return false;
    return AmrMapCell(map, x, y) != AMR_CELL_OCCUPIED &&
           footprint_clear(map, (NavPoint){x_m, y_m}, x, y);
}

/* Midpoint of the drivable channel around an axis-aligned leg. A wide opening
 * returns false so the leg stays where the search put it. */
static bool channel_midpoint(const AmrMap *map, bool vertical, float along0, float along1,
                             float across, float *mid)
{
    const float span = fabsf(along1 - along0);
    unsigned samples = (unsigned)ceilf(span / (0.5f * AMR_CELL_M));
    if (samples < 1u) samples = 1u;
    if (samples > 48u) samples = 48u;
    const float probe = 0.001f * (float)AMR_MAZE_CELL_MM + 0.001f * (float)footprint.radius_mm;
    const float half_pitch = 0.0005f * (float)AMR_MAZE_CELL_MM;
    const float radius = 0.001f * (float)footprint.radius_mm;
    float low = -1.0e9f;
    float high = 1.0e9f;
    bool low_wall = false;
    bool high_wall = false;
    for (unsigned sample = 0; sample <= samples; ++sample) {
        const float along = along0 + (along1 - along0) * ((float)sample / (float)samples);
        float negative = across;
        float positive = across;
        bool neg_wall = false;
        bool pos_wall = false;
        for (float step = 0.5f * AMR_CELL_M; step <= probe; step += 0.5f * AMR_CELL_M) {
            const float trial = across - step;
            const float x_m = vertical ? trial : along;
            const float y_m = vertical ? along : trial;
            if (!point_drivable(map, x_m, y_m)) {
                neg_wall = true;
                break;
            }
            negative = trial;
        }
        for (float step = 0.5f * AMR_CELL_M; step <= probe; step += 0.5f * AMR_CELL_M) {
            const float trial = across + step;
            const float x_m = vertical ? trial : along;
            const float y_m = vertical ? along : trial;
            if (!point_drivable(map, x_m, y_m)) {
                pos_wall = true;
                break;
            }
            positive = trial;
        }
        if (negative > low) low = negative;
        if (positive < high) high = positive;
        low_wall = low_wall || neg_wall;
        high_wall = high_wall || pos_wall;
    }
    if (low_wall && high_wall && high >= low && high - low <= CHANNEL_MAX_M) {
        *mid = 0.5f * (low + high);
    } else if (low_wall && !high_wall) {
        *mid = low + half_pitch - radius;
    } else if (high_wall && !low_wall) {
        *mid = high - half_pitch + radius;
    } else {
        return false;
    }
    const float x_m = vertical ? *mid : along0;
    const float y_m = vertical ? along0 : *mid;
    if (!point_drivable(map, x_m, y_m)) return false;
    return fabsf(*mid - across) >= 0.02f;
}

static bool append_waypoint(NavPath *path, NavPoint point)
{
    if (path->count > 0u) {
        const NavPoint previous = path->points[path->count - 1u];
        if (hypotf(point.x_m - previous.x_m, point.y_m - previous.y_m) < 0.02f) {
            path->points[path->count - 1u] = point;
            return true;
        }
    }
    if (path->count >= NAV_MAX_WAYPOINTS) return false;
    path->points[path->count++] = point;
    return true;
}

/* Slide each horizontal or vertical leg into the middle of its corridor.
 * If that moves the first leg off the axle, step sideways onto the line first. */
static void center_route(const AmrMap *map, const NavPose *pose, NavPath *path,
                         const AmrPlanBlockedStep *blocked, uint8_t blocked_count)
{
    if (path->count == 0u) return;
    const uint16_t count = path->count;
    const NavPoint goal = path->points[count - 1u];
    const NavPoint original_first = path->points[0];
    memcpy(centered_points, path->points, count * sizeof(NavPoint));

    NavPoint previous = {pose->x_m, pose->y_m};
    for (uint16_t i = 0; i < count; ++i) {
        const float dx = fabsf(centered_points[i].x_m - previous.x_m);
        const float dy = fabsf(centered_points[i].y_m - previous.y_m);
        float mid;
        if (dx <= AXIS_SLACK_M && dy > dx &&
            channel_midpoint(map, true, previous.y_m, centered_points[i].y_m, previous.x_m, &mid)) {
            centered_points[i].x_m = mid;
            if (i > 0u) centered_points[i - 1u].x_m = mid;
        } else if (dy <= AXIS_SLACK_M && dx > dy &&
                   channel_midpoint(map, false, previous.x_m, centered_points[i].x_m, previous.y_m, &mid)) {
            centered_points[i].y_m = mid;
            if (i > 0u) centered_points[i - 1u].y_m = mid;
        }
        previous = centered_points[i];
    }

    centered_path.count = 0u;
    const NavPoint arrived = centered_points[count - 1u];
    const float moved_x = fabsf(centered_points[0].x_m - original_first.x_m);
    const float moved_y = fabsf(centered_points[0].y_m - original_first.y_m);
    const float run_dx = fabsf(centered_points[0].x_m - pose->x_m);
    const float run_dy = fabsf(centered_points[0].y_m - pose->y_m);
    bool fitted = true;
    if (moved_x > 0.02f && run_dy >= run_dx) {
        if (!append_waypoint(&centered_path, (NavPoint){centered_points[0].x_m, pose->y_m})) fitted = false;
    } else if (moved_y > 0.02f && run_dx > run_dy) {
        if (!append_waypoint(&centered_path, (NavPoint){pose->x_m, centered_points[0].y_m})) fitted = false;
    }
    for (uint16_t i = 0; i + 1u < count; ++i) {
        if (!append_waypoint(&centered_path, centered_points[i])) fitted = false;
    }
    if (hypotf(arrived.x_m - goal.x_m, arrived.y_m - goal.y_m) >= 0.02f &&
        !append_waypoint(&centered_path, arrived)) fitted = false;
    if (!append_waypoint(&centered_path, goal)) fitted = false;
    if (!fitted || centered_path.count == 0u ||
        !path_is_clear(map, pose, &centered_path, 0u, true) ||
        !path_accepts_blocks(pose, &centered_path, blocked, blocked_count)) {
        return;
    }
    *path = centered_path;
}
