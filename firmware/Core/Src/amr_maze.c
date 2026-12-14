#include "amr_maze.h"
#include "amr_plan.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>

#define PITCH_M (0.001f * AMR_MAZE_CELL_MM)
#define EDGE_BAND_M 0.110f
#define EDGE_END_MARGIN_M 0.140f
#define WALL_CONFIRM_SCANS 3u
#define CLEAR_CONFIRM_SCANS 2u
#define PARALLEL_EDGES (AMR_MAZE_EDGE_COUNT / 2u)
#define DEPARTURE_OBSERVED_M (3.0f * AMR_CELL_M)
#define STOP_REFRESH_MIN_M 0.245f
#define STOP_REFRESH_MAX_M 0.500f
#define BLOCKAGE_BAND_M (3.0f * AMR_CELL_M)
#define BLOCKAGE_CONFIRM_SCANS 3u

static NavPoint centre(uint8_t cell)
{
    return (NavPoint){(cell % AMR_MAZE_CELLS) * PITCH_M, (cell / AMR_MAZE_CELLS) * PITCH_M};
}

static unsigned edge_index(bool horizontal, unsigned major, unsigned boundary)
{
    return (horizontal ? PARALLEL_EDGES : 0u) + major * (AMR_MAZE_CELLS + 1u) + boundary;
}

static uint64_t shared_edge(uint8_t a, uint8_t b)
{
    const unsigned hi = a > b ? a : b;
    const bool horizontal = a / AMR_MAZE_CELLS != b / AMR_MAZE_CELLS;
    const unsigned x = hi % AMR_MAZE_CELLS, y = hi / AMR_MAZE_CELLS;
    return UINT64_C(1) << edge_index(horizontal, horizontal ? x : y, horizontal ? y : x);
}

static unsigned map_index(bool horizontal, int across, int along)
{
    return (unsigned)(horizontal ? across * AMR_MAP_SIZE + along :
                                   along * AMR_MAP_SIZE + across);
}

static int map_coordinate(float position)
{
    return (int)floorf((position - AMR_MAP_ORIGIN_M) / AMR_CELL_M);
}

static bool edge_supported(const AmrMap *map, bool horizontal, float line, float start)
{
    const int first = map_coordinate(start + EDGE_END_MARGIN_M + 0.5f * AMR_CELL_M);
    const int last = map_coordinate(start + PITCH_M - EDGE_END_MARGIN_M - 0.5f * AMR_CELL_M);
    const int low = map_coordinate(line - EDGE_BAND_M + 0.5f * AMR_CELL_M);
    const int high = map_coordinate(line + EDGE_BAND_M - 0.5f * AMR_CELL_M);
    for (int across = low; across <= high; ++across) {
        unsigned hits = 0u;
        for (int along = first; along <= last; ++along) {
            const unsigned index = map_index(horizontal, across, along);
            if ((map->hit_mask[index / 8u] & (1u << (index % 8u))) != 0u && ++hits >= 3u)
                return true;
        }
    }
    return false;
}

void AmrMazeObserveWalls(AmrMazeWalls *walls, AmrMap *map)
{
    for (unsigned edge = 0; edge < AMR_MAZE_EDGE_COUNT; ++edge) {
        const uint64_t bit = UINT64_C(1) << edge;
        if (((walls->confirmed | walls->crossed) & bit) != 0u) continue;

        const bool horizontal = edge >= PARALLEL_EDGES;
        const unsigned parallel = edge % PARALLEL_EDGES;
        const float line = ((parallel % (AMR_MAZE_CELLS + 1u)) - 0.5f) * PITCH_M;
        const float start = ((parallel / (AMR_MAZE_CELLS + 1u)) - 0.5f) * PITCH_M;
        if (!edge_supported(map, horizontal, line, start)) {
            walls->evidence[edge] = 0u;
            continue;
        }
        if (++walls->evidence[edge] < WALL_CONFIRM_SCANS) continue;

        walls->confirmed |= bit;
        const int across = map_coordinate(line);
        const int last = map_coordinate(start + PITCH_M);
        for (int along = map_coordinate(start); along <= last; ++along) {
            const unsigned index = map_index(horizontal, across, along);
            map->maze_wall_mask[index / 8u] |= (uint8_t)(1u << (index % 8u));
        }
    }
}

static bool centre_cell(NavPoint point, uint8_t *cell)
{
    const long x = lroundf(point.x_m / PITCH_M), y = lroundf(point.y_m / PITCH_M);
    if (x < 0 || y < 0 || x >= (long)AMR_MAZE_CELLS || y >= (long)AMR_MAZE_CELLS ||
        fabsf(point.x_m - x * PITCH_M) > 0.001f || fabsf(point.y_m - y * PITCH_M) > 0.001f)
        return false;
    *cell = (uint8_t)(y * AMR_MAZE_CELLS + x);
    return true;
}

bool AmrMazeStart(AmrMazeSearch *search, NavPoint home, NavPoint goal)
{
    *search = (AmrMazeSearch){0};
    if (!centre_cell(home, &search->stack[0]) || !centre_cell(goal, &search->goal)) return false;
    search->active = true;
    search->depth = 1u;
    search->visited = UINT32_C(1) << search->stack[0];
    return true;
}

bool AmrMazeStartExplore(AmrMazeSearch *search, NavPoint home)
{
    *search = (AmrMazeSearch){0};
    /* Exploration starts wherever the car stands: the nearest cell centre is
     * good enough, so pressing the key never has to wait for a precise park. */
    const long x = lroundf(home.x_m / PITCH_M), y = lroundf(home.y_m / PITCH_M);
    if (x < 0 || y < 0 || x >= (long)AMR_MAZE_CELLS || y >= (long)AMR_MAZE_CELLS) return false;
    search->stack[0] = (uint8_t)(y * AMR_MAZE_CELLS + x);
    search->active  = true;
    search->goal    = AMR_MAZE_GOAL_NONE;
    search->depth   = 1u;
    search->visited = UINT32_C(1) << search->stack[0];
    return true;
}

static uint8_t current_cell(const AmrMazeSearch *search)
{
    return search->stack[search->depth - 1u];
}

bool AmrMazeAtGoal(const AmrMazeSearch *search, bool returning)
{
    return search->step == AMR_MAZE_NO_STEP &&
           (returning ? search->depth == 1u : current_cell(search) == search->goal);
}

bool AmrMazeSelect(AmrMazeSearch *search, const AmrMazeWalls *walls,
                    const NavPose *pose, bool returning)
{
    if (search->step != AMR_MAZE_NO_STEP) return true;
    if (AmrMazeAtGoal(search, returning)) return false;
    const uint8_t current = current_cell(search);
    if (!returning) {
        const int x = current % AMR_MAZE_CELLS, y = current / AMR_MAZE_CELLS;
        /* Exploration has no exit cell: measure the siblings from where the car
         * stands, which leaves the heading bonus as the only ordering term. */
        const NavPoint goal = search->goal == AMR_MAZE_GOAL_NONE ? centre(current)
                                                                 : centre(search->goal);
        const float heading_x = cosf(pose->yaw_rad), heading_y = sinf(pose->yaw_rad);
        const int delta[4][2] = {{0, 1}, {1, 0}, {0, -1}, {-1, 0}};
        float best = INFINITY;
        for (unsigned i = 0; i < 4u; ++i) {
            const int dx = delta[i][0], dy = delta[i][1];
            const int nx = x + dx, ny = y + dy;
            if (nx < 0 || ny < 0 || nx >= (int)AMR_MAZE_CELLS || ny >= (int)AMR_MAZE_CELLS)
                continue;
            const uint8_t candidate = (uint8_t)(ny * AMR_MAZE_CELLS + nx);
            const uint64_t edge = shared_edge(current, candidate);
            if ((search->visited & (UINT32_C(1) << candidate)) != 0u ||
                ((walls->confirmed | search->blocked_edges) & edge) != 0u)
                continue;
            const NavPoint point = centre(candidate);
            /* Manhattan distance orders siblings. Heading only breaks ties. */
            const float score = fabsf(point.x_m - goal.x_m) + fabsf(point.y_m - goal.y_m) -
                                0.1f * (heading_x * dx + heading_y * dy);
            if (score >= best) continue;
            best = score;
            search->next = candidate;
            search->step = AMR_MAZE_ADVANCE;
        }
        if (search->step != AMR_MAZE_NO_STEP) return true;
    }
    if (search->depth == 1u) return false;
    search->next = search->stack[search->depth - 2u];
    search->step = AMR_MAZE_PARENT;
    return true;
}

bool AmrMazeStepHasWall(const AmrMazeSearch *search, const AmrMazeWalls *walls)
{
    return search->step == AMR_MAZE_ADVANCE &&
           (walls->confirmed & shared_edge(current_cell(search), search->next)) != 0u;
}

AmrMazeSelection AmrMazeSelectedEdge(const AmrMazeSearch *search, const AmrMazeWalls *walls)
{
    const uint8_t current = current_cell(search);
    if (search->step == AMR_MAZE_NO_STEP) return (AmrMazeSelection){current, -1, -1};
    if (search->step == AMR_MAZE_RECENTER) return (AmrMazeSelection){current, current, -1};
    return (AmrMazeSelection){current, search->next,
                             (walls->confirmed & shared_edge(current, search->next)) != 0u};
}

static bool in_branch(NavPoint point, NavPoint a, NavPoint b)
{
    return point.x_m >= fminf(a.x_m, b.x_m) - 0.5f * PITCH_M &&
           point.x_m <= fmaxf(a.x_m, b.x_m) + 0.5f * PITCH_M &&
           point.y_m >= fminf(a.y_m, b.y_m) - 0.5f * PITCH_M &&
           point.y_m <= fmaxf(a.y_m, b.y_m) + 0.5f * PITCH_M;
}

static const char *plan_step_rejection(const AmrMazeSearch *search, const AmrMazeWalls *walls,
                                       const AmrMap *map, const NavPose *pose, NavPath *path)
{
    path->count = 0u;
    if (search->step == AMR_MAZE_NO_STEP) return "no_branch";
    if (AmrMazeStepHasWall(search, walls)) return "wall_confirmed";
    const NavPoint from = centre(current_cell(search)), to = centre(search->next);
    const NavPoint goal = search->step == AMR_MAZE_RECENTER ? from : to;
    if (!in_branch((NavPoint){pose->x_m, pose->y_m}, from, to)) return "pose_outside_branch";

    path->count = 1u;
    path->points[0] = goal;
    if (AmrPlanPathClear(map, pose, path, 0u)) return NULL;
    if (AmrPlanRoute(map, pose, goal, false, NULL, 0u, path) != AMR_PLAN_GOAL || path->count == 0u)
        return "local_route_unavailable";
    const NavPoint endpoint = path->points[path->count - 1u];
    if (endpoint.x_m != goal.x_m || endpoint.y_m != goal.y_m) return "local_goal_shifted";
    for (uint16_t i = 0; i < path->count; ++i) {
        if (!in_branch(path->points[i], from, to)) return "local_route_outside_branch";
    }
    return AmrPlanPathClear(map, pose, path, 0u) ? NULL : "path_clearance";
}

bool AmrMazePlanStep(const AmrMazeSearch *search, const AmrMazeWalls *walls,
                      const AmrMap *map, const NavPose *pose, NavPath *path)
{
    return plan_step_rejection(search, walls, map, pose, path) == NULL;
}

static void arrive(AmrMazeSearch *search)
{
    if (search->step == AMR_MAZE_ADVANCE) {
        search->stack[search->depth++] = search->next;
        search->visited |= UINT32_C(1) << search->next;
    } else if (search->step == AMR_MAZE_PARENT) {
        --search->depth;
    }
    search->step = AMR_MAZE_NO_STEP;
}

void AmrMazeArrive(AmrMazeSearch *search, AmrMazeWalls *walls)
{
    if (search->step == AMR_MAZE_ADVANCE)
        walls->crossed |= shared_edge(current_cell(search), search->next);
    arrive(search);
}

void AmrMazeExtendStraight(AmrMazeStraight *straight, const AmrMazeSearch *search,
                           const AmrMazeWalls *walls, const AmrMap *map,
                           const NavPose *pose, bool returning, NavPath *path)
{
    *straight = (AmrMazeStraight){0};
    if (path->count != 1u || (search->step != AMR_MAZE_ADVANCE && search->step != AMR_MAZE_PARENT) ||
        AmrPlanClearPrefix(map, pose, path, 0u, true) != path->count)
        return;

    const uint8_t current = current_cell(search);
    const int stride = (int)search->next - current;
    const NavPoint origin = centre(current), first = centre(search->next);
    const float yaw = atan2f(first.y_m - origin.y_m, first.x_m - origin.x_m);
    AmrMazeSearch projected = *search;
    straight->step = search->step;
    straight->cells[0] = search->next;
    straight->count = 1u;
    while (straight->count < AMR_MAZE_STRAIGHT_CELLS) {
        const uint8_t at = projected.next;
        const NavPoint point = centre(at);
        const NavPose simulated = {point.x_m, point.y_m, yaw};
        arrive(&projected);
        if (AmrMazeAtGoal(&projected, returning) ||
            !AmrMazeSelect(&projected, walls, &simulated, returning) ||
            projected.step != search->step || (int)projected.next - at != stride)
            break;
        path->points[path->count++] = centre(projected.next);
        if (AmrPlanClearPrefix(map, pose, path, 0u, true) != path->count) {
            --path->count;
            break;
        }
        straight->cells[straight->count++] = projected.next;
    }
}

bool AmrMazeCommitStraight(AmrMazeStraight *straight, AmrMazeSearch *search,
                           AmrMazeWalls *walls, uint8_t reached)
{
    const uint8_t before = straight->passed;
    while (straight->passed < reached && straight->passed + 1u < straight->count) {
        AmrMazeArrive(search, walls);
        search->next = straight->cells[++straight->passed];
        search->step = straight->step;
    }
    return straight->passed != before;
}

/* Find a pivot on the way back to the parent. Check the whole backing sweep
 * before admitting even the first increment, then recheck after each stop. */
static unsigned exit_pivot(const AmrMap *map, NavPose at, NavPoint parent,
                           unsigned first, unsigned limit, NavPoint *pivot)
{
    const float step = 0.001f * AMR_REVERSE_DISTANCE_MM;
    for (unsigned n = 1u; n <= limit; ++n) {
        const float ahead = (at.x_m - parent.x_m) * cosf(at.yaw_rad) +
                            (at.y_m - parent.y_m) * sinf(at.yaw_rad);
        if (ahead <= step + NAV_ENDPOINT_TOLERANCE_M ||
            !AmrPlanReverseClear(map, &at, step, false)) break;
        const NavPoint end = NavReverseEnd(&at);
        at.x_m = end.x_m;
        at.y_m = end.y_m;
        /* Include stopping error. Never grant a turn without a fresh check
         * of the actual stopped pose, even after a successful prediction. */
        if (n >= first && AmrPlanSpinClear(map, end, 0.010f) &&
            AmrPlanManeuverClear(map, &at, parent, 0.0f)) {
            *pivot = end;
            return n;
        }
    }
    return 0u;
}

const char *AmrMazeExitRetreat(const AmrMazeSearch *search, const AmrMazeWalls *walls,
                               const AmrMap *map, const NavPose *pose, const NavPose *odom,
                               const NavReverseHistory *approach, const NavLidarStatus *scan,
                               uint32_t now, unsigned used)
{
    if (!search->active || search->depth < 2u || current_cell(search) != search->goal ||
        search->step != AMR_MAZE_PARENT || search->next != search->stack[search->depth - 2u] ||
        AmrPlanSpinClear(map, (NavPoint){pose->x_m, pose->y_m}, 0.0f)) return "exit_not_blocked";
    if (used >= AMR_EXIT_MAX_RETREATS) return "exit_retreat_limit";
    const uint64_t edge = shared_edge(current_cell(search), search->next);
    if (!(walls->crossed & edge) || (walls->confirmed & edge)) return "exit_edge_unverified";
    if (!NavReverseObserved(scan, now))
        return scan->reverse_obstacle.distance_mm ? "exit_rear_blocked" : "exit_rear_unobserved";
    const NavPoint parent = centre(search->next);
    const float dx = pose->x_m - parent.x_m, dy = pose->y_m - parent.y_m;
    if (dx * cosf(pose->yaw_rad) + dy * sinf(pose->yaw_rad) < 0.94f * hypotf(dx, dy))
        return "exit_not_aligned";
    NavPoint pivot;
    const unsigned steps = exit_pivot(map, *pose, parent, 1u, AMR_EXIT_MAX_RETREATS - used, &pivot);
    if (!steps) return "exit_no_safe_pivot";
    if (!NavReverseHistorySpan(approach, odom, steps * 0.001f * AMR_REVERSE_DISTANCE_MM, used != 0u))
        return "exit_track_unverified";
    return NULL;
}

/* The exit itself is never displaced. When a turn there is doubtful, line
 * up the last straight through a checked pivot on the same branch. This extra
 * waypoint is not a DFS arrival and can't be inserted behind a moving car. */
static bool reserve_exit(const AmrMap *map, const NavPose *approach, NavPoint nominal,
                         NavPoint parent, NavPath *path, bool moving)
{
    if (path->count >= NAV_MAX_WAYPOINTS || AmrPlanSpinClear(map, nominal, NAV_ENDPOINT_TOLERANCE_M))
        return false;
    const NavPose exit = {nominal.x_m, nominal.y_m,
                          atan2f(nominal.y_m - parent.y_m, nominal.x_m - parent.x_m)};
    NavPoint pivot;
    if (!exit_pivot(map, exit, parent, 3u, AMR_EXIT_MAX_RETREATS, &pivot)) return false;
    const float dx = pivot.x_m - approach->x_m, dy = pivot.y_m - approach->y_m;
    const float along = dx * cosf(exit.yaw_rad) + dy * sinf(exit.yaw_rad);
    if (along < 0.120f || (moving && along < 0.96f * hypotf(dx, dy))) return false;
    const NavPose at = {pivot.x_m, pivot.y_m, atan2f(dy, dx)};
    const NavPath probe = {.count = 2u, .points = {pivot, nominal}};
    if (!AmrPlanManeuverClear(map, approach, pivot, 0.0f) ||
        !AmrPlanManeuverClear(map, &at, nominal, 0.0f) ||
        AmrPlanClearPrefix(map, approach, &probe, 0u, true) != 2u) return false;
    path->points[path->count - 1u] = pivot;
    path->points[path->count++] = nominal;
    return true;
}

/* Move the second stop laterally within its DFS cell. It must still fit
 * after a 40 mm stop error. Do not displace the exit or the start. */
static bool paired_stop(const AmrMap *map, const NavPose *stop, const AmrMazeSearch *choice,
                        NavPoint *out)
{
    if (choice->next == choice->goal || choice->next == choice->stack[0]) return false;
    const NavPoint next = centre(choice->next);
    const bool along_y = current_cell(choice) % AMR_MAZE_CELLS == choice->next % AMR_MAZE_CELLS;
    static const int8_t shifts_mm[] = {70,-70,100,-100,110,-110};
    NavPath probe = {.count = 1u};
    for (unsigned i = 0; i < sizeof shifts_mm / sizeof *shifts_mm; ++i) {
        NavPoint candidate = next;
        if (along_y) candidate.x_m += 0.001f * shifts_mm[i];
        else candidate.y_m += 0.001f * shifts_mm[i];
        probe.points[0] = candidate;
        if (!AmrPlanSpinClear(map, candidate, NAV_ENDPOINT_TOLERANCE_M) ||
            !AmrPlanManeuverClear(map, stop, candidate, NAV_ENDPOINT_TOLERANCE_M) ||
            AmrPlanClearPrefix(map, stop, &probe, 0u, true) != 1u) continue;
        *out = candidate;
        return true;
    }
    return false;
}

const char *AmrMazeTurnRetreat(const AmrMazeSearch *search, const AmrMazeWalls *walls,
                               const AmrMap *map, const NavPose *pose, const NavPose *odom,
                               const NavReverseHistory *approach, const NavLidarStatus *scan,
                               uint32_t now, const NavPath *path)
{
    if (!search->active || !path->count || AmrMazeStepHasWall(search,walls) ||
        (search->step != AMR_MAZE_ADVANCE && search->step != AMR_MAZE_PARENT) ||
        AmrPlanSpinClear(map,(NavPoint){pose->x_m,pose->y_m},0.f)) return "turn_no_retreat";
    if (!NavReverseObserved(scan,now))
        return scan->reverse_obstacle.distance_mm ? "turn_rear_blocked" : "turn_rear_unobserved";
    if (!NavReverseHistoryCovers(approach,odom)) return "turn_track_unverified";
    if (!AmrPlanReverseClear(map,pose,.001f*AMR_REVERSE_DISTANCE_MM,false))
        return "turn_rear_blocked";
    const NavPoint end = NavReverseEnd(pose);
    const NavPoint a = centre(current_cell(search)), b = centre(search->next);
    const NavPose at = {end.x_m,end.y_m,pose->yaw_rad};
    if (!in_branch(end,a,b) || !AmrPlanSpinClear(map,end,.010f) ||
        !AmrPlanPathClear(map,&at,path,0u)) return "turn_no_safe_pivot";
    /* Only spend the one attempt if there is an observed departure from
     * the predicted pivot. Replan the full branch from the measured stop. */
    const float dx = path->points[0].x_m-end.x_m, dy = path->points[0].y_m-end.y_m;
    const float length = hypotf(dx,dy);
    if (length < NAV_ENDPOINT_TOLERANCE_M) return "turn_no_safe_pivot";
    const float f = fminf(1.f, DEPARTURE_OBSERVED_M / length);
    const NavPath probe = {.count=1u,.points={{end.x_m+f*dx,end.y_m+f*dy}}};
    if (AmrPlanClearPrefix(map,&at,&probe,0u,true) != 1u ||
        !AmrPlanManeuverClear(map,&at,probe.points[0],0.f)) return "turn_no_safe_pivot";
    return NULL;
}

static bool reserve_turn(AmrMazeSearch *search, const AmrMazeWalls *walls,
                         const AmrMap *map, const NavPose *pose, bool returning,
                         const AmrMazeStraight *straight, NavPath *path, bool moving)
{
    if (search->step != AMR_MAZE_ADVANCE && search->step != AMR_MAZE_PARENT) return false;
    /* Simulate the remaining arrivals on a copy. The controller still owns actual arrival. */
    AmrMazeSearch projected = *search;
    for (unsigned i = straight->passed + 1u; i < straight->count; ++i) {
        arrive(&projected);
        projected.next = straight->cells[i];
        projected.step = straight->step;
    }
    const NavPoint previous = centre(current_cell(&projected)), nominal = centre(projected.next);
    const int incoming = (int)projected.next - current_cell(&projected);
    const uint16_t last = path->count - 1u;
    if (path->points[last].x_m != nominal.x_m || path->points[last].y_m != nominal.y_m) return false;

    NavPose approach = *pose;
    if (moving) {
        const float distance = hypotf(nominal.x_m - pose->x_m, nominal.y_m - pose->y_m);
        if (distance < STOP_REFRESH_MIN_M || distance > STOP_REFRESH_MAX_M) return false;
    } else if (last != 0u) {
        const NavPoint from = last > 1u ? path->points[last - 2u] : (NavPoint){pose->x_m, pose->y_m};
        const NavPoint at = path->points[last - 1u];
        approach = (NavPose){at.x_m, at.y_m, atan2f(at.y_m - from.y_m, at.x_m - from.x_m)};
    }
    const float dx = nominal.x_m - approach.x_m, dy = nominal.y_m - approach.y_m;
    const float length = hypotf(dx, dy);
    if (length <= NAV_ENDPOINT_TOLERANCE_M ||
        dx * (nominal.x_m - previous.x_m) + dy * (nominal.y_m - previous.y_m) <= 0.0f)
        return false;
    const NavPose planned = {nominal.x_m, nominal.y_m, atan2f(dy, dx)};
    arrive(&projected);
    if (!returning && search->round_trip && AmrMazeAtGoal(&projected, false))
        return reserve_exit(map, &approach, nominal, previous, path, moving);
    const AmrMazeSearch arrived = projected;
    if (!AmrMazeSelect(&projected, walls, &planned, returning) ||
        (int)projected.next - current_cell(&projected) == incoming) return false;
    const NavPoint departure = centre(projected.next);
    if (AmrPlanManeuverClear(map, &planned, departure, NAV_ENDPOINT_TOLERANCE_M)) {
        /* Centre B may already work while centre C traps the next turn. */
        if (!AmrPlanSpinClear(map, departure, 0.0f) &&
            paired_stop(map, &planned, &projected, &search->reserved_stop)) {
            search->reserved_from = current_cell(&projected);
            search->reserved_to = projected.next;
            search->reserved = true;
        }
        return false;
    }

    /* Try nearby points within the same maze cell, starting with the smallest move. */
    static const int8_t offsets[][2] = {
        {-1,0}, {1,0}, {0,-1}, {0,1}, {-1,-1}, {-1,1}, {1,-1}, {1,1},
        {-2,0}, {2,0}, {0,-2}, {0,2},
    };
    NavPath probe = {.count = 1u};
    NavPoint paired_first = {0}, paired_second = {0}, observation = {0};
    bool paired = false, have_observation = false;
    for (unsigned i = 0; i < sizeof offsets / sizeof *offsets; ++i) {
        const NavPoint candidate = {nominal.x_m + offsets[i][0] * AMR_CELL_M,
                                    nominal.y_m + offsets[i][1] * AMR_CELL_M};
        const float ax = candidate.x_m - approach.x_m, ay = candidate.y_m - approach.y_m;
        const float approach_length = hypotf(ax, ay);
        if (approach_length <= NAV_ENDPOINT_TOLERANCE_M ||
            (moving && ax * dx + ay * dy < 0.94f * length * approach_length)) continue;
        const NavPose stop = {candidate.x_m, candidate.y_m, atan2f(ay, ax)};
        AmrMazeSearch choice = arrived;
        if (!AmrMazeSelect(&choice, walls, &stop, returning) || choice.next != projected.next ||
            !AmrPlanSpinClear(map, candidate, NAV_ENDPOINT_TOLERANCE_M)) continue;
        probe.points[0] = candidate;
        if (AmrPlanClearPrefix(map, &approach, &probe, 0u, true) != 1u ||
            !AmrPlanManeuverClear(map, &approach, candidate, 0.0f)) continue;
        if (!have_observation && !AmrPlanSpinClear(map, nominal, 0.0f)) {
            observation = candidate;
            have_observation = true;
        }
        if (!AmrPlanManeuverClear(map, &stop, departure, NAV_ENDPOINT_TOLERANCE_M) ||
            (choice.next != choice.goal && choice.next != choice.stack[0] &&
             !AmrPlanSpinClear(map, departure, 0.0f))) {
            if (!paired && paired_stop(map, &stop, &choice, &paired_second)) {
                paired_first = candidate;
                paired = true;
            }
            continue;
        }

        const float sx = departure.x_m - candidate.x_m, sy = departure.y_m - candidate.y_m;
        const float fraction = DEPARTURE_OBSERVED_M / hypotf(sx, sy);
        probe.points[0] = (NavPoint){candidate.x_m + fraction * sx, candidate.y_m + fraction * sy};
        if (AmrPlanClearPrefix(map, &stop, &probe, 0u, true) != 1u) continue;
        path->points[last] = candidate;
        return true;
    }
    if (paired) {
        path->points[last] = paired_first;
        search->reserved = true;
        search->reserved_from = current_cell(&projected);
        search->reserved_to = projected.next;
        search->reserved_stop = paired_second;
        return true;
    }
    if (have_observation) {
        path->points[last] = observation;
        return true;
    }
    return false;
}

/* A displaced wall can also clip the centre of the neighbouring cell.
 * After changing branches, use a verified in-cell observation stop if
 * neither the centre nor the usual turn-aware approach is available. */
static bool alternate_stop(const AmrMazeSearch *search, const AmrMap *map,
                           const NavPose *pose, NavPath *path)
{
    if (search->step != AMR_MAZE_ADVANCE || search->next == search->goal) return false;
    const unsigned current = current_cell(search);
    const unsigned x = current % AMR_MAZE_CELLS, y = current / AMR_MAZE_CELLS;
    const uint64_t incident = (UINT64_C(3) << edge_index(false, y, x)) |
                              (UINT64_C(3) << edge_index(true, x, y));
    if ((search->blocked_edges & incident) == 0u) return false;

    const NavPoint goal = centre(search->next);
    unsigned best = UINT_MAX;
    NavPoint stop = goal;
    for (int dx = -2; dx <= 2; ++dx) {
        for (int dy = -2; dy <= 2; ++dy) {
            const unsigned distance2 = (unsigned)(dx * dx + dy * dy);
            if (distance2 == 0u || distance2 >= best) continue;
            const NavPoint candidate = {goal.x_m + dx * AMR_CELL_M, goal.y_m + dy * AMR_CELL_M};
            path->points[0] = candidate;
            if (!AmrPlanSpinClear(map, candidate, NAV_ENDPOINT_TOLERANCE_M) ||
                !AmrPlanManeuverClear(map, pose, candidate, 0.0f) ||
                AmrPlanClearPrefix(map, pose, path, 0u, true) != 1u) continue;
            best = distance2;
            stop = candidate;
        }
    }
    path->points[0] = stop;
    return best != UINT_MAX;
}

const char *AmrMazePrepareRoute(AmrMazeSearch *search, const AmrMazeWalls *walls,
                                const AmrMap *map, const NavPose *pose, bool returning,
                                AmrMazeStraight *straight, NavPath *path)
{
    if (search->reserved) {
        const NavPoint end = search->reserved_stop;
        const uint8_t current = current_cell(search);
        path->count = 1u;
        path->points[0] = end;
        if (current == search->reserved_from && search->next == search->reserved_to &&
            (search->step == AMR_MAZE_ADVANCE || search->step == AMR_MAZE_PARENT) &&
            !AmrMazeStepHasWall(search, walls) &&
            in_branch((NavPoint){pose->x_m, pose->y_m}, centre(current), centre(search->next)) &&
            AmrPlanSpinClear(map, end, NAV_ENDPOINT_TOLERANCE_M) &&
            AmrPlanManeuverClear(map, pose, end, 0.0f) &&
            AmrPlanClearPrefix(map, pose, path, 0u, true) == 1u) {
            *straight = (AmrMazeStraight){0};
            return NULL;
        }
        search->reserved = false;
    }
    const char *rejection = plan_step_rejection(search, walls, map, pose, path);
    if (rejection == NULL) {
        AmrMazeExtendStraight(straight, search, walls, map, pose, returning, path);
        (void)reserve_turn(search, walls, map, pose, returning, straight, path, false);
        return NULL;
    }

    *straight = (AmrMazeStraight){0};
    const NavPoint from = centre(current_cell(search)), to = centre(search->next);
    if (search->step != AMR_MAZE_NO_STEP && !AmrMazeStepHasWall(search, walls) &&
        in_branch((NavPoint){pose->x_m, pose->y_m}, from, to)) {
        path->count = 1u;
        path->points[0] = to;
        if (reserve_turn(search, walls, map, pose, returning, straight, path, false)) return NULL;
        if (alternate_stop(search, map, pose, path)) return NULL;
    }
    path->count = 0u;
    return rejection;
}

bool AmrMazeRefreshStop(AmrMazeSearch *search, const AmrMazeWalls *walls,
                         const AmrMap *map, const NavPose *pose, bool returning,
                         const AmrMazeStraight *straight, NavPath *path)
{
    return path->count != 0u && reserve_turn(search, walls, map, pose, returning, straight, path, true);
}

void AmrMazeBeginRescan(AmrMazeSearch *search)
{
    search->clear_scans = 0u;
    search->blocked_scans = 0u;
}

static bool observed_blockage(const AmrMap *map, const NavPose *pose, NavPoint from, NavPoint to)
{
    if (!in_branch((NavPoint){pose->x_m, pose->y_m}, from, to)) return false;
    const bool horizontal = from.y_m != to.y_m;
    const float start = horizontal ? from.y_m : from.x_m;
    const float goal = horizontal ? to.y_m : to.x_m;
    const float position = horizontal ? pose->y_m : pose->x_m;
    if ((goal - position) * (goal - start) <= 0.0f) return false;
    const float boundary = 0.5f * (start + goal);
    const float low = fmaxf(fminf(position, goal), boundary - BLOCKAGE_BAND_M);
    const float high = fminf(fmaxf(position, goal), boundary + BLOCKAGE_BAND_M);
    const float lateral = horizontal ? from.x_m : from.y_m;
    const float radius = 0.001f * AMR_PLAN_CLEARANCE_MM;
    /* Axle positions for which the complete body fits within this branch. */
    const float left = lateral - 0.5f * PITCH_M + radius;
    const float right = lateral + 0.5f * PITCH_M - radius;
    const float half_cell = 0.5f * AMR_CELL_M;
    /* On a raster centreline, obstacles in the adjacent rows are at most
     * half a cell away. Use the guaranteed lateral extent of the same
     * clearance circle as the route checker, then merge the intervals. */
    const float half_span = half_cell + sqrtf(radius * radius - half_cell * half_cell);
    const int first = map_coordinate(left - half_span), last = map_coordinate(right + half_span);
    for (int across = map_coordinate(low); across <= map_coordinate(high); ++across) {
        const float section = AMR_MAP_ORIGIN_M + (across + 0.5f) * AMR_CELL_M;
        if (section <= low || section >= high) continue;
        float covered = left;
        unsigned supported = 0u;
        for (int along = first; along <= last; ++along) {
            const float line = AMR_MAP_ORIGIN_M + (along + 0.5f) * AMR_CELL_M;
            if (line + half_span < left || line - half_span > right) continue;
            if (line - half_span > covered) break;
            bool occupied = false, hit = false;
            for (int offset = -1; offset <= 1; ++offset) {
                const int row = across + offset;
                if (AmrMapCell(map, horizontal ? along : row, horizontal ? row : along) != AMR_CELL_OCCUPIED)
                    continue;
                occupied = true;
                const unsigned index = map_index(horizontal, row, along);
                hit |= (map->hit_mask[index / 8u] & (1u << (index % 8u))) != 0u;
            }
            if (occupied) covered = fmaxf(covered, line + half_span);
            if (hit) ++supported;
        }
        if (covered >= right && supported >= 3u) return true;
    }
    return false;
}

AmrMazeRecovery AmrMazeRescan(AmrMazeSearch *search, const AmrMazeWalls *walls,
                              const AmrMap *map, const NavPose *pose, bool clear)
{
    if (AmrMazeStepHasWall(search, walls)) return AMR_MAZE_ABANDON;
    if (clear) {
        search->blocked_scans = 0u;
        return ++search->clear_scans >= CLEAR_CONFIRM_SCANS ? AMR_MAZE_RETRY : AMR_MAZE_WAIT;
    }

    search->clear_scans = 0u;
    if (search->step != AMR_MAZE_ADVANCE ||
        !observed_blockage(map, pose, centre(current_cell(search)), centre(search->next))) {
        search->blocked_scans = 0u;
        return AMR_MAZE_WAIT;
    }
    if (++search->blocked_scans < BLOCKAGE_CONFIRM_SCANS) return AMR_MAZE_WAIT;
    search->blocked_edges |= shared_edge(current_cell(search), search->next);
    return AMR_MAZE_SKIP_BLOCKED;
}

void AmrMazeAbandon(AmrMazeSearch *search, const NavPose *pose)
{
    search->reserved = false;
    const uint8_t current = current_cell(search);
    const NavPoint point = centre(current);
    search->step = hypotf(point.x_m - pose->x_m, point.y_m - pose->y_m) <= NAV_ENDPOINT_TOLERANCE_M
                   ? AMR_MAZE_NO_STEP : AMR_MAZE_RECENTER;
    AmrMazeBeginRescan(search);
}
