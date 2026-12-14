#include "amr_plan.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static AmrMap map;
static NavPath path;

static void fill(int x1, int y1, int x2, int y2, int8_t evidence)
{
    for (int y = y1; y <= y2; ++y) {
        for (int x = x1; x <= x2; ++x) {
            map.evidence[y * AMR_MAP_SIZE + x] = evidence;
        }
    }
}

static NavPose pose_at(int x, int y)
{
    NavPoint center = AmrMapCellCenter(x, y);
    return (NavPose){center.x_m, center.y_m, NAV_INITIAL_YAW_RAD};
}

static bool route_is_orthogonal(NavPose start)
{
    NavPoint from = {start.x_m, start.y_m};
    if (path.count == 0u) return false;
    for (unsigned i = 0; i < path.count; ++i) {
        const float dx = fabsf(path.points[i].x_m - from.x_m);
        const float dy = fabsf(path.points[i].y_m - from.y_m);
        if (dx > 0.04f && dy > 0.04f) return false;
        from = path.points[i];
    }
    return true;
}

static float route_length(NavPose start)
{
    NavPoint from = {start.x_m, start.y_m};
    float length = 0.0f;
    for (unsigned i = 0; i < path.count; ++i) {
        NavPoint to = path.points[i];
        length += hypotf(to.x_m - from.x_m, to.y_m - from.y_m);
        from = to;
    }
    return length;
}

static void assert_forward_route(NavPose start, NavPoint goal)
{
    assert(AmrPlanRoute(&map, &start, goal, true, NULL, 0, &path) == AMR_PLAN_GOAL);
    assert(AmrPlanClearPrefix(&map, &start, &path, 0, true) == path.count);
    float previous_y = start.y_m;
    for (unsigned i = 0; i < path.count; ++i) {
        assert(path.points[i].y_m >= previous_y - 0.001f);
        previous_y = path.points[i].y_m;
    }
    assert(path.points[path.count - 1u].x_m == goal.x_m && previous_y == goal.y_m);
}

static void test_corridor_retraces_are_shortened(void)
{
    const NavPose start = {0.0f, 0.677f, NAV_INITIAL_YAW_RAD};
    const NavPoint goal = {1.354f, 2.031f};
    AmrMapReset(&map);
    fill(48, 45, 93, 98, -10);
    fill(73, 58, 73, 68, 12);
    fill(72, 62, 76, 62, 12);
    /* Centreline fitting produces a short, avoidable north/south reversal. */
    assert_forward_route(start, goal);

    AmrMapReset(&map);
    fill(48, 45, 93, 98, -10);
    fill(70, 83, 71, 83, 12);
    fill(72, 67, 72, 76, 12);
    fill(62, 69, 73, 69, 12);
    /* The reversal also has a 35 mm lateral step between its legs. */
    assert_forward_route(start, goal);
}

static void test_wall_and_return(void)
{
    AmrMapReset(&map);
    fill(37, 35, 75, 78, -8);
    fill(55, 43, 55, 68, 8);
    NavPose start = pose_at(46, 56);
    NavPose exit = pose_at(65, 56);
    assert(AmrPlanRoute(&map, &start, (NavPoint){exit.x_m, exit.y_m}, true, NULL, 0, &path) == AMR_PLAN_GOAL);
    const float outbound = route_length(start);
    const float straight = hypotf(exit.x_m - start.x_m, exit.y_m - start.y_m);
    /* The wall blocks the straight line. String pulling may cut the grid corners. */
    assert(path.count >= 2u);
    assert(outbound > straight + 4.0f * AMR_CELL_M);
    assert(outbound < 51.0f * AMR_CELL_M);
    assert(AmrPlanPathClear(&map, &start, &path, 0));

    assert(AmrPlanRoute(&map, &exit, (NavPoint){start.x_m, start.y_m}, false, NULL, 0, &path) == AMR_PLAN_GOAL);
    const float inbound = route_length(exit);
    assert(inbound > straight + 4.0f * AMR_CELL_M);
    assert(inbound < 51.0f * AMR_CELL_M);
    assert(AmrPlanPathClear(&map, &exit, &path, 0));

    /* Block the remaining route with a newly observed wall. */
    fill(60, 54, 70, 54, 8);
    fill(60, 58, 70, 58, 8);
    assert(!AmrPlanPathClear(&map, &exit, &path, 0));
    assert(AmrPlanRoute(&map, &exit, (NavPoint){start.x_m, start.y_m}, false, NULL, 0, &path) == AMR_PLAN_NONE);
    assert(path.count == 0);
}

static void test_frontier_and_rejection(void)
{
    AmrMapReset(&map);
    fill(44, 44, 64, 59, -8);
    NavPose start = pose_at(55, 49);
    NavPoint exit = AmrMapCellCenter(55, 74);
    assert(AmrMapCell(&map, 55, 74) == AMR_CELL_UNKNOWN);
    assert(AmrPlanRoute(&map, &start, exit, false, NULL, 0, &path) == AMR_PLAN_GOAL);
    int x, y;
    assert(AmrMapWorldToCell(path.points[path.count - 1u].x_m, path.points[path.count - 1u].y_m, &x, &y));
    assert(x == 55 && y == 74);
    assert(AmrPlanPathClear(&map, &start, &path, 0));

    /* Occupied cells still close the goal. Exploration then uses a frontier. */
    fill(40, 61, 80, 80, 8);
    assert(AmrPlanRoute(&map, &start, exit, false, NULL, 0, &path) == AMR_PLAN_NONE);
    assert(AmrPlanRoute(&map, &start, exit, true, NULL, 0, &path) == AMR_PLAN_FRONTIER);
    assert(AmrPlanPathClear(&map, &start, &path, 0));
    NavPoint previous = path.points[path.count - 1];
    assert(AmrPlanRoute(&map, &start, exit, true, &previous, 1, &path) == AMR_PLAN_FRONTIER);
    NavPoint alternate = path.points[path.count - 1];
    assert(hypotf(previous.x_m - alternate.x_m, previous.y_m - alternate.y_m) > 0.209f);
    assert(AmrPlanPathClear(&map, &start, &path, 0));

    fill(55, 49, 55, 49, 8);
    assert(AmrPlanRoute(&map, &start, exit, true, NULL, 0, &path) == AMR_PLAN_NONE);
}

static void test_exact_endpoint(void)
{
    AmrMapReset(&map);
    fill(54, 54, 59, 59, -8);
    NavPose start = pose_at(55, 55);
    NavPoint goal = AmrMapCellCenter(55, 58);
    goal.x_m += 0.017f;
    goal.y_m += 0.012f;
    assert(AmrPlanRoute(&map, &start, goal, false, NULL, 0, &path) == AMR_PLAN_GOAL);
    assert(path.count == 1 && path.points[0].x_m == goal.x_m && path.points[0].y_m == goal.y_m);
    assert(AmrPlanPathClear(&map, &start, &path, 0));
    assert(!AmrPlanPathClear(&map, &start, &path, 1));
}

static void test_direct_goal_requires_observed_clear_route(void)
{
    AmrMapReset(&map);
    fill(47, 47, 67, 68, -8);
    const NavPose start = pose_at(55, 55);
    const NavPoint goal = AmrMapCellCenter(62, 61);
    assert(AmrPlanRoute(&map, &start, goal, true, NULL, 0, &path) == AMR_PLAN_GOAL);
    assert(path.count == 1u && path.points[0].x_m == goal.x_m && path.points[0].y_m == goal.y_m);
    assert(AmrPlanPathClear(&map, &start, &path, 0));

    /* A diagonal may not bypass a remembered directed crossing. */
    AmrPlanBlockedStep blocked;
    assert(AmrPlanFirstStep(&start, &path, 0u, &blocked));
    assert(AmrPlanRouteAvoiding(&map, &start, goal, true, NULL, 0, &blocked, 1, &path) == AMR_PLAN_GOAL);
    assert(path.count > 1u && AmrPlanPathAvoids(&start, &path, 0u, &blocked, 1u));

    /* An occupied cell beside the direct centreline intersects the swept footprint. */
    path = (NavPath){.count = 1u, .points = {goal}};
    fill(58, 60, 58, 60, 8);
    assert(!AmrPlanPathClear(&map, &start, &path, 0));
    assert(AmrPlanRoute(&map, &start, goal, true, NULL, 0, &path) == AMR_PLAN_GOAL);
    assert(path.count > 1u && AmrPlanPathClear(&map, &start, &path, 0));

    fill(58, 60, 58, 60, -8);
    fill(59, 58, 59, 58, 0);
    assert(AmrMapCell(&map, 59, 58) == AMR_CELL_UNKNOWN);
    assert(AmrPlanRoute(&map, &start, goal, true, NULL, 0, &path) == AMR_PLAN_GOAL);
    assert(path.count > 1u);
    assert(path.points[path.count - 1u].x_m == goal.x_m && path.points[path.count - 1u].y_m == goal.y_m);
    assert(AmrPlanPathClear(&map, &start, &path, 0));

    fill(62, 61, 62, 61, 0);
    assert(AmrMapCell(&map, 62, 61) == AMR_CELL_UNKNOWN);
    assert(AmrPlanRoute(&map, &start, goal, false, NULL, 0, &path) == AMR_PLAN_GOAL);
    assert(path.count > 1u);
    assert(path.points[path.count - 1u].x_m == goal.x_m && path.points[path.count - 1u].y_m == goal.y_m);
    assert(AmrPlanPathClear(&map, &start, &path, 0));

    /* Beyond the old 1 m shortcut, a fully observed corridor is still one segment. */
    fill(30, 54, 100, 56, -8);
    const NavPose far_start = pose_at(32, 55);
    const NavPoint far_goal = AmrMapCellCenter(96, 55);
    assert(hypotf(far_goal.x_m - far_start.x_m, far_goal.y_m - far_start.y_m) > 1.0f);
    assert(AmrPlanRoute(&map, &far_start, far_goal, false, NULL, 0, &path) == AMR_PLAN_GOAL);
    assert(path.count == 1u && path.points[0].x_m == far_goal.x_m && path.points[0].y_m == far_goal.y_m);
    assert(AmrPlanPathClear(&map, &far_start, &path, 0));
}

static void test_replan_around_blocked_step_to_nonzero_home(void)
{
    AmrMapReset(&map);
    fill(48, 48, 68, 65, -8);
    NavPose exit = pose_at(55, 57);
    exit.x_m += 0.030f;
    NavPoint home = AmrMapCellCenter(62, 57);
    home.x_m += 0.018f;
    home.y_m += 0.009f;
    const uint16_t exit_cell = 57 * AMR_MAP_SIZE + 55;
    assert(AmrPlanRoute(&map, &exit, home, false, NULL, 0, &path) == AMR_PLAN_GOAL);
    const float direct_length = route_length(exit);
    AmrPlanBlockedStep blocked;
    assert(AmrPlanFirstStep(&exit, &path, 0, &blocked));
    assert(blocked.cell == exit_cell && blocked.direction == 0);
    assert(!AmrPlanPathAvoids(&exit, &path, 0, &blocked, 1));

    assert(AmrPlanRouteAvoiding(&map, &exit, home, false, NULL, 0, &blocked, 1, &path) == AMR_PLAN_GOAL);
    assert(AmrPlanPathClear(&map, &exit, &path, 0));
    assert(AmrPlanPathAvoids(&exit, &path, 0, &blocked, 1));
    assert(route_length(exit) > direct_length);
    assert(path.points[path.count - 1].x_m == home.x_m && path.points[path.count - 1].y_m == home.y_m);
    AmrPlanBlockedStep alternate;
    assert(AmrPlanFirstStep(&exit, &path, 0, &alternate));
    assert(alternate.cell == exit_cell && alternate.direction >= 2);

    /* The original edge can still be used in the opposite direction. */
    NavPose back = {home.x_m, home.y_m, NAV_INITIAL_YAW_RAD};
    const NavPoint old_exit = {exit.x_m, exit.y_m};
    assert(AmrPlanRouteAvoiding(&map, &back, old_exit, false, NULL, 0, &blocked, 1, &path) == AMR_PLAN_GOAL);
    assert(path.count == 1);
    assert(AmrPlanPathAvoids(&back, &path, 0, &blocked, 1));
}

static void test_step_uses_first_boundary_and_skips_reached_waypoint(void)
{
    const NavPoint centre = AmrMapCellCenter(55, 57);
    const NavPose pose = {centre.x_m + 0.030f, centre.y_m, NAV_INITIAL_YAW_RAD};
    AmrPlanBlockedStep step;
    const uint16_t cell = 57 * AMR_MAP_SIZE + 55;
    path = (NavPath){.count = 1, .points = {{pose.x_m + 0.080f, pose.y_m + 0.160f}}};
    assert(AmrPlanFirstStep(&pose, &path, 0, &step));
    assert(step.cell == cell && step.direction == 0);

    path = (NavPath){.count = 2, .points = {{pose.x_m + 0.010f, pose.y_m},
                                           {pose.x_m, pose.y_m + 0.140f}}};
    assert(AmrPlanFirstStep(&pose, &path, 0, &step));
    assert(step.cell == cell && step.direction == 2);
}

static void test_clear_centre_does_not_guarantee_clear_body(void)
{
    AmrMapReset(&map);
    fill(47, 46, 68, 70, -8);
    fill(58, 65, 58, 65, 8);
    const NavPose start = pose_at(55, 54);
    NavPoint goal = AmrMapCellCenter(55, 63);
    assert(AmrPlanRoute(&map, &start, goal, false, NULL, 0, &path) == AMR_PLAN_GOAL);
    assert(AmrPlanPathClear(&map, &start, &path, 0));
    /* Shift within the same clear cell towards an occupied cell's corner. */
    goal.x_m += 0.030f;
    goal.y_m += 0.020f;
    assert(AmrMapCell(&map, 55, 63) == AMR_CELL_FREE);
    path = (NavPath){.count = 1u, .points = {goal}};
    assert(!AmrPlanPathClear(&map, &start, &path, 0));
    assert(AmrPlanRoute(&map, &start, goal, false, NULL, 0, &path) == AMR_PLAN_NONE);
}

static bool maze_open(int x, int y)
{
    static const bool layout[5][5] = {
        {true, false, true, false, false},
        {true, true, true, true, true},
        {false, false, true, false, false},
        {false, true, true, true, true},
        {true, true, false, false, true},
    };
    return x >= 0 && x < 5 && y >= 0 && y < 5 && layout[y][x];
}

static float wall_intersection(float primary, float other, float ray_primary, float ray_other,
                               float wall, float edge_center, float nearest)
{
    const float half_cell = 0.35f;
    if (fabsf(ray_primary) < 0.000001f) return nearest;
    float distance = (wall - primary) / ray_primary;
    float intersection = other + distance * ray_other;
    if (distance > 0.0f && distance < nearest &&
        intersection >= edge_center - half_cell && intersection <= edge_center + half_cell) {
        return distance;
    }
    return nearest;
}

static float raycast(NavPose pose, float direction_x, float direction_y)
{
    const float side = 0.70f;
    float nearest = 6.0f;
    for (int y = 0; y < 5; ++y) {
        for (int x = 0; x < 5; ++x) {
            if (!maze_open(x, y)) continue;
            for (int s = -1; s <= 1; s += 2) {
                if (!maze_open(x + s, y)) {
                    nearest = wall_intersection(pose.x_m, pose.y_m, direction_x, direction_y,
                                                side * (x + 0.5f * s), side * y, nearest);
                }
                if (!maze_open(x, y + s)) {
                    nearest = wall_intersection(pose.y_m, pose.x_m, direction_y, direction_x,
                                                side * (y + 0.5f * s), side * x, nearest);
                }
            }
        }
    }
    return nearest;
}

typedef struct {
    bool vertical;
    int line, first, limit;
} MazeWall;

/* Vertex indices from the course diagram. Cell centres are at multiples of 0.7 m. */
static const MazeWall teacher_walls[] = {
    {true, 0, 0, 5}, {true, 5, 0, 5}, {false, 0, 0, 5}, {false, 5, 0, 5},
    {true, 1, 1, 3}, {true, 1, 4, 5}, {true, 2, 2, 4}, {true, 3, 3, 4},
    {true, 4, 0, 1}, {true, 4, 2, 3}, {false, 1, 1, 2}, {false, 1, 3, 4},
    {false, 2, 2, 4}, {false, 4, 2, 4},
};

static float teacher_raycast(NavPose pose, float direction_x, float direction_y)
{
    float nearest = 6.0f;
    for (size_t i = 0; i < sizeof teacher_walls / sizeof teacher_walls[0]; ++i) {
        const MazeWall wall = teacher_walls[i];
        const float position = 0.70f * (wall.line - 0.5f);
        for (int cell = wall.first; cell < wall.limit; ++cell) {
            const float edge_center = 0.70f * cell;
            if (wall.vertical) {
                nearest = wall_intersection(pose.x_m, pose.y_m, direction_x, direction_y,
                                            position, edge_center, nearest);
            } else {
                nearest = wall_intersection(pose.y_m, pose.x_m, direction_y, direction_x,
                                            position, edge_center, nearest);
            }
        }
    }
    return nearest;
}

static float teacher_wall_distance(NavPose pose)
{
    float nearest = INFINITY;
    for (size_t i = 0; i < sizeof teacher_walls / sizeof teacher_walls[0]; ++i) {
        const MazeWall wall = teacher_walls[i];
        const float across = wall.vertical ? pose.x_m : pose.y_m;
        const float along = wall.vertical ? pose.y_m : pose.x_m;
        const float wall_line = 0.70f * (wall.line - 0.5f);
        const float first = 0.70f * (wall.first - 0.5f);
        const float limit = 0.70f * (wall.limit - 0.5f);
        const float along_gap = fmaxf(0.0f, fmaxf(first - along, along - limit));
        nearest = fminf(nearest, hypotf(across - wall_line, along_gap));
    }
    return nearest;
}

typedef float (*MazeRaycast)(NavPose pose, float direction_x, float direction_y);

/* Start with an empty OGM and ideal odometry. Each accepted waypoint advances
 * the true pose through the synthetic maze. ICP affects the integrated grid. */
static void run_lidar_maze_round_trip(MazeRaycast cast, NavPoint home, NavPoint goal)
{
    AmrMapReset(&map);
    path.count = 0;
    NavPose pose = {home.x_m, home.y_m, NAV_INITIAL_YAW_RAD};
    NavPoint rejected[16];
    uint8_t rejected_count = 0;
    uint16_t waypoint = 0;
    bool returning = false;
    AmrPlanResult leg = AMR_PLAN_NONE;
    const float radius = 0.001f * AMR_PLAN_CLEARANCE_MM;
    for (unsigned cycle = 0; cycle < 800; ++cycle) {
        if (cast == teacher_raycast) assert(teacher_wall_distance(pose) >= radius);
        AmrScan scan;
        const NavPoint sensor = NavLidarOrigin(&pose);
        const NavPose ray_origin = {sensor.x_m, sensor.y_m, pose.yaw_rad};
        for (unsigned bin = 0; bin < AMR_SCAN_BINS; ++bin) {
            float angle = pose.yaw_rad + 6.28318530718f * bin / AMR_SCAN_BINS;
            const float x = cosf(angle), y = sinf(angle);
            const float distance = cast(ray_origin, x, y);
            assert(hypotf(sensor.x_m + distance * x - pose.x_m,
                          sensor.y_m + distance * y - pose.y_m) >= radius);
            scan.distance_mm[bin] = (uint16_t)(1000.0f * distance + 0.5f);
        }
        NavPose corrected = pose;
        assert(AmrMapUpdate(&map, &scan, &corrected, true, 0.0f, 0.0f, 0.0f));
        if (hypotf(pose.x_m - goal.x_m, pose.y_m - goal.y_m) < NAV_ENDPOINT_TOLERANCE_M) {
            if (returning) return;
            returning = true;
            goal = home;
            path.count = 0;
            rejected_count = 0;
            leg = AMR_PLAN_NONE;
        }
        if (waypoint >= path.count || !AmrPlanPathClear(&map, &pose, &path, waypoint)) {
            if (leg == AMR_PLAN_FRONTIER && waypoint >= path.count &&
                rejected_count < sizeof rejected / sizeof rejected[0]) {
                rejected[rejected_count++] = path.points[path.count - 1];
            }
            leg = AmrPlanRoute(&map, &pose, goal, !returning, rejected, rejected_count, &path);
            if (leg == AMR_PLAN_NONE) {
                fprintf(stderr, "maze from (%.2f, %.2f) to (%.2f, %.2f): no route at (%.3f, %.3f), scan %u\n",
                        home.x_m, home.y_m, goal.x_m, goal.y_m, pose.x_m, pose.y_m, cycle);
            }
            assert(leg != AMR_PLAN_NONE);
            assert(!returning || leg == AMR_PLAN_GOAL);
            assert(AmrPlanPathClear(&map, &pose, &path, 0u));
            waypoint = 0;
        }
        float dx = path.points[waypoint].x_m - pose.x_m;
        float dy = path.points[waypoint].y_m - pose.y_m;
        float distance = hypotf(dx, dy);
        if (distance < 0.025f) {
            ++waypoint;
            continue;
        }
        float fraction = fminf(distance, 0.04f) / distance;
        pose.x_m += fraction * dx;
        pose.y_m += fraction * dy;
        pose.yaw_rad = atan2f(dy, dx);
    }
    assert(!"synthetic maze round trip timed out");
}

/* A diagonal corridor records one grid corner per cell. The old 64-point cap
 * discarded that route even though the centreline is clear. */
static void test_long_diagonal_is_not_unreachable(void)
{
    AmrMapReset(&map);
    const int width = 8;
    for (int y = 0; y < AMR_MAP_SIZE; ++y) {
        for (int x = 0; x < AMR_MAP_SIZE; ++x) {
            if (x < 15 || y < 15 || x > 95 || y > 95 || x - y > width || y - x > width) {
                map.evidence[y * AMR_MAP_SIZE + x] = 8;
            }
        }
    }
    const NavPoint origin = AmrMapCellCenter(20, 20);
    const NavPose start = {origin.x_m, origin.y_m, 0.0f};
    const NavPoint goal = AmrMapCellCenter(90, 90);
    assert(AmrPlanRoute(&map, &start, goal, false, NULL, 0, &path) == AMR_PLAN_GOAL);
    assert(path.count >= 1u && path.count <= 16u);
    assert(path.points[path.count - 1u].x_m == goal.x_m);
    assert(path.points[path.count - 1u].y_m == goal.y_m);
    assert(AmrPlanPathClear(&map, &start, &path, 0u));
}

static void test_teacher_maze_round_trips(void)
{
    const NavPoint known_home = {0.0f, 0.70f};
    const NavPoint known_exit = {1.40f, 2.10f};
    run_lidar_maze_round_trip(teacher_raycast, known_home, known_exit);

    int x, y;
    assert(AmrMapWorldToCell(0.35f, 0.70f, &x, &y));
    assert(AmrMapCell(&map, x, y) == AMR_CELL_OCCUPIED);
    assert(AmrMapWorldToCell(known_home.x_m, known_home.y_m, &x, &y));
    assert(AmrMapCell(&map, x, y) == AMR_CELL_FREE);

    const NavPoint other_home = {2.80f, 0.0f};
    const NavPoint other_exit = {0.70f, 2.10f};
    run_lidar_maze_round_trip(teacher_raycast, other_home, other_exit);
    run_lidar_maze_round_trip(teacher_raycast, other_home, known_exit);
}

static void test_replan_keeps_only_the_observed_clear_prefix(void)
{
    AmrMapReset(&map);
    fill(0, 0, AMR_MAP_SIZE - 1, AMR_MAP_SIZE - 1, -8);
    const NavPose start = {2.80f, 0.37f, NAV_INITIAL_YAW_RAD};
    const NavPath route = {.count = 3u, .points = {{2.80f, 0.70f}, {2.80f, 1.40f}, {1.40f, 2.10f}}};
    int x, y;
    assert(AmrMapWorldToCell(1.89f, 1.89f, &x, &y));
    fill(x, y, x, y, 8);
    assert(!AmrPlanPathClear(&map, &start, &route, 0u));
    assert(AmrPlanClearPrefix(&map, &start, &route, 0u, true) == 2u);

    assert(AmrMapWorldToCell(2.80f, 1.05f, &x, &y));
    fill(x, y, x, y, 0);
    assert(AmrPlanClearPrefix(&map, &start, &route, 0u, false) == 2u);
    assert(AmrPlanClearPrefix(&map, &start, &route, 0u, true) == 1u);

    assert(AmrMapWorldToCell(2.80f, 0.77f, &x, &y));
    fill(x, y, x, y, 8);
    assert(AmrPlanClearPrefix(&map, &start, &route, 0u, false) == 0u);
}

static void test_live_clearance_replans_around_an_extending_wall(void)
{
    AmrMapReset(&map);
    fill(0, 0, AMR_MAP_SIZE - 1, AMR_MAP_SIZE - 1, -8);
    const NavPose approaching = {0.702f, 2.186f, 0.515f};
    const NavPose near_wall = {1.097f, 2.391f, 0.164f};
    const NavPoint exit = {1.354f, 2.031f};
    const NavPath shortcut = {.count = 3u, .points = {{1.500f, 2.625f}, {1.500f, 2.031f}, exit}};
    int x, begin_y, tip_y;
    assert(AmrMapWorldToCell(1.120f, 1.200f, &x, &begin_y));
    assert(AmrMapWorldToCell(1.120f, 2.240f, &x, &tip_y));
    fill(x, begin_y, x, tip_y, 12);
    fill(x, tip_y + 1, x, tip_y + 1, 0);
    assert(AmrPlanActiveSegmentClear(&map, &approaching, &shortcut, 0u));

    /* EXP-015: the newly visible wall tip is beside the centreline. */
    fill(x, tip_y + 1, x, tip_y + 1, 12);
    assert(AmrPlanOccupiedPrefix(&map, &approaching, &shortcut, 0u) > 0u);
    assert(AmrPlanOccupiedPrefix(&map, &near_wall, &shortcut, 0u) > 0u);
    assert(!AmrPlanActiveSegmentClear(&map, &approaching, &shortcut, 0u));
    assert(!AmrPlanActiveSegmentClear(&map, &near_wall, &shortcut, 0u));
    assert(!AmrPlanActiveSegmentClear(&map, &approaching, &shortcut, shortcut.count));

    const NavPath split = {.count = 2u, .points = {{0.875f, 2.27f}, {1.500f, 2.625f}}};
    int first_x, first_y;
    assert(AmrMapWorldToCell(split.points[0].x_m, split.points[0].y_m, &first_x, &first_y));
    fill(first_x, first_y, first_x, first_y, 0);
    assert(AmrPlanActiveSegmentClear(&map, &approaching, &split, 0u));
    assert(AmrPlanClearPrefix(&map, &approaching, &split, 0u, false) == 1u);
    assert(AmrPlanClearPrefix(&map, &approaching, &split, 0u, true) == 0u);
    assert(!AmrPlanActiveSegmentClear(&map, &approaching, &split, 1u));
    fill(first_x, first_y, first_x, first_y, -8);

    AmrPlanBlockedStep blocked;
    assert(AmrPlanFirstStep(&approaching, &shortcut, 0u, &blocked));
    assert(AmrPlanRouteAvoiding(&map, &approaching, exit, true, NULL, 0u, &blocked, 1u, &path) == AMR_PLAN_GOAL);
    assert(AmrPlanPathClear(&map, &approaching, &path, 0u));
    assert(AmrPlanPathAvoids(&approaching, &path, 0u, &blocked, 1u));
    assert(path.points[path.count - 1u].x_m == exit.x_m);
    assert(path.points[path.count - 1u].y_m == exit.y_m);
}

static void test_corridor_stays_centred_and_orthogonal(void)
{
    AmrMapReset(&map);
    fill(40, 40, 70, 80, -8);
    fill(40, 40, 49, 80, 8);
    fill(59, 40, 70, 80, 8);
    const NavPose start = pose_at(52, 45);
    const NavPoint goal = AmrMapCellCenter(52, 75);
    const float centre = 0.5f * (AmrMapCellCenter(50, 45).x_m + AmrMapCellCenter(58, 45).x_m);
    assert(AmrPlanRoute(&map, &start, goal, false, NULL, 0, &path) == AMR_PLAN_GOAL);
    assert(route_is_orthogonal(start));
    assert(AmrPlanPathClear(&map, &start, &path, 0));
    assert(path.points[path.count - 1u].x_m == goal.x_m);
    assert(path.points[path.count - 1u].y_m == goal.y_m);
    assert(path.count >= 2u);
    const NavPoint approach = path.points[path.count - 2u];
    assert(fabsf(approach.y_m - goal.y_m) <= 0.04f);
    assert(fabsf(approach.x_m - centre) < 0.08f);
    assert(fabsf(approach.x_m - start.x_m) > 0.10f);
}

static void test_corridor_replan_joins_forward_without_a_pivot(void)
{
    AmrMapReset(&map);
    fill(0, 0, AMR_MAP_SIZE - 1, AMR_MAP_SIZE - 1, -8);
    int wall_x, wall_begin, wall_end, post_x, post_y;
    assert(AmrMapWorldToCell(2.45f, 0.0f, &wall_x, &wall_begin));
    assert(AmrMapWorldToCell(2.45f, 1.54f, &wall_x, &wall_end));
    assert(AmrMapWorldToCell(3.08f, 0.56f, &post_x, &post_y));
    fill(wall_x, wall_begin - 5, wall_x, wall_end, 8);
    fill(post_x, post_y, post_x, post_y + 5, 8);

    /* Reproduce the recorded first route revision in a synthetic corridor. */
    const NavPose start = {2.839f, 0.366f, 1.654572f};
    const NavPoint goal = {1.40f, 2.10f};
    assert(AmrPlanRoute(&map, &start, goal, true, NULL, 0u, &path) == AMR_PLAN_GOAL);
    assert(AmrPlanPathClear(&map, &start, &path, 0u));
    assert(path.points[0].y_m > start.y_m + 0.20f);
    assert(path.points[path.count - 1u].x_m == goal.x_m && path.points[path.count - 1u].y_m == goal.y_m);
    NavTracker tracker = {0};
    float left, right;
    assert(NavTrackStep(&tracker, &path, &start, 0.171f, 0.010f, &left, &right) == NAV_TRACK_RUNNING);
    assert(left > 0.0f && right > 0.0f);
}

int main(void)
{
    test_live_clearance_replans_around_an_extending_wall();
    test_corridor_retraces_are_shortened();
    test_wall_and_return();
    test_frontier_and_rejection();
    test_exact_endpoint();
    test_direct_goal_requires_observed_clear_route();
    test_replan_around_blocked_step_to_nonzero_home();
    test_step_uses_first_boundary_and_skips_reached_waypoint();
    test_clear_centre_does_not_guarantee_clear_body();
    test_replan_keeps_only_the_observed_clear_prefix();
    test_corridor_replan_joins_forward_without_a_pivot();
    test_long_diagonal_is_not_unreachable();
    test_corridor_stays_centred_and_orthogonal();
    run_lidar_maze_round_trip(raycast, (NavPoint){0.0f, 0.070f}, (NavPoint){2.80f, 2.80f});
    test_teacher_maze_round_trips();
    puts("AMR planner tests passed");
    return 0;
}
