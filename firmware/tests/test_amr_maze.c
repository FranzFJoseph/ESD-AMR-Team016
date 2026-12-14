#include "amr_maze.h"
#include "amr_plan.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define PITCH 0.677f
#define HALF (PITCH / 2.0f)
#define EAST 0.0f
#define NORTH NAV_INITIAL_YAW_RAD

static AmrMap map;

static unsigned index_at(float x, float y)
{
    int col, row;
    assert(AmrMapWorldToCell(x, y, &col, &row));
    return (unsigned)(row * AMR_MAP_SIZE + col);
}

static AmrCell cell_at(float x, float y)
{
    const unsigned index = index_at(x, y);
    return AmrMapCell(&map, index % AMR_MAP_SIZE, index / AMR_MAP_SIZE);
}

static AmrScan vertical_slice(NavPose pose, float line, float low, float high)
{
    AmrScan scan = {0};
    const NavPoint lidar = NavLidarOrigin(&pose);
    for (unsigned i = 0; i < AMR_SCAN_BINS; ++i) {
        const float bearing = pose.yaw_rad + i * (6.28318530718f / AMR_SCAN_BINS);
        const float distance = (line - lidar.x_m) / cosf(bearing);
        const float y = lidar.y_m + distance * sinf(bearing);
        scan.distance_mm[i] = 7000u; /* A valid long return outside the hit integration range. */
        if (distance > 0.05f && distance < 2.0f && y >= low && y <= high)
            scan.distance_mm[i] = (uint16_t)lroundf(1000.0f * distance);
    }
    return scan;
}

static void test_partial_wall_survives_clear_scans(void)
{
    AmrMapReset(&map);
    AmrMazeWalls walls = {0};
    NavPose pose = {PITCH, PITCH, NORTH};
    /* Returns are offset one fine cell inward, with the upper half occluded. */
    const AmrScan partial = vertical_slice(pose, 3.0f * HALF - 0.07f, 0.53f, 0.79f);
    for (unsigned i = 0; i < 3u; ++i) {
        assert(AmrMapUpdate(&map, &partial, &pose, false, 0.0f, 0.0f, 0.0f));
        AmrMazeObserveWalls(&walls, &map);
        assert((walls.confirmed != 0u) == (i == 2u));
    }
    assert(cell_at(3.0f * HALF, 0.94f) == AMR_CELL_OCCUPIED);
    assert(cell_at(3.0f * HALF, 1.20f) != AMR_CELL_OCCUPIED);
    const uint64_t fixed = walls.confirmed;
    AmrScan beyond = {0};
    for (unsigned i = 0; i < AMR_SCAN_BINS; ++i) beyond.distance_mm[i] = 2000u;
    for (unsigned i = 0; i < 12u; ++i) {
        assert(AmrMapUpdate(&map, &beyond, &pose, false, 0.0f, 0.0f, 0.0f));
        AmrMazeObserveWalls(&walls, &map);
    }
    assert(walls.confirmed == fixed);
    assert(cell_at(3.0f * HALF, 0.94f) == AMR_CELL_OCCUPIED);
    assert(cell_at(3.0f * HALF - 0.07f, PITCH) != AMR_CELL_OCCUPIED);
    AmrMapReset(&map);
    assert(cell_at(3.0f * HALF, 0.94f) == AMR_CELL_UNKNOWN);
}

static void test_wall_support_rejects_corners_and_interior(void)
{
    AmrMapReset(&map);
    AmrMazeWalls walls = {0};
    NavPose pose = {0.68f, 0.70f, NORTH};
    const AmrScan corner = vertical_slice(pose, 3.0f * HALF, 0.95f, 1.08f);
    const AmrScan interior = vertical_slice(pose, 1.25f, 0.53f, 0.79f);
    for (unsigned i = 0; i < 4u; ++i) {
        assert(AmrMapUpdate(&map, &corner, &pose, false, 0.0f, 0.0f, 0.0f));
        AmrMazeObserveWalls(&walls, &map);
        assert(walls.confirmed == 0u);
    }
    for (unsigned i = 0; i < 4u; ++i) {
        assert(AmrMapUpdate(&map, &interior, &pose, false, 0.0f, 0.0f, 0.0f));
        AmrMazeObserveWalls(&walls, &map);
        assert(walls.confirmed == 0u);
    }
}

static void remember_walls(AmrMazeWalls *walls, const bool east[5][4], const bool north[4][5])
{
    memset(map.hit_mask, 0, sizeof map.hit_mask);
    for (unsigned y = 0; y < 5u; ++y) {
        for (unsigned x = 0; x < 5u; ++x) {
            for (int offset = -2; offset <= 2; ++offset) {
                const float shift = offset * AMR_CELL_M;
                if (x < 4u && !east[y][x]) {
                    const unsigned index = index_at((x + 0.5f) * PITCH, y * PITCH + shift);
                    map.hit_mask[index / 8u] |= (uint8_t)(1u << (index % 8u));
                }
                if (y < 4u && !north[y][x]) {
                    const unsigned index = index_at(x * PITCH + shift, (y + 0.5f) * PITCH);
                    map.hit_mask[index / 8u] |= (uint8_t)(1u << (index % 8u));
                }
            }
        }
    }
    for (unsigned sweep = 0; sweep < 3u; ++sweep) AmrMazeObserveWalls(walls, &map);
}

static void move_to_next(AmrMazeSearch *search, AmrMazeWalls *walls, NavPose *pose,
                         bool returning, uint8_t expected)
{
    NavPath path;
    assert(AmrMazeSelect(search, walls, pose, returning));
    assert(search->next == expected);
    assert(AmrMazePlanStep(search, walls, &map, pose, &path));
    assert(path.count == 1u);
    const NavPoint end = path.points[0];
    pose->yaw_rad = atan2f(end.y_m - pose->y_m, end.x_m - pose->x_m);
    pose->x_m = end.x_m;
    pose->y_m = end.y_m;
    AmrMazeArrive(search, walls);
}

static void test_dead_end_loop_and_return(void)
{
    AmrMapReset(&map);
    AmrMazeWalls walls = {0};
    /* Cells 0, 1, 6, and 5 form a loop. Cell 2 is a dead end.
     * Run once to a reachable exit, then to an isolated exit to exhaust the loop. */
    const bool east[5][4] = {{true, true}, {true, true}};
    const bool north[4][5] = {{true, true}, {false, false, true}};
    remember_walls(&walls, east, north);
    AmrMazeSearch search;
    NavPose pose = {0.0f, 0.0f, NORTH};
    assert(!AmrMazeStart(&search, (NavPoint){0}, (NavPoint){0.1f, 0.2f}));
    assert(AmrMazeStart(&search, (NavPoint){0}, (NavPoint){2 * PITCH, 2 * PITCH}));
    const uint8_t outbound[] = {5, 6, 7, 12};
    for (unsigned i = 0; i < sizeof outbound; ++i) move_to_next(&search, &walls, &pose, false, outbound[i]);
    assert(AmrMazeAtGoal(&search, false));
    const uint8_t reverse[] = {7, 6, 5, 0};
    for (unsigned i = 0; i < sizeof reverse; ++i) move_to_next(&search, &walls, &pose, true, reverse[i]);
    assert(AmrMazeAtGoal(&search, true));

    assert(AmrMazeStart(&search, (NavPoint){0}, (NavPoint){4 * PITCH, 0.0f}));
    pose.yaw_rad = EAST;
    const uint8_t exhausted[] = {1, 2, 1, 6, 7, 12, 7, 6, 5, 6, 1, 0};
    for (unsigned i = 0; i < sizeof exhausted; ++i) move_to_next(&search, &walls, &pose, false, exhausted[i]);
    assert(!AmrMazeAtGoal(&search, false));
    assert(!AmrMazeSelect(&search, &walls, &pose, false));
}

static void test_full_depth_spiral(void)
{
    static const uint8_t cells[] = {0, 1, 2, 3, 4, 9, 14, 19, 24, 23, 22, 21, 20,
                                    15, 10, 5, 6, 7, 8, 13, 18, 17, 16, 11, 12};
    AmrMapReset(&map);
    AmrMazeWalls walls = {0};
    bool east[5][4] = {0}, north[4][5] = {0};
    for (unsigned i = 1; i < sizeof cells; ++i) {
        const unsigned lo = cells[i - 1u] < cells[i] ? cells[i - 1u] : cells[i];
        if (cells[i - 1u] / 5u == cells[i] / 5u) east[lo / 5u][lo % 5u] = true;
        else north[lo / 5u][lo % 5u] = true;
    }
    remember_walls(&walls, east, north);
    AmrMazeSearch search;
    NavPose pose = {0.0f, 0.0f, EAST};
    assert(AmrMazeStart(&search, (NavPoint){0}, (NavPoint){2 * PITCH, 2 * PITCH}));
    for (unsigned i = 1u; i < sizeof cells; ++i) move_to_next(&search, &walls, &pose, false, cells[i]);
    assert(AmrMazeAtGoal(&search, false) && search.depth == 25u);
    for (unsigned i = sizeof cells - 1u; i > 0u; --i) move_to_next(&search, &walls, &pose, true, cells[i - 1u]);
    assert(AmrMazeAtGoal(&search, true));
}

static void test_brake_retry_and_retreat(void)
{
    AmrMapReset(&map);
    AmrMazeWalls walls = {0};
    AmrMazeSearch search;
    NavPose pose = {0.0f, 0.0f, EAST};
    NavPath path;
    assert(AmrMazeStart(&search, (NavPoint){0}, (NavPoint){2 * PITCH, 0.0f}));
    assert(AmrMazeSelect(&search, &walls, &pose, false) && search.next == 1u);
    assert(AmrMazePlanStep(&search, &walls, &map, &pose, &path));
    pose.x_m = 0.14f;
    /* A late return closes this corridor before the axle gets to the border. */
    for (int i = -5; i <= 5; ++i) map.evidence[index_at(HALF, i * AMR_CELL_M)] = 12;
    assert(!AmrPlanActiveSegmentClear(&map, &pose, &path, 0u));
    AmrMazeBeginRescan(&search);
    assert(!AmrMazePlanStep(&search, &walls, &map, &pose, &path));
    assert(AmrMazeRescan(&search, &walls, &map, &pose, false) == AMR_MAZE_WAIT);
    AmrMapReset(&map);
    for (unsigned i = 0; i < 2u; ++i) {
        assert(AmrMazePlanStep(&search, &walls, &map, &pose, &path));
        assert(AmrMazeRescan(&search, &walls, &map, &pose, true) == (i ? AMR_MAZE_RETRY : AMR_MAZE_WAIT));
        assert(search.next == 1u);
    }
    const AmrScan wall = vertical_slice(pose, HALF, -HALF, HALF);
    AmrMazeBeginRescan(&search);
    for (unsigned i = 0; i < 3u; ++i) {
        assert(AmrMapUpdate(&map, &wall, &pose, false, 0.0f, 0.0f, 0.0f));
        AmrMazeObserveWalls(&walls, &map);
        assert(!AmrMazePlanStep(&search, &walls, &map, &pose, &path));
        assert(AmrMazeRescan(&search, &walls, &map, &pose, false) == (i == 2u ? AMR_MAZE_ABANDON : AMR_MAZE_WAIT));
    }
    AmrMazeAbandon(&search, &pose);
    assert(search.step == AMR_MAZE_RECENTER && walls.confirmed != 0u);
    assert(AmrMazePlanStep(&search, &walls, &map, &pose, &path));
    assert(path.points[path.count - 1u].x_m == 0.0f);
    AmrMazeArrive(&search, &walls);
    assert(AmrMazeSelect(&search, &walls, &(NavPose){0.0f, 0.0f, EAST}, false));
    assert(search.next == 5u);
}

static void test_imu_interrupted_straight_keeps_its_branch(void)
{
    AmrMapReset(&map);
    memset(map.evidence, -8, sizeof map.evidence);
    AmrMazeWalls walls = {0};
    AmrMazeSearch search;
    AmrMazeStraight straight;
    NavPath path;
    const NavPose start = {PITCH, 4 * PITCH, EAST};
    assert(AmrMazeStart(&search, (NavPoint){start.x_m, start.y_m}, (NavPoint){4 * PITCH, 4 * PITCH}));
    assert(AmrMazeSelect(&search, &walls, &start, false));
    assert(AmrMazePlanStep(&search, &walls, &map, &start, &path));
    AmrMazeExtendStraight(&straight, &search, &walls, &map, &start, false, &path);
    assert(path.count == 3u);
    assert(AmrMazeCommitStraight(&straight, &search, &walls, 1u));
    assert(search.depth == 2u && search.stack[1] == 22u && search.next == 23u);

    /* EXP-022 lost IMU here while still heading for cell 23. */
    const NavPose stopped = {1.620f, 2.695f, -0.044f};
    AmrMazeBeginRescan(&search);
    const unsigned overlap = index_at(stopped.x_m, stopped.y_m);
    map.evidence[overlap] = 12;
    for (unsigned i = 0; i < 12u; ++i) {
        const bool clear = AmrMazePlanStep(&search, &walls, &map, &stopped, &path);
        assert(!clear && AmrMazeRescan(&search, &walls, &map, &stopped, clear) == AMR_MAZE_WAIT);
    }
    assert(AmrMazeSelect(&search, &walls, &stopped, false));
    assert(search.step == AMR_MAZE_ADVANCE && search.next == 23u && search.depth == 2u);
    assert(search.visited == ((UINT32_C(1) << 21) | (UINT32_C(1) << 22)));

    map.evidence[overlap] = -8;
    for (unsigned i = 0; i < 2u; ++i) {
        const bool clear = AmrMazePlanStep(&search, &walls, &map, &stopped, &path);
        assert(clear && AmrMazeRescan(&search, &walls, &map, &stopped, clear) ==
                        (i ? AMR_MAZE_RETRY : AMR_MAZE_WAIT));
    }
    assert(path.count == 1u && fabsf(path.points[0].x_m - 3 * PITCH) < 1e-5f);
    AmrMazeExtendStraight(&straight, &search, &walls, &map, &stopped, false, &path);
    assert(path.count == 2u && straight.cells[0] == 23u && straight.cells[1] == 24u);
    NavTracker tracker = {0};
    float left, right;
    assert(NavTrackStep(&tracker, &path, &stopped, 0.171f, 0.01f, &left, &right) == NAV_TRACK_RUNNING);
    assert(left > 0.0f && right > 0.0f);
}

static void test_observed_straight_batch_updates_only_reached_cells(void)
{
    AmrMapReset(&map);
    memset(map.evidence, -8, sizeof map.evidence);
    AmrMazeWalls walls = {0};
    AmrMazeSearch search;
    AmrMazeStraight straight;
    const NavPose origin = {0.0f, 0.0f, EAST};
    NavPath path;
    assert(AmrMazeStart(&search, (NavPoint){0}, (NavPoint){4 * PITCH, 0.0f}));
    assert(AmrMazeSelect(&search, &walls, &origin, false));
    assert(AmrMazePlanStep(&search, &walls, &map, &origin, &path));
    AmrMazeExtendStraight(&straight, &search, &walls, &map, &origin, false, &path);
    assert(path.count == 3u && straight.count == 3u);
    assert(fabsf(path.points[2].x_m - 3 * PITCH) < 1e-5f);
    assert(search.depth == 1u && search.visited == 1u && walls.crossed == 0u);

    NavTracker long_tracker = {0}, single_tracker = {0};
    const NavPose near_first = {PITCH - 0.06f, 0.0f, EAST};
    const NavPath single = {.count = 1u, .points = {path.points[0]}};
    float chain_l, chain_r, single_l, single_r;
    assert(NavTrackStep(&long_tracker, &path, &near_first, 0.171f, 0.01f, &chain_l, &chain_r) == NAV_TRACK_RUNNING);
    assert(NavTrackStep(&single_tracker, &single, &near_first, 0.171f, 0.01f, &single_l, &single_r) == NAV_TRACK_RUNNING);
    assert(chain_l > single_l && chain_r > single_r);

    assert(AmrMazeCommitStraight(&straight, &search, &walls, 1u));
    assert(search.depth == 2u && search.next == 2u && search.visited == 0x03u);
    assert(!AmrMazeCommitStraight(&straight, &search, &walls, 1u));
    /* A cancellation after waypoint 1 must leave the next edge unvisited. */
    assert(search.visited == 0x03u && walls.crossed == (UINT64_C(1) << 1));
    assert(AmrMazeCommitStraight(&straight, &search, &walls, 3u));
    assert(search.depth == 3u && search.next == 3u);
    AmrMazeArrive(&search, &walls);
    assert(search.depth == 4u && search.visited == 0x0fu);

    const NavPose returning = {3 * PITCH, 0.0f, EAST};
    assert(AmrMazeSelect(&search, &walls, &returning, true));
    assert(AmrMazePlanStep(&search, &walls, &map, &returning, &path));
    AmrMazeExtendStraight(&straight, &search, &walls, &map, &returning, true, &path);
    assert(path.count == 3u && path.points[2].x_m == 0.0f);
    assert(AmrMazeCommitStraight(&straight, &search, &walls, 3u));
    AmrMazeArrive(&search, &walls);
    assert(AmrMazeAtGoal(&search, true));
}

static void test_straight_batch_stops_at_unknown_wall_turn_or_goal(void)
{
    AmrMapReset(&map);
    memset(map.evidence, -8, sizeof map.evidence);
    AmrMazeWalls walls = {0};
    AmrMazeSearch search;
    AmrMazeStraight straight;
    const NavPose origin = {0.0f, 0.0f, EAST};
    NavPath path;
    const unsigned cell = index_at(1.05f, 0.0f);
    for (unsigned i = 0; i < 4; ++i) {
        const bool goal_turn = i == 2u;
        const NavPoint goal = goal_turn ? (NavPoint){PITCH, PITCH} : (NavPoint){2 * PITCH, 0.0f};
        map.evidence[cell] = i == 0u ? 0 : i == 1u ? 12 : -8;
        assert(AmrMazeStart(&search, (NavPoint){0}, goal));
        assert(AmrMazeSelect(&search, &walls, &origin, false));
        assert(AmrMazePlanStep(&search, &walls, &map, &origin, &path));
        AmrMazeExtendStraight(&straight, &search, &walls, &map, &origin, false, &path);
        assert(path.count == (i == 3u ? 2u : 1u));
    }
}

static void test_reserve_turn_room_before_arrival(void)
{
    AmrMapReset(&map);
    memset(map.evidence, -8, sizeof map.evidence);
    AmrMazeWalls walls = {0};
    AmrMazeSearch search;
    AmrMazeStraight straight;
    NavPath path;
    const NavPose origin = {0.0f, 0.0f, EAST};
    const NavPoint centre = {PITCH, 0.0f}, departure = {PITCH, PITCH};
    assert(AmrMazeStart(&search, (NavPoint){0}, departure));
    assert(AmrMazeSelect(&search, &walls, &origin, false) && search.next == 1u);
    assert(AmrMazePrepareRoute(&search, &walls, &map, &origin, false, &straight, &path) == NULL);
    assert(path.count == 1u && fabsf(path.points[0].x_m - centre.x_m) < 1e-5f && path.points[0].y_m == 0.0f);

    /* The axle can reach the centre, but the rear corner cannot pivot there. */
    map.evidence[index_at(0.84f, 0.0f)] = 12;
    assert(AmrMazePlanStep(&search, &walls, &map, &origin, &path));
    assert(!AmrPlanSpinClear(&map, centre, 0.0f));
    assert(AmrMazePrepareRoute(&search, &walls, &map, &origin, false, &straight, &path) == NULL);
    const NavPoint stop = path.points[0];
    assert(path.count == 1u && stop.x_m < centre.x_m - 0.05f);
    assert(stop.x_m > HALF && fabsf(stop.y_m) < HALF);
    assert(AmrPlanManeuverClear(&map, &origin, stop, 0.0f));
    const NavPose at = {stop.x_m, stop.y_m, atan2f(stop.y_m, stop.x_m)};
    assert(AmrPlanManeuverClear(&map, &at, departure, NAV_ENDPOINT_TOLERANCE_M));
    assert(search.depth == 1u && search.visited == 1u && walls.crossed == 0u);
    AmrMazeArrive(&search, &walls);
    assert(search.depth == 2u && search.stack[1] == 1u && search.visited == 3u);
    assert(AmrMazeSelect(&search, &walls, &at, false) && search.next == 6u);
    assert(AmrMazePrepareRoute(&search, &walls, &map, &at, false, &straight, &path) == NULL);
    assert(path.count == 1u && fabsf(path.points[0].x_m - departure.x_m) < 1e-5f &&
           fabsf(path.points[0].y_m - departure.y_m) < 1e-5f);
    NavTracker tracker = {0};
    float left, right;
    assert(NavTrackStep(&tracker, &path, &at, 0.171f, 0.01f, &left, &right) == NAV_TRACK_RUNNING);
    assert(left < 0.0f && right > 0.0f && AmrPlanSpinClear(&map, stop, 0.0f));

    /* The same speculative turn in an unobserved area keeps the existing approach. */
    memset(map.evidence, 0, sizeof map.evidence);
    map.evidence[index_at(0.84f, 0.0f)] = 12;
    assert(AmrMazeStart(&search, (NavPoint){0}, departure));
    assert(AmrMazeSelect(&search, &walls, &origin, false));
    assert(AmrMazePrepareRoute(&search, &walls, &map, &origin, false, &straight, &path) == NULL);
    assert(path.count == 1u && fabsf(path.points[0].x_m - centre.x_m) < 1e-5f && path.points[0].y_m == 0.0f);
}

static void test_new_scan_updates_only_the_unreached_final_stop(void)
{
    AmrMapReset(&map);
    memset(map.evidence, -8, sizeof map.evidence);
    AmrMazeWalls walls = {0};
    AmrMazeSearch search;
    AmrMazeStraight straight;
    NavPath path;
    const NavPose origin = {0.0f, 0.0f, EAST};
    const float terminal_x = 3.0f * PITCH;
    assert(AmrMazeStart(&search, (NavPoint){0}, (NavPoint){terminal_x, PITCH}));
    assert(AmrMazeSelect(&search, &walls, &origin, false));
    assert(AmrMazePrepareRoute(&search, &walls, &map, &origin, false, &straight, &path) == NULL);
    assert(path.count == 3u && straight.count == 3u);
    assert(AmrMazeCommitStraight(&straight, &search, &walls, 2u));
    const NavPose approaching = {terminal_x - 0.38f, 0.0f, EAST};
    assert(!AmrMazeRefreshStop(&search, &walls, &map, &approaching, false, &straight, &path));

    map.evidence[index_at(2.24f, 0.0f)] = 12;
    const NavPose too_late = {terminal_x - 0.05f, 0.0f, EAST};
    assert(!AmrMazeRefreshStop(&search, &walls, &map, &too_late, false, &straight, &path));
    assert(AmrMazeRefreshStop(&search, &walls, &map, &approaching, false, &straight, &path));
    assert(path.count == 3u && fabsf(path.points[0].x_m - PITCH) < 1e-5f &&
           fabsf(path.points[1].x_m - 2.0f * PITCH) < 1e-5f);
    assert(path.points[2].x_m < terminal_x && path.points[2].x_m > approaching.x_m);
    assert(!AmrMazeRefreshStop(&search, &walls, &map, &approaching, false, &straight, &path));
    assert(search.stack[2] == 2u && search.next == 3u && search.visited == 0x07u);
    assert(AmrPlanActiveSegmentClear(&map, &approaching, &path, 2u));
    AmrMazeArrive(&search, &walls);
    assert(search.stack[3] == 3u && search.visited == 0x0fu);
}

static void test_plan_diagnostic_distinguishes_wall_memory_and_geometry(void)
{
    AmrMapReset(&map);
    memset(map.evidence, -8, sizeof map.evidence);
    /* EXP-029's two walls reconstructed from the recording. */
    for (float y = 1.82f; y < 2.55f; y += AMR_CELL_M) map.evidence[index_at(1.750f, y)] = 12;
    for (float x = 1.75f; x < 2.47f; x += AMR_CELL_M) map.evidence[index_at(x, 2.520f)] = 12;
    const NavPose at = {2.050f, 2.028f, 3.0455995f};
    AmrMazeSearch search = {.active = true, .goal = 17u, .depth = 12u,
                            .stack = {5u, 10u, 15u, 16u, 11u, 6u, 7u, 8u, 9u, 14u, 19u, 18u}};
    for (unsigned i = 0; i < search.depth; ++i) search.visited |= UINT32_C(1) << search.stack[i];
    AmrMazeWalls walls = {.confirmed = UINT64_C(1) << 21u}; /* Western edge of (3,3). */
    AmrMazeStraight straight;
    NavPath path;
    assert(AmrMazeSelect(&search, &walls, &at, false));
    AmrMazeSelection selected = AmrMazeSelectedEdge(&search, &walls);
    assert(selected.current == 18 && selected.next == 23 && selected.wall_confirmed == 0);
    const char *reason = AmrMazePrepareRoute(&search, &walls, &map, &at, false, &straight, &path);
    assert(reason != NULL && strcmp(reason, "local_route_outside_branch") == 0);
    assert(path.count == 0u && AmrMazeRescan(&search, &walls, &map, &at, false) == AMR_MAZE_WAIT);

    walls.confirmed |= UINT64_C(1) << 52u; /* Northern edge becomes confirmed. */
    selected = AmrMazeSelectedEdge(&search, &walls);
    assert(selected.current == 18 && selected.next == 23 && selected.wall_confirmed == 1);
    reason = AmrMazePrepareRoute(&search, &walls, &map, &at, false, &straight, &path);
    assert(reason != NULL && strcmp(reason, "wall_confirmed") == 0);
    assert(AmrMazeRescan(&search, &walls, &map, &at, false) == AMR_MAZE_ABANDON);
    AmrMazeAbandon(&search, &at);
    selected = AmrMazeSelectedEdge(&search, &walls);
    assert(selected.current == 18 && selected.next == -1 && selected.wall_confirmed == -1);
    assert(AmrMazeSelect(&search, &walls, &at, false) && search.next == 13u);
    assert(AmrMazePrepareRoute(&search, &walls, &map, &at, false, &straight, &path) == NULL);
}

static void mark_observed_wall(float x, float y)
{
    const unsigned cell = index_at(x, y);
    map.evidence[cell] = 12;
    map.hit_mask[cell / 8u] |= (uint8_t)(1u << (cell % 8u));
}

static void test_exp030_reselects_after_offset_wall(float slope)
{
    NavPose at = {1.324f, 2.717f, -0.040143f};
    AmrMazeSearch search = {.active = true, .goal = 17u, .depth = 6u,
                            .stack = {5u, 10u, 15u, 16u, 21u, 22u}};
    for (unsigned i = 0; i < search.depth; ++i) search.visited |= UINT32_C(1) << search.stack[i];
    const uint32_t visited = search.visited;
    AmrMazeWalls walls = {0};
    AmrMazeStraight straight;
    NavPath path;
    AmrMapReset(&map);
    map.heading_anchored = true;
    /* Point samples from the observed south wall, including the part
     * discarded by the scanner's normal rear-body filter. */
    AmrScan scan = {0};
    const NavPoint sensor = NavLidarOrigin(&at);
    for (unsigned i = 0; i < AMR_SCAN_BINS; ++i) {
        const float bearing = at.yaw_rad + i * (6.28318530718f / AMR_SCAN_BINS);
        const float range = (2.515f + slope * (sensor.x_m - 1.35f) - sensor.y_m) /
                            (sinf(bearing) - slope * cosf(bearing));
        const float x = sensor.x_m + range * cosf(bearing);
        if (slope != 0.0f) scan.distance_mm[i] = 7000u;
        if (range > 0.05f && range < 2.0f && x >= 1.01f && x <= 1.965f)
            scan.distance_mm[i] = (uint16_t)lroundf(1000.0f * range);
    }
    assert(AmrMazeSelect(&search, &walls, &at, false) && search.next == 17u);
    for (unsigned i = 0; i < 3u; ++i) {
        assert(AmrMapUpdate(&map, &scan, &at, false, 0.0f, 0.0f, 0.0f));
        AmrMazeObserveWalls(&walls, &map);
        assert(!AmrMazeStepHasWall(&search, &walls));
        const char *reason = AmrMazePrepareRoute(&search, &walls, &map, &at, false, &straight, &path);
        assert(reason != NULL && strcmp(reason, "local_route_outside_branch") == 0);
        assert(AmrMazeRescan(&search, &walls, &map, &at, false) ==
               (i == 2u ? AMR_MAZE_SKIP_BLOCKED : AMR_MAZE_WAIT));
    }
    AmrMazeAbandon(&search, &at);
    assert(search.step == AMR_MAZE_NO_STEP && search.visited == visited && search.depth == 6u);
    assert(walls.crossed == 0u && search.blocked_edges != 0u);
    AmrMazeSearch dead_end = search;
    AmrMazeWalls east_closed = {.confirmed = UINT64_C(1) << 27u};
    assert(AmrMazeSelect(&dead_end, &east_closed, &at, false));
    assert(dead_end.step == AMR_MAZE_PARENT && dead_end.next == 21u);

    assert(AmrMazeSelect(&search, &walls, &at, false) && search.next == 23u);
    assert(AmrMazePrepareRoute(&search, &walls, &map, &at, false, &straight, &path) == NULL);
    assert(AmrPlanPathClear(&map, &at, &path, 0u));
    if (slope == 0.072f) {
        /* Here a wall end obstructs the eastern centre. The offset stop
         * must have a fully observed approach and room to pivot. */
        assert(path.count == 1u && path.points[0].y_m > 4.0f * PITCH);
        assert(AmrPlanClearPrefix(&map, &at, &path, 0u, true) == path.count);
        assert(AmrPlanSpinClear(&map, path.points[0], NAV_ENDPOINT_TOLERANCE_M));
    }
    NavTracker tracker = {0};
    float left, right;
    assert(NavTrackStep(&tracker, &path, &at, 0.171f, 0.01f, &left, &right) == NAV_TRACK_RUNNING);
    assert(left > 0.0f && right > 0.0f);
    AmrMazeArrive(&search, &walls);
    assert(AmrMazeSelect(&search, &walls, &at, true) && search.next == 22u);
    assert(AmrMazeStart(&search, (NavPoint){2 * PITCH, 4 * PITCH}, (NavPoint){2 * PITCH, 3 * PITCH}));
    assert(search.blocked_edges == 0u && AmrMazeSelect(&search, &walls, &at, false) && search.next == 17u);
}

static void test_partial_stale_and_interrupted_blockage(void)
{
    AmrMapReset(&map);
    AmrMazeSearch search;
    AmrMazeWalls walls = {0};
    const NavPose at = {0.0f, 0.0f, EAST};
    assert(AmrMazeStart(&search, (NavPoint){0}, (NavPoint){PITCH, 0.0f}));
    assert(AmrMazeSelect(&search, &walls, &at, false));
    for (int i = -5; i <= 5; ++i) {
        if (i < -2 || i > 2) mark_observed_wall(0.49f, i * AMR_CELL_M);
    }
    for (int i = 0; i < 6; ++i)
        assert(AmrMazeRescan(&search, &walls, &map, &at, false) == AMR_MAZE_WAIT);
    assert(search.blocked_scans == 0u);
    for (int i = -2; i <= 2; ++i) mark_observed_wall(0.49f, i * AMR_CELL_M);
    assert(AmrMazeRescan(&search, &walls, &map, &at, false) == AMR_MAZE_WAIT);
    assert(search.blocked_scans == 1u);
    memset(map.hit_mask, 0, sizeof map.hit_mask);
    for (int i = 0; i < 6; ++i)
        assert(AmrMazeRescan(&search, &walls, &map, &at, false) == AMR_MAZE_WAIT);
    assert(search.blocked_scans == 0u && search.blocked_edges == 0u);
    for (int i = -5; i <= 5; ++i) mark_observed_wall(0.49f, i * AMR_CELL_M);
    assert(AmrMazeRescan(&search, &walls, &map, &at, false) == AMR_MAZE_WAIT);
    AmrMazeBeginRescan(&search);
    assert(AmrMazeRescan(&search, &walls, &map, &at, false) == AMR_MAZE_WAIT);
    assert(AmrMazeRescan(&search, &walls, &map, &at, false) == AMR_MAZE_WAIT);
    assert(AmrMazeRescan(&search, &walls, &map, &at, false) == AMR_MAZE_SKIP_BLOCKED);
}

int main(void)
{
    test_partial_wall_survives_clear_scans();
    puts("PASS partial wall completion and persistence");
    test_wall_support_rejects_corners_and_interior();
    puts("PASS reject corner and interior returns");
    test_dead_end_loop_and_return();
    puts("PASS depth-first dead-end backtracking, loop avoidance, and return");
    test_full_depth_spiral();
    puts("PASS 25-cell spiral round trip");
    test_brake_retry_and_retreat();
    puts("PASS live clearance, confirmed wall detection, and retreat to another branch");
    test_imu_interrupted_straight_keeps_its_branch();
    puts("PASS interrupted straight route resumes the same DFS branch");
    test_observed_straight_batch_updates_only_reached_cells();
    puts("PASS three-cell straight movement and DFS arrival accounting");
    test_straight_batch_stops_at_unknown_wall_turn_or_goal();
    puts("PASS straight movement stops extending at unknown space, a wall, a turn, or the goal");
    test_reserve_turn_room_before_arrival();
    puts("PASS observed corner gets an offset stop with usable ingress and egress");
    test_new_scan_updates_only_the_unreached_final_stop();
    puts("PASS late scan adjusts final stop without changing reached cells");
    test_plan_diagnostic_distinguishes_wall_memory_and_geometry();
    puts("PASS EXP-029 plan diagnostics distinguish missing wall memory from confirmed wall");
    test_exp030_reselects_after_offset_wall(0.0f);
    test_exp030_reselects_after_offset_wall(0.072f);
    test_exp030_reselects_after_offset_wall(0.10f);
    puts("PASS EXP-030 confirmed offset wall selects the next branch or backtracks");
    test_partial_stale_and_interrupted_blockage();
    puts("PASS partial, stale or interrupted obstacle evidence retains the current branch");
    return 0;
}
