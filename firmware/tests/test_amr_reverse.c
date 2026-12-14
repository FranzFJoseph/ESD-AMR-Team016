#include "amr_plan.h"
#include "amr_maze.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static AmrMap map;

static void occupy(float x, float y)
{
    int col, row;
    assert(AmrMapWorldToCell(x, y, &col, &row));
    map.evidence[row * AMR_MAP_SIZE + col] = 12;
}

static void test_front_overlap_and_rear_clearance(void)
{
    const NavPose pose = {2.637f, 2.398f, -1.43117f};
    const NavPath forward = {.count = 1u, .points = {{2.715f, 2.170f}}};
    const NavPath reverse = {.count = 1u, .points = {NavReverseEnd(&pose)}};
    const float distance = 0.001f * AMR_REVERSE_DISTANCE_MM;
    AmrMapReset(&map);
    assert(!AmrPlanReverseClear(&map, &pose, distance, true));
    occupy(pose.x_m, pose.y_m - 0.070f);
    assert(!AmrPlanPathClear(&map, &pose, &forward, 0u));
    assert(!AmrPlanPathClear(&map, &pose, &reverse, 0u));
    assert(AmrPlanReverseClear(&map, &pose, distance, true));
    assert(!AmrPlanReverseClear(&map, &pose, 0.015f, true));
    const NavPoint end = NavReverseEnd(&pose);
    assert(AmrPlanReverseClear(&map, &(NavPose){end.x_m, end.y_m, pose.yaw_rad}, 0.0f, false));
    occupy(pose.x_m, pose.y_m + 0.20f);
    assert(!AmrPlanReverseClear(&map, &pose, distance, true));
    assert(!AmrPlanReverseClear(&map, &pose, distance, false));

    AmrMapReset(&map);
    occupy(pose.x_m - 0.10f, pose.y_m);
    assert(!AmrPlanReverseClear(&map, &pose, distance, false));
    assert(!AmrPlanReverseClear(&map, &(NavPose){AMR_MAP_LIMIT_M - 0.04f, 0.0f, 0.0f},
                               distance, false));
}

static void observe_room(NavLidarGuard *guard, uint32_t time, bool cover_rear)
{
    for (unsigned deg = 0u; deg < 360u; deg += 2u) {
        const unsigned raw = deg * 64u;
        const unsigned body = NavLidarBodyAngleQ6(raw, PART2_LIDAR_FRONT_Q6);
        const bool rear = NavLidarAngleDeltaQ6(body, 180u * 64u) <= 35u * 64u;
        /* The harness produces a small echo just inside the vehicle. */
        const unsigned distance = deg == 4u ? 78u : 700u;
        (void)NavLidarObserve(guard, raw, distance, cover_rear || !rear ? 10u : 0u,
                              deg == 0u, time, PART2_LIDAR_FRONT_Q6);
    }
    (void)NavLidarObserve(guard, 0u, 700u, 10u, true, time, PART2_LIDAR_FRONT_Q6);
}

static void test_rear_coverage_ages_and_obstacles_stop_immediately(void)
{
    NavLidarGuard guard = {0};
    observe_room(&guard, 100u, false);
    assert(guard.status.ready && !NavReverseObserved(&guard.status, 100u));
    NavLidarResetSweep(&guard);
    observe_room(&guard, 200u, true);
    assert(NavReverseObserved(&guard.status, 200u));
    assert(NavReverseObserved(&guard.status, 400u));
    assert(!NavReverseObserved(&guard.status, 401u));

    /* A valid rear hit must revoke the previous sweep without waiting for sync. */
    const unsigned rear = (PART2_LIDAR_FRONT_Q6 + 180u * 64u) % NAV_LIDAR_FULL_TURN_Q6;
    (void)NavLidarObserve(&guard, rear, 210u, 10u, false, 220u, PART2_LIDAR_FRONT_Q6);
    assert(guard.status.reverse_obstacle.distance_mm == 210u);
    assert(!NavReverseObserved(&guard.status, 220u));
    NavLidarResetSweep(&guard);
    observe_room(&guard, 300u, true);
    (void)NavLidarObserve(&guard, rear, 32u, 10u, false, 310u, PART2_LIDAR_FRONT_Q6);
    assert(!NavReverseObserved(&guard.status, 310u));
    assert(guard.status.reverse_obstacle.distance_mm == 32u);
}

static void test_reverse_motion_is_bounded_and_never_pivots(void)
{
    const NavPose start = {0.0f, 0.0f, 0.0f};
    NavPose pose = start;
    float left, right;
    unsigned cycle;
    for (cycle = 0u; cycle < 300u; ++cycle) {
        const NavTrackStatus result = NavReverseStep(&start, &pose, &left, &right);
        if (result == NAV_TRACK_ARRIVED) break;
        assert(result == NAV_TRACK_RUNNING);
        assert(left < 0.0f && right < 0.0f && left == right);
        assert(fabsf(left) <= AMR_REVERSE_SPEED_MPS);
        assert(NavUpdatePose(&pose, left * 0.01f, right * 0.01f, 0.171f, 0.0f, true));
    }
    assert(cycle < 300u);
    assert(left == 0.0f && right == 0.0f);
    assert(pose.x_m < -0.086f && pose.x_m >= -0.091f);
    assert(NavReverseStep(&start, &(NavPose){0.0f, 0.014f, 0.0f}, &left, &right) == NAV_TRACK_INVALID);
    assert(NavReverseStep(&start, &(NavPose){0.0f, 0.0f, 0.10f}, &left, &right) == NAV_TRACK_INVALID);
    assert(NavReverseStep(&start, &(NavPose){0.014f, 0.0f, 0.0f}, &left, &right) == NAV_TRACK_INVALID);
    assert(NavReverseStep(&start, &(NavPose){-0.04f, 0.0f, 0.04f}, &left, &right) == NAV_TRACK_RUNNING);
    assert(left < 0.0f && right < left);
}

static void test_approach_history_rejects_short_missing_or_displaced_tracks(void)
{
    NavReverseHistory history = {0};
    const NavPose stopped = {0.0f, 0.0f, 0.0f};
    assert(!NavReverseHistoryCovers(&history, &stopped));
    for (int i = -8; i <= 0; ++i)
        NavReverseHistoryRecord(&history, &(NavPose){0.01f * i, 0.0f, 0.0f});
    assert(!NavReverseHistoryCovers(&history, &stopped));

    history.count = 0u;
    for (int i = -(int)NAV_REVERSE_HISTORY_SAMPLES - 5; i <= 0; ++i)
        NavReverseHistoryRecord(&history, &(NavPose){0.01f * i, 0.0f, 0.0f});
    assert(history.count == NAV_REVERSE_HISTORY_SAMPLES);
    assert(NavReverseHistoryCovers(&history, &stopped));
    assert(!NavReverseHistoryCovers(&history, &(NavPose){0.0f, 0.011f, 0.0f}));
    assert(!NavReverseHistoryCovers(&history, &(NavPose){0.0f, 0.0f, 0.10f}));
    NavReverseHistoryRecord(&history, &(NavPose){0.03f, 0.0f, 0.0f});
    assert(history.count == 1u);
    assert(!NavReverseHistoryCovers(&history, &(NavPose){0.03f, 0.0f, 0.0f}));

    history.count = 0u;
    for (int i = -10; i <= 0; ++i)
        NavReverseHistoryRecord(&history, &(NavPose){0.01f * i, 0.004f * i, 0.0f});
    assert(!NavReverseHistoryCovers(&history, &stopped));
}

static void test_completed_step_can_reverse_from_front_only_overlap(void)
{
    /* EXP-023's sampled approach, with synthetic obstacles around the recorded stop. */
    static const NavPoint points[] = {
        {2.196f, 2.076f}, {2.182f, 2.076f}, {2.170f, 2.073f}, {2.159f, 2.074f},
        {2.147f, 2.072f}, {2.135f, 2.072f}, {2.124f, 2.069f}, {2.112f, 2.069f},
        {2.101f, 2.066f}, {2.089f, 2.065f}, {2.079f, 2.063f}, {2.072f, 2.065f},
        {2.064f, 2.062f}, {2.058f, 2.062f}, {2.053f, 2.061f}, {2.048f, 2.062f},
    };
    const NavPose stopped = {2.048f, 2.062f, -2.79427f};
    NavReverseHistory history = {0};
    for (unsigned i = 0u; i < sizeof points / sizeof *points; ++i)
        NavReverseHistoryRecord(&history, &(NavPose){points[i].x_m, points[i].y_m, stopped.yaw_rad});
    assert(NavReverseHistoryCovers(&history, &stopped));

    AmrMazeSearch search;
    AmrMazeWalls walls = {0};
    NavPath path;
    assert(AmrMazeStart(&search, (NavPoint){2.708f, 2.031f}, (NavPoint){1.354f, 2.031f}));
    assert(AmrMazeSelect(&search, &walls, &stopped, false) && search.next == 18u);
    AmrMazeArrive(&search, &walls);
    assert(AmrMazeSelect(&search, &walls, &stopped, false) && search.next == 17u);

    const float distance = 0.001f * AMR_REVERSE_DISTANCE_MM;
    AmrMapReset(&map);
    for (int y = 22; y <= 30; ++y) occupy(1.89f, 0.07f * y);
    assert(!AmrMazePlanStep(&search, &walls, &map, &stopped, &path));
    assert(!AmrPlanReverseClear(&map, &stopped, distance, true));

    AmrMapReset(&map);
    for (int y = 22; y <= 30; ++y) occupy(1.96f, 0.07f * y);
    assert(!AmrMazePlanStep(&search, &walls, &map, &stopped, &path));
    assert(AmrPlanReverseClear(&map, &stopped, distance, true));
    const NavPoint end = NavReverseEnd(&stopped);
    const NavPose escaped = {end.x_m, end.y_m, stopped.yaw_rad};
    const NavPath at_escape = {.count = 1u, .points = {end}};
    assert(AmrPlanPathClear(&map, &escaped, &at_escape, 0u));
    assert(search.next == 17u && search.depth == 2u);

    for (int x = 27; x <= 36; ++x) occupy(0.07f * x, 2.24f);
    assert(!AmrPlanReverseClear(&map, &stopped, distance, true));
}

int main(void)
{
    test_front_overlap_and_rear_clearance();
    puts("PASS escape front overlap; reject rear, side, range and map boundary hazards");
    test_rear_coverage_ages_and_obstacles_stop_immediately();
    puts("PASS require fresh, observed rear clearance; obstacles invalidate it immediately");
    test_reverse_motion_is_bounded_and_never_pivots();
    puts("PASS straight 90 mm reverse and 55 mm/s cap, stop on heading or lateral deviation");
    test_approach_history_rejects_short_missing_or_displaced_tracks();
    puts("PASS reverse must be covered by the recent approach, including ring wrap");
    test_completed_step_can_reverse_from_front_only_overlap();
    puts("PASS after arrival, reverse for front overlap only with a clear swept corridor");
    return 0;
}
