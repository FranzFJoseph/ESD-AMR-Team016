#include "amr_map.h"
#include "amr_config.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

#define TWO_PI 6.28318530718f

static AmrMap map;

static AmrCell cell_at(float x, float y)
{
    int col, row;
    assert(AmrMapWorldToCell(x, y, &col, &row));
    return AmrMapCell(&map, col, row);
}

static AmrScan room_sweep(NavPose pose, NavPoint travel, float turn)
{
    AmrScan scan = {0};
    for (unsigned i = 0; i < AMR_SCAN_BINS; ++i) {
        const float bearing = TWO_PI * (float)i / AMR_SCAN_BINS;
        const float raw = fmodf(PART2_LIDAR_FRONT_Q6 * (TWO_PI / NAV_LIDAR_FULL_TURN_Q6) +
                                 TWO_PI - bearing, TWO_PI);
        const float time = raw / TWO_PI - 0.5f;
        const NavPose at = {pose.x_m + travel.x_m * time, pose.y_m + travel.y_m * time,
                            pose.yaw_rad + turn * time};
        const NavPoint scanner = NavLidarOrigin(&at);
        const float angle = at.yaw_rad + bearing;
        const float x = cosf(angle);
        const float y = sinf(angle);
        const float to_side = ((x >= 0.0f ? 1.29f : -0.85f) - scanner.x_m) / x;
        const float to_end = ((y >= 0.0f ? 1.06f : -0.62f) - scanner.y_m) / y;
        scan.distance_mm[i] = (uint16_t)lroundf(1000.0f * fminf(to_side, to_end));
    }
    return scan;
}

static AmrScan room_scan(NavPose pose)
{
    return room_sweep(pose, (NavPoint){0}, 0.0f);
}

static void test_rear_tail_return_is_not_mapped(void)
{
    AmrMapReset(&map);
    NavPose pose = {0.0f, 0.0f, 0.0f};
    AmrScan scan = {0};
    for (unsigned i = 0; i < AMR_SCAN_BINS; ++i) scan.distance_mm[i] = 2000;
    const unsigned rear = AMR_SCAN_BINS / 2u;
    scan.distance_mm[rear] = 400;
    scan.distance_mm[0] = 800;
    assert(AmrMapUpdate(&map, &scan, &pose, false, 0.0f, 0.0f, 0.0f));
    /* 800 mm ahead lands at x=0.824. */
    assert(cell_at(0.824f, 0.0f) == AMR_CELL_OCCUPIED);
    assert(cell_at(-0.376f, 0.0f) != AMR_CELL_OCCUPIED);

    AmrMapReset(&map);
    scan.distance_mm[rear] = 900;
    assert(AmrMapUpdate(&map, &scan, &pose, false, 0.0f, 0.0f, 0.0f));
    /* 900 mm behind lands at x=-0.876. */
    assert(cell_at(-0.876f, 0.0f) == AMR_CELL_OCCUPIED);
}

static void test_facing_wall_is_not_pulled_onto_the_crossing_border(void)
{
    AmrMapReset(&map);
    NavPose pose = {0.0f, 0.0f, 0.0f};
    AmrScan scan = {0};
    for (unsigned i = 0; i < AMR_SCAN_BINS; ++i) scan.distance_mm[i] = 2000;
    /* 10 degrees: the return stays on the measured ray, about (1.80, 0.31) m. */
    scan.distance_mm[4] = 1800;
    assert(AmrMapUpdate(&map, &scan, &pose, false, 0.0f, 0.0f, 0.0f));
    assert(cell_at(1.80f, 0.31f) == AMR_CELL_OCCUPIED);
    assert(cell_at(1.80f, 0.35f) != AMR_CELL_OCCUPIED);
}

static void test_mapping(void)
{
    AmrMapReset(&map);
    NavPose pose = {0.011f, 0.015f, NAV_INITIAL_YAW_RAD};
    const AmrScan scan = room_scan(pose);
    assert(AmrMapUpdate(&map, &scan, &pose, false, 0.0f, 0.0f, 0.0f));
    assert(map.scans == 1);
    assert(map.icp_accepted == 0);
    assert(cell_at(pose.x_m, pose.y_m) == AMR_CELL_FREE);
    assert(cell_at(pose.x_m, 0.8f) == AMR_CELL_FREE);
    /* The wall at y=1.06 falls in the same 70 mm cell as y=1.05. */
    assert(cell_at(pose.x_m, 1.05f) == AMR_CELL_OCCUPIED);
    assert(cell_at(1.29f, pose.y_m) == AMR_CELL_OCCUPIED);
    assert(cell_at(pose.x_m, 1.20f) == AMR_CELL_UNKNOWN);
    assert(AmrMapCell(&map, -1, 0) == AMR_CELL_OCCUPIED);
}

static void test_icp(void)
{
    AmrMapReset(&map);
    NavPose pose = {0.011f, 0.015f, NAV_INITIAL_YAW_RAD};
    AmrScan scan = room_scan(pose);
    assert(AmrMapUpdate(&map, &scan, &pose, false, 0.0f, 0.0f, 0.0f));

    const NavPose actual = {0.044f, 0.062f, NAV_INITIAL_YAW_RAD + 0.025f};
    scan = room_scan(actual);
    pose = (NavPose){actual.x_m + 0.045f, actual.y_m - 0.032f, actual.yaw_rad + 0.047f};
    assert(AmrMapUpdate(&map, &scan, &pose, true, 0.0f, 0.0f, 0.0f));
    assert(map.scans == 2);
    assert(map.icp_accepted == 1);
    assert(map.icp_residual_m < 0.02f);
    assert(hypotf(pose.x_m - actual.x_m, pose.y_m - actual.y_m) < 0.012f);
    assert(fabsf(pose.yaw_rad - actual.yaw_rad) < 0.012f);
}

static void test_scan_rejection_and_boundary(void)
{
    AmrMapReset(&map);
    NavPose pose = {0.0f, 0.0f, 0.0f};
    AmrScan scan = {0};
    assert(!AmrMapUpdate(&map, &scan, &pose, false, 0.0f, 0.0f, 0.0f));
    assert(map.scans == 0);
    for (unsigned i = 0; i < AMR_SCAN_BINS; ++i) {
        scan.distance_mm[i] = 9000;
    }
    pose.x_m = AMR_MAP_LIMIT_M;
    assert(!AmrMapUpdate(&map, &scan, &pose, false, 0.0f, 0.0f, 0.0f));
    pose.x_m -= 0.02f;
    /* The axle is inside the map, but the scanner projects outside. */
    assert(!AmrMapUpdate(&map, &scan, &pose, false, 0.0f, 0.0f, 0.0f));
    pose.x_m -= 0.03f;
    assert(AmrMapUpdate(&map, &scan, &pose, false, 0.0f, 0.0f, 0.0f));
    assert(cell_at(pose.x_m, 0.0f) == AMR_CELL_FREE);
    for (unsigned i = 0; i < AMR_MAP_CELLS; ++i) {
        assert(map.evidence[i] <= 0);
    }
}

static void test_stationary_scan_preserves_pose(void)
{
    AmrMapReset(&map);
    const NavPose parked = {0.0f, 0.0f, NAV_INITIAL_YAW_RAD};
    NavPose estimate = parked;
    AmrScan scan = room_scan(parked);
    assert(AmrMapUpdate(&map, &scan, &estimate, false, 0.0f, 0.0f, 0.0f));
    /* Perturb observations without any encoder motion. */
    scan = room_scan((NavPose){0.018f, -0.011f, parked.yaw_rad + 0.02f});
    assert(AmrMapUpdate(&map, &scan, &estimate, false, 0.0f, 0.0f, 0.0f));
    assert(map.scans == 2 && map.icp_accepted == 0);
    assert(estimate.x_m == parked.x_m && estimate.y_m == parked.y_m &&
           estimate.yaw_rad == parked.yaw_rad);
}

static void test_icp_preserves_drive_direction(void)
{
    AmrMapReset(&map);
    const NavPose start = {0.0f, 0.0f, NAV_INITIAL_YAW_RAD};
    const float pi = 3.14159265359f;
    NavPose estimate = start;
    /* The scanner is projected with a wrong 180-degree offset. Its mirrored
     * scans would otherwise make ICP move the pose opposite the wheels. */
    AmrScan scan = room_scan((NavPose){0.0f, 0.0f, start.yaw_rad + pi});
    assert(AmrMapUpdate(&map, &scan, &estimate, false, 0.0f, 0.0f, 0.0f));
    scan = room_scan((NavPose){0.0f, 0.03f, start.yaw_rad + pi});
    estimate.y_m = 0.03f;
    assert(AmrMapUpdate(&map, &scan, &estimate, true, 0.0f, 0.0f, 0.0f));
    assert(map.icp_accepted == 0u && estimate.y_m == 0.03f);
}

static void test_icp_preserves_turn_direction(void)
{
    AmrMapReset(&map);
    NavPose estimate = {0.0f, 0.0f, NAV_INITIAL_YAW_RAD};
    AmrScan scan = room_scan(estimate);
    assert(AmrMapUpdate(&map, &scan, &estimate, false, 0.0f, 0.0f, 0.0f));
    scan = room_scan((NavPose){0.0f, 0.0f, NAV_INITIAL_YAW_RAD - 0.04f});
    estimate.yaw_rad += 0.04f;
    assert(AmrMapUpdate(&map, &scan, &estimate, true, 0.0f, 0.0f, 0.0f));
    assert(map.icp_accepted == 0u && estimate.yaw_rad > NAV_INITIAL_YAW_RAD);
}

static void test_anchored_scan_matching_and_turn_deskew(void)
{
    AmrMapReset(&map);
    map.heading_anchored = true;
    NavPose estimate = {0.011f, 0.015f, NAV_INITIAL_YAW_RAD};
    AmrScan scan = room_scan(estimate);
    assert(AmrMapUpdate(&map, &scan, &estimate, false, 0.0f, 0.0f, 0.0f));

    const NavPose actual = {0.052f, 0.066f, NAV_INITIAL_YAW_RAD};
    const NavPoint travel = {0.009f, 0.012f};
    scan = room_sweep(actual, travel, 0.025f);
    estimate = (NavPose){actual.x_m + 0.021f, actual.y_m - 0.012f, actual.yaw_rad + 0.013f};
    const float heading = estimate.yaw_rad;
    assert(AmrMapUpdate(&map, &scan, &estimate, true, travel.x_m, travel.y_m, 0.025f));
    assert(map.icp_accepted == 1u && map.icp_translation_m > 0.006f);
    assert(estimate.yaw_rad == heading && map.icp_rotation_rad == 0.0f);
    assert(hypotf(estimate.x_m - actual.x_m, estimate.y_m - actual.y_m) < 0.012f);

    /* Fresh occupancy during each pivot, with no position or heading correction. */
    for (unsigned i = 0; i < 9u; ++i) {
        estimate = (NavPose){actual.x_m, actual.y_m, actual.yaw_rad + 0.17f * (i + 1u)};
        scan = room_sweep(estimate, (NavPoint){0}, 0.17f);
        const NavPose predicted = estimate;
        assert(AmrMapUpdate(&map, &scan, &estimate, true, 0.0f, 0.0f, 0.17f));
        assert(map.icp_accepted == 1u && map.icp_rotation_rad == 0.0f);
        assert(estimate.x_m == predicted.x_m && estimate.y_m == predicted.y_m &&
               estimate.yaw_rad == predicted.yaw_rad);
    }
    assert(cell_at(1.29f, 0.0f) == AMR_CELL_OCCUPIED);
    assert(cell_at(1.05f, 0.0f) == AMR_CELL_FREE);
}

static void test_pivot_yaw_slip_is_pulled_onto_the_wall(void)
{
    AmrMapReset(&map);
    map.heading_anchored = true;
    NavPose estimate = {0.05f, 0.04f, NAV_INITIAL_YAW_RAD};
    AmrScan scan = room_scan(estimate);
    assert(AmrMapUpdate(&map, &scan, &estimate, false, 0.0f, 0.0f, 0.0f));

    const NavPose actual = {0.05f, 0.04f, NAV_INITIAL_YAW_RAD + 0.20f};
    scan = room_sweep(actual, (NavPoint){0}, 0.12f);
    estimate = (NavPose){actual.x_m, actual.y_m, actual.yaw_rad + 0.05f};
    assert(AmrMapUpdate(&map, &scan, &estimate, true, 0.0f, 0.0f, 0.12f));
    assert(map.icp_accepted == 1u);
    assert(fabsf(remainderf(estimate.yaw_rad - actual.yaw_rad, TWO_PI)) < 0.02f);
    assert(cell_at(1.29f, actual.y_m) == AMR_CELL_OCCUPIED);
}

int main(void)
{
    test_rear_tail_return_is_not_mapped();
    test_facing_wall_is_not_pulled_onto_the_crossing_border();
    test_mapping();
    test_icp();
    test_scan_rejection_and_boundary();
    test_stationary_scan_preserves_pose();
    test_icp_preserves_drive_direction();
    test_icp_preserves_turn_direction();
    test_anchored_scan_matching_and_turn_deskew();
    test_pivot_yaw_slip_is_pulled_onto_the_wall();
    puts("Mapping, ICP and boundary checks passed");
}
