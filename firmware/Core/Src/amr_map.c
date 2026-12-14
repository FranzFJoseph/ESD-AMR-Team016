#include "amr_map.h"
#include "amr_config.h"

#include <math.h>
#include <string.h>

#define TWO_PI 6.28318530718f
#define MIN_RANGE_MM AMR_LIDAR_MIN_MAP_MM
#define MAX_RANGE_MM 12000U
#define TRACE_LIMIT_MM 6000U
#define ICP_LIMIT_MM 3500U
#define ICP_MIN_PAIRS 12U
#define ICP_ITERATIONS 5U
#define ICP_PAIR_LIMIT_M 0.22f
#define ICP_NORMAL_GAP_M 0.26f
#define ICP_NORMAL_COS 0.9063078f
#define ICP_INLIER_M 0.045f
#define ICP_MAX_RMS_M 0.055f
#define ICP_MAX_TRANSLATION_M 0.12f
#define ICP_MAX_ROTATION_RAD 0.105f
#define ICP_RELIABLE_STEP_M 0.002f
#define ICP_MAX_TURN_STEP_M 0.012f
#define ICP_RELIABLE_TURN_RAD 0.035f
#define ICP_ANCHORED_MAX_SWEEP_TURN_RAD 0.045f
#define ICP_ANCHORED_MAX_SHIFT_M 0.035f
/* A pivot paints with odometry yaw. Slip of a few degrees stamps the same
 * wall into the next cell. Align that sweep, and drop it if it still misses. */
/* A one-degree discrepancy is 17 mm at 1 m (one quarter of a map cell).
 * Avoid committing sub-bin wall-fit jitter to all subsequent odometry. */
#define ICP_TURN_YAW_MIN_RAD 0.017453293f
#define ICP_TURN_YAW_MAX_RAD 0.16f
#define ICP_TURN_REJECT_RMS_M 0.04f
#define BIN_COS 0.99904822158f
#define BIN_SIN 0.04361938737f
#define EVIDENCE_MAX 12
#define EVIDENCE_MIN (-EVIDENCE_MAX)
#define EVIDENCE_HIT 4
#define EVIDENCE_FREE (-2)
#define EVIDENCE_NEAR_HIT_FREE (-1)
#define EVIDENCE_OCCUPIED 3

typedef struct {
    NavPoint point;
    NavPoint normal;
    uint8_t bin;
} LocalPoint;

typedef struct {
    float xx, xy, xt, yy, yt, tt;
    float x, y, t;
    float squared_error;
    unsigned pairs;
} IcpSystem;

static bool rear_body_return(unsigned bin, uint16_t range_mm);

static float squared_norm(NavPoint v)
{
    return v.x_m * v.x_m + v.y_m * v.y_m;
}

static NavPoint difference(NavPoint a, NavPoint b)
{
    return (NavPoint){a.x_m - b.x_m, a.y_m - b.y_m};
}

static void next_direction(NavPoint *direction)
{
    const NavPoint d = *direction;
    *direction = (NavPoint){BIN_COS * d.x_m - BIN_SIN * d.y_m,
                           BIN_SIN * d.x_m + BIN_COS * d.y_m};
}

void AmrMapReset(AmrMap *map)
{
    memset(map, 0, sizeof *map);
}

static bool inside(int x, int y)
{
    return x >= 0 && x < AMR_MAP_SIZE && y >= 0 && y < AMR_MAP_SIZE;
}

static int grid_coordinate(float position_m)
{
    return (int)floorf((position_m - AMR_MAP_ORIGIN_M) / AMR_CELL_M);
}

bool AmrMapWorldToCell(float x_m, float y_m, int *x, int *y)
{
    if (!isfinite(x_m) || !isfinite(y_m) ||
        x_m < AMR_MAP_ORIGIN_M || x_m >= AMR_MAP_LIMIT_M ||
        y_m < AMR_MAP_ORIGIN_M || y_m >= AMR_MAP_LIMIT_M) {
        return false;
    }
    *x = grid_coordinate(x_m);
    *y = grid_coordinate(y_m);
    return inside(*x, *y);
}

NavPoint AmrMapCellCenter(int x, int y)
{
    return (NavPoint){AMR_MAP_ORIGIN_M + ((float)x + 0.5f) * AMR_CELL_M,
                      AMR_MAP_ORIGIN_M + ((float)y + 0.5f) * AMR_CELL_M};
}

AmrCell AmrMapCell(const AmrMap *map, int x, int y)
{
    if (!inside(x, y)) {
        return AMR_CELL_OCCUPIED;
    }
    const unsigned index = (unsigned)(y * AMR_MAP_SIZE + x);
    const int evidence = map->evidence[index];
    if (evidence >= EVIDENCE_OCCUPIED ||
        (map->maze_wall_mask[index / 8u] & (1u << (index % 8u))) != 0u) {
        return AMR_CELL_OCCUPIED;
    }
    return evidence <= EVIDENCE_FREE ? AMR_CELL_FREE : AMR_CELL_UNKNOWN;
}

static float scan_time_offset(unsigned bin)
{
    const unsigned body_q6 = bin * (NAV_LIDAR_FULL_TURN_Q6 / AMR_SCAN_BINS);
    const unsigned raw_q6 = (PART2_LIDAR_FRONT_Q6 + NAV_LIDAR_FULL_TURN_Q6 - body_q6) %
                            NAV_LIDAR_FULL_TURN_Q6;
    return (float)raw_q6 / (float)NAV_LIDAR_FULL_TURN_Q6 - 0.5f;
}

/* One of each two adjacent bins, deskewed to the axle frame at scan midpoint. */
static unsigned select_points(const AmrScan *scan, LocalPoint *points, unsigned *valid_bins,
                              NavPoint travel, float yaw_travel)
{
    unsigned count = 0;
    *valid_bins = 0;
    NavPoint direction = {1.0f, 0.0f};
    uint16_t previous_distance = 0U;
    for (unsigned bin = 0; bin < AMR_SCAN_BINS; ++bin) {
        const uint16_t distance = scan->distance_mm[bin];
        const bool valid = distance >= MIN_RANGE_MM && distance <= MAX_RANGE_MM;
        *valid_bins += valid;
        if (valid && distance <= ICP_LIMIT_MM && !rear_body_return(bin, distance)) {
            const float range = 0.001f * distance;
            const float offset = scan_time_offset(bin);
            const float turn = yaw_travel * offset;
            const float c = cosf(turn), s = sinf(turn);
            const float forward = range * direction.x_m + 0.001f * AMR_LIDAR_FORWARD_MM;
            const float left = range * direction.y_m - 0.001f * AMR_LIDAR_RIGHT_MM;
            const LocalPoint point = {.point = {c * forward - s * left + travel.x_m * offset,
                                                s * forward + c * left + travel.y_m * offset},
                                      .bin = (uint8_t)bin};
            if ((bin & 1U) == 0U || previous_distance == 0U) {
                points[count++] = point;
            } else if (distance < previous_distance) {
                points[count - 1U] = point;
            }
            previous_distance = distance;
        } else {
            previous_distance = 0U;
        }
        next_direction(&direction);
    }
    return count;
}

static NavPoint rotate(NavPoint point, float cosine, float sine)
{
    return (NavPoint){cosine * point.x_m - sine * point.y_m,
                      sine * point.x_m + cosine * point.y_m};
}

static unsigned angular_gap(unsigned a, unsigned b)
{
    const unsigned gap = a > b ? a - b : b - a;
    return gap < AMR_SCAN_BINS / 2U ? gap : AMR_SCAN_BINS - gap;
}

/* Estimate a normal only where the adjacent returns lie on the same surface.
 * This avoids fitting an artificial line across a doorway or wall corner. */
static unsigned estimate_normals(LocalPoint *points, unsigned count)
{
    unsigned valid = 0;
    for (unsigned i = 0; i < count; ++i) {
        const LocalPoint *before = &points[i == 0 ? count - 1U : i - 1U];
        const LocalPoint *after = &points[i + 1U == count ? 0U : i + 1U];
        LocalPoint *centre = &points[i];
        const NavPoint centre_before = difference(centre->point, before->point);
        const NavPoint after_centre = difference(after->point, centre->point);
        const float max_gap2 = ICP_NORMAL_GAP_M * ICP_NORMAL_GAP_M;
        if (angular_gap(before->bin, centre->bin) > 4U ||
            angular_gap(after->bin, centre->bin) > 4U ||
            squared_norm(centre_before) > max_gap2 || squared_norm(after_centre) > max_gap2 ||
            centre_before.x_m * after_centre.x_m + centre_before.y_m * after_centre.y_m <= 0.0f) {
            continue;
        }
        const NavPoint line = difference(after->point, before->point);
        const float length = sqrtf(squared_norm(line));
        if (length >= 0.018f) {
            centre->normal = (NavPoint){-line.y_m / length, line.x_m / length};
            ++valid;
        }
    }
    return valid;
}

static IcpSystem correspondences(const AmrMap *map, const LocalPoint *points,
                                 unsigned count, const NavPose *candidate)
{
    IcpSystem system = {0};
    const float cosine = cosf(candidate->yaw_rad);
    const float sine = sinf(candidate->yaw_rad);
    for (unsigned i = 0; i < count; ++i) {
        if (points[i].normal.x_m == 0.0f && points[i].normal.y_m == 0.0f) {
            continue;
        }
        const NavPoint rotated = rotate(points[i].point, cosine, sine);
        const NavPoint normal = rotate(points[i].normal, cosine, sine);
        const NavPoint world = {candidate->x_m + rotated.x_m, candidate->y_m + rotated.y_m};
        float nearest_m2 = ICP_PAIR_LIMIT_M * ICP_PAIR_LIMIT_M;
        const AmrIcpPoint *match = NULL;
        for (unsigned j = 0; j < map->reference_count; ++j) {
            const AmrIcpPoint *reference = &map->reference[j];
            const float distance_m2 = squared_norm(difference(world, reference->point));
            const float dot = normal.x_m * reference->normal.x_m + normal.y_m * reference->normal.y_m;
            if (distance_m2 < nearest_m2 && fabsf(dot) >= ICP_NORMAL_COS) {
                nearest_m2 = distance_m2;
                match = reference;
            }
        }
        if (match == NULL) {
            continue;
        }

        const float nx = match->normal.x_m;
        const float ny = match->normal.y_m;
        const float nt = ny * rotated.x_m - nx * rotated.y_m;
        const NavPoint offset = difference(world, match->point);
        const float residual = nx * offset.x_m + ny * offset.y_m;
        const float abs_residual = fabsf(residual);
        /* Huber weights reduce the influence of missed corners and new surfaces. */
        const float weight = abs_residual <= ICP_INLIER_M ? 1.0f : ICP_INLIER_M / abs_residual;
        system.xx += weight * nx * nx;
        system.xy += weight * nx * ny;
        system.xt += weight * nx * nt;
        system.yy += weight * ny * ny;
        system.yt += weight * ny * nt;
        system.tt += weight * nt * nt;
        system.x -= weight * nx * residual;
        system.y -= weight * ny * residual;
        system.t -= weight * nt * residual;
        system.squared_error += residual * residual;
        ++system.pairs;
    }
    return system;
}

/* Damped LDLᵀ solve of the 3x3 system. Damping limits corrections along weakly
 * observed directions, such as translation down a straight corridor. */
static NavPose icp_increment(IcpSystem system, bool heading_anchored)
{
    const float d0 = system.xx + 1.0f;
    const float l10 = system.xy / d0;
    const float d1 = system.yy + 1.0f - l10 * system.xy;
    const float u0 = system.x;
    const float u1 = system.y - l10 * u0;
    if (heading_anchored) {
        const float y = u1 / d1;
        return (NavPose){u0 / d0 - l10 * y, y, 0.0f};
    }
    const float l20 = system.xt / d0;
    const float projected_yt = system.yt - l20 * system.xy;
    const float l21 = projected_yt / d1;
    const float d2 = system.tt + 0.4f - l20 * system.xt - l21 * projected_yt;
    const float u2 = system.t - l20 * u0 - l21 * u1;
    const float yaw = u2 / d2;
    const float y = u1 / d1 - l21 * yaw;
    return (NavPose){u0 / d0 - l10 * y - l20 * yaw, y, yaw};
}

static bool correction_in_bounds(NavPose initial, NavPose estimate, float max_yaw)
{
    const NavPoint shift = {estimate.x_m - initial.x_m, estimate.y_m - initial.y_m};
    return squared_norm(shift) <= ICP_MAX_TRANSLATION_M * ICP_MAX_TRANSLATION_M &&
           fabsf(estimate.yaw_rad - initial.yaw_rad) <= max_yaw;
}

static bool correction_agrees_with_odometry(NavPose previous, NavPose predicted, NavPose corrected)
{
    const NavPoint odometry_step = {predicted.x_m - previous.x_m, predicted.y_m - previous.y_m};
    const NavPoint matched_step = {corrected.x_m - previous.x_m, corrected.y_m - previous.y_m};
    if (squared_norm(odometry_step) >= ICP_RELIABLE_STEP_M * ICP_RELIABLE_STEP_M) {
        if (odometry_step.x_m * matched_step.x_m + odometry_step.y_m * matched_step.y_m < 0.0f) {
            return false;
        }
    } else if (squared_norm(matched_step) > ICP_MAX_TURN_STEP_M * ICP_MAX_TURN_STEP_M) {
        return false;
    }

    const float odometry_turn = remainderf(predicted.yaw_rad - previous.yaw_rad, TWO_PI);
    const float matched_turn = remainderf(corrected.yaw_rad - previous.yaw_rad, TWO_PI);
    return fabsf(odometry_turn) < ICP_RELIABLE_TURN_RAD || odometry_turn * matched_turn >= 0.0f;
}

/* solve_yaw is set for an anchored pivot. The scan is rotated onto the
 * walls already in the map before those returns are painted. */
static bool refine_pose(AmrMap *map, const LocalPoint *points,
                        unsigned count, unsigned valid_normals, NavPose *pose,
                        bool solve_yaw)
{
    map->icp_translation_m = 0.0f;
    map->icp_rotation_rad = 0.0f;
    map->icp_residual_m = 0.0f;
    if (valid_normals < ICP_MIN_PAIRS || map->reference_count < ICP_MIN_PAIRS) {
        return false;
    }
    const bool lock_heading = map->heading_anchored && !solve_yaw;
    const float max_yaw = solve_yaw && map->heading_anchored ? ICP_TURN_YAW_MAX_RAD
                                                             : ICP_MAX_ROTATION_RAD;
    const NavPose initial = *pose;
    NavPose estimate = initial;
    IcpSystem system = correspondences(map, points, count, &estimate);
    const unsigned initial_pairs = system.pairs;
    if (initial_pairs < ICP_MIN_PAIRS || 5U * initial_pairs < 2U * valid_normals) {
        return false;
    }
    const float initial_error = system.squared_error / (float)initial_pairs;
    float mean_error = initial_error;
    for (unsigned i = 0; i < ICP_ITERATIONS; ++i) {
        const NavPose delta = icp_increment(system, lock_heading);
        const NavPose next = {estimate.x_m + delta.x_m, estimate.y_m + delta.y_m,
                              estimate.yaw_rad + delta.yaw_rad};
        if (!correction_in_bounds(initial, next, max_yaw)) {
            if (solve_yaw && map->heading_anchored) {
                map->icp_residual_m = 1.0f;
            }
            return false;
        }
        const IcpSystem updated = correspondences(map, points, count, &next);
        if (updated.pairs < ICP_MIN_PAIRS || 5U * updated.pairs < 4U * initial_pairs) {
            break;
        }
        const float next_error = updated.squared_error / (float)updated.pairs;
        if (next_error > mean_error) {
            break;
        }
        system = updated;
        mean_error = next_error;
        estimate = next;
        if (delta.x_m * delta.x_m + delta.y_m * delta.y_m < 0.000001f &&
            fabsf(delta.yaw_rad) < 0.001f) {
            break;
        }
    }

    int x, y;
    map->icp_residual_m = sqrtf(mean_error);
    const float yaw_delta = estimate.yaw_rad - initial.yaw_rad;
    if (solve_yaw && map->heading_anchored) {
        /* The pivot correction is an angle only. Position stays on odometry. */
        estimate.x_m = initial.x_m;
        estimate.y_m = initial.y_m;
        if (fabsf(yaw_delta) < ICP_TURN_YAW_MIN_RAD) {
            map->icp_residual_m = sqrtf(initial_error);
            return false;
        }
        /* Re-score the actual yaw-only pose. A fit that was good only with
         * the discarded translation must not steer the following straight. */
        const IcpSystem pivot = correspondences(map, points, count, &estimate);
        if (pivot.pairs < ICP_MIN_PAIRS || 5u * pivot.pairs < 4u * initial_pairs ||
            pivot.squared_error >= 0.80f * initial_error * pivot.pairs ||
            pivot.squared_error > ICP_TURN_REJECT_RMS_M * ICP_TURN_REJECT_RMS_M * pivot.pairs) {
            map->icp_residual_m = sqrtf(initial_error);
            return false;
        }
        map->icp_residual_m = sqrtf(pivot.squared_error / (float)pivot.pairs);
    }
    const NavPoint sensor = NavLidarOrigin(&estimate);
    if (map->icp_residual_m > ICP_MAX_RMS_M ||
        !correction_agrees_with_odometry(map->reference_pose, initial, estimate) ||
        !AmrMapWorldToCell(estimate.x_m, estimate.y_m, &x, &y) ||
        !AmrMapWorldToCell(sensor.x_m, sensor.y_m, &x, &y)) {
        return false;
    }
    const NavPoint shift = {estimate.x_m - initial.x_m, estimate.y_m - initial.y_m};
    map->icp_translation_m = sqrtf(squared_norm(shift));
    if (map->heading_anchored && map->icp_translation_m > ICP_ANCHORED_MAX_SHIFT_M) {
        map->icp_translation_m = 0.0f;
        return false;
    }
    map->icp_rotation_rad = yaw_delta;
    estimate.yaw_rad = remainderf(estimate.yaw_rad, TWO_PI);
    *pose = estimate;
    ++map->icp_accepted;
    return true;
}

static void save_reference(AmrMap *map, const LocalPoint *points,
                           unsigned count, const NavPose *pose)
{
    map->reference_count = 0;
    map->reference_pose = *pose;
    if (count < ICP_MIN_PAIRS) {
        return;
    }
    const float cosine = cosf(pose->yaw_rad);
    const float sine = sinf(pose->yaw_rad);
    for (unsigned i = 0; i < count; ++i) {
        if (points[i].normal.x_m != 0.0f || points[i].normal.y_m != 0.0f) {
            const NavPoint normal = rotate(points[i].normal, cosine, sine);
            const NavPoint rotated = rotate(points[i].point, cosine, sine);
            map->reference[map->reference_count++] =
                (AmrIcpPoint){{pose->x_m + rotated.x_m, pose->y_m + rotated.y_m}, normal};
        }
    }
}

/* Body-frame bin 0 faces the nose. A short return around the tail is not mapped. */
static bool rear_body_return(unsigned bin, uint16_t range_mm)
{
    if (range_mm > AMR_MAP_REAR_IGNORE_MM) return false;
    const unsigned rear = AMR_SCAN_BINS / 2u;
    const unsigned half = AMR_MAP_REAR_HALF_DEG * AMR_SCAN_BINS / 360u;
    const unsigned delta = bin > rear ? bin - rear : rear - bin;
    return delta <= half || AMR_SCAN_BINS - delta <= half;
}

static void mark_cell(uint8_t *mask, int x, int y)
{
    const unsigned index = (unsigned)(y * AMR_MAP_SIZE + x);
    mask[index / 8U] |= (uint8_t)(1U << (index % 8U));
}

/* The robot cell is inside the grid. Once a Bresenham ray leaves the grid, all
 * remaining samples are outside. The terminal cell is occupied only for a hit. */
static void trace_ray(AmrMap *map, int x, int y, int end_x, int end_y, bool hit)
{
    const int dx = end_x >= x ? end_x - x : x - end_x;
    const int dy = end_y >= y ? y - end_y : end_y - y;
    const int step_x = x < end_x ? 1 : -1;
    const int step_y = y < end_y ? 1 : -1;
    int error = dx + dy;
    while (inside(x, y)) {
        if (x == end_x && y == end_y) {
            mark_cell(hit ? map->hit_mask : map->free_mask, x, y);
            break;
        }
        const int previous_x = x;
        const int previous_y = y;
        const int twice_error = 2 * error;
        if (twice_error >= dy) {
            error += dy;
            x += step_x;
        }
        if (twice_error <= dx) {
            error += dx;
            y += step_y;
        }
        /* A return in the next cell can belong to the same wall surface. */
        const bool just_before_hit = hit && x == end_x && y == end_y;
        mark_cell(just_before_hit ? map->near_hit_free_mask : map->free_mask,
                  previous_x, previous_y);
    }
}

static void integrate_scan(AmrMap *map, const AmrScan *scan, NavPose midpoint, float yaw_travel,
                           float x_travel, float y_travel, int x, int y)
{
    const float bin_rad = TWO_PI / (float)AMR_SCAN_BINS;
    memset(map->free_mask, 0, sizeof map->free_mask);
    memset(map->near_hit_free_mask, 0, sizeof map->near_hit_free_mask);
    memset(map->hit_mask, 0, sizeof map->hit_mask);
    for (unsigned i = 0; i < AMR_SCAN_BINS; ++i) {
        const uint16_t range = scan->distance_mm[i];
        if (range >= MIN_RANGE_MM && range <= MAX_RANGE_MM && !rear_body_return(i, range)) {
            const bool hit = range <= TRACE_LIMIT_MM;
            const float distance = 0.001f * (hit ? range : TRACE_LIMIT_MM);
            /* Bin i looks i * 2.5° left of the nose. The scanner reaches that
             * bearing when its raw angle is the front bearing minus this angle.
             * Use the heading at that moment so a straight wall stays straight. */
            const float shift = scan_time_offset(i);
            const NavPose at_beam = {midpoint.x_m + x_travel * shift, midpoint.y_m + y_travel * shift,
                                     midpoint.yaw_rad + yaw_travel * shift};
            const NavPoint sensor = NavLidarOrigin(&at_beam);
            const float beam = at_beam.yaw_rad + (float)i * bin_rad;
            const float hit_x = sensor.x_m + distance * cosf(beam);
            const float hit_y = sensor.y_m + distance * sinf(beam);
            const int end_x = grid_coordinate(hit_x);
            const int end_y = grid_coordinate(hit_y);
            int from_x = grid_coordinate(sensor.x_m);
            int from_y = grid_coordinate(sensor.y_m);
            if (!inside(from_x, from_y)) {
                from_x = x;
                from_y = y;
            }
            trace_ray(map, from_x, from_y, end_x, end_y, hit);
        }
    }
    /* Count each cell only once per scan: hit, clear traversal, then near-hit clearance. */
    for (unsigned block = 0; block < AMR_MAP_MASK_BYTES; ++block) {
        const uint8_t hit_mask = map->hit_mask[block];
        const uint8_t free_mask = map->free_mask[block];
        const uint8_t near_hit_free_mask = map->near_hit_free_mask[block];
        if ((hit_mask | free_mask | near_hit_free_mask) == 0U) {
            continue;
        }
        for (unsigned bit = 0; bit < 8U; ++bit) {
            const unsigned mask = 1U << bit;
            const unsigned index = block * 8U + bit;
            int evidence = map->evidence[index];
            if ((hit_mask & mask) != 0U) {
                evidence += EVIDENCE_HIT;
            } else if ((free_mask & mask) != 0U) {
                evidence += EVIDENCE_FREE;
            } else if ((near_hit_free_mask & mask) != 0U) {
                evidence += evidence >= EVIDENCE_OCCUPIED ? EVIDENCE_NEAR_HIT_FREE : EVIDENCE_FREE;
            }
            if (evidence > EVIDENCE_MAX) {
                evidence = EVIDENCE_MAX;
            } else if (evidence < EVIDENCE_MIN) {
                evidence = EVIDENCE_MIN;
            }
            map->evidence[index] = (int8_t)evidence;
        }
    }
}

bool AmrMapUpdate(AmrMap *map, const AmrScan *scan, NavPose *pose, bool moving,
                  float x_travel_m, float y_travel_m, float yaw_travel_rad)
{
    int x, y;
    if (!isfinite(pose->yaw_rad) || !AmrMapWorldToCell(pose->x_m, pose->y_m, &x, &y)) {
        return false;
    }
    const NavPoint predicted_sensor = NavLidarOrigin(pose);
    if (!AmrMapWorldToCell(predicted_sensor.x_m, predicted_sensor.y_m, &x, &y)) return false;
    LocalPoint points[AMR_ICP_POINTS];
    unsigned valid_bins;
    const NavPoint local_travel = rotate((NavPoint){x_travel_m, y_travel_m},
                                         cosf(pose->yaw_rad), -sinf(pose->yaw_rad));
    const unsigned count = select_points(scan, points, &valid_bins, local_travel, yaw_travel_rad);
    if (valid_bins < ICP_MIN_PAIRS) {
        return false;
    }
    const unsigned valid_normals = estimate_normals(points, count);
    const bool turning = fabsf(yaw_travel_rad) >= ICP_ANCHORED_MAX_SWEEP_TURN_RAD;
    if (moving && map->heading_anchored && turning) {
        /* Odometry yaw is left unchanged when the sweep already agrees.
         * A real angle slip is removed here; a sweep that still misses the
         * walls is not painted, or the same wall grows a cell thicker. */
        if (!refine_pose(map, points, count, valid_normals, pose, true) &&
            map->icp_residual_m > ICP_TURN_REJECT_RMS_M) {
            return false;
        }
    } else if (moving) {
        (void)refine_pose(map, points, count, valid_normals, pose, !map->heading_anchored);
    } else {
        map->icp_translation_m = 0.0f;
        map->icp_rotation_rad = 0.0f;
        map->icp_residual_m = 0.0f;
    }
    if (!AmrMapWorldToCell(pose->x_m, pose->y_m, &x, &y)) {
        return false;
    }
    const NavPoint sensor = NavLidarOrigin(pose);
    if (!AmrMapWorldToCell(sensor.x_m, sensor.y_m, &x, &y)) return false;
    integrate_scan(map, scan, *pose, yaw_travel_rad, x_travel_m, y_travel_m, x, y);
    /* On a pivot compare a short arc to one stable reference. Small errors
     * then accumulate against that reference instead of being forgotten
     * every sweep. Limit both the baseline and angle to retain overlap. */
    const bool short_arc = moving && turning && map->heading_anchored &&
        map->reference_count >= ICP_MIN_PAIRS && map->icp_rotation_rad == 0.0f &&
        fabsf(remainderf(pose->yaw_rad - map->reference_pose.yaw_rad, TWO_PI)) < 0.45f &&
        hypotf(pose->x_m - map->reference_pose.x_m, pose->y_m - map->reference_pose.y_m) < 0.025f;
    if (!short_arc) save_reference(map, points, count, pose);
    ++map->scans;
    return true;
}

bool AmrMapUpdateOdom(AmrMap *map, const AmrScan *scan, NavPose odom, NavTransform *transform,
                      bool moving, float dx, float dy, float turn)
{
    const float c = cosf(transform->yaw_rad), s = sinf(transform->yaw_rad);
    const NavPose predicted = NavMapPose(odom, *transform);
    NavPose matched = predicted;
    if (!AmrMapUpdate(map, scan, &matched, moving, c * dx - s * dy, s * dx + c * dy, turn))
        return false;
    if (map->heading_anchored && map->icp_rotation_rad == 0.0f) {
        transform->x_m += matched.x_m - predicted.x_m;
        transform->y_m += matched.y_m - predicted.y_m;
    } else {
        /* Anchor at the measured axle, not (0,0). A yaw change alone would
         * otherwise move a car 3 m from the origin by 157 mm for a 3 deg fix. */
        *transform = NavAlignPose(odom, matched);
    }
    return true;
}
