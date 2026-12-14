#include "nav.h"
#include "amr_config.h"

#include <math.h>
#include <stddef.h>

#define PI_F 3.14159265359f
#define TWO_PI_F (2.0f * PI_F)
#define MAX_LINEAR_MPS 0.25f
#define MAX_WHEEL_MPS 0.35f
#define MAX_PIVOT_RATE_RAD_S 1.10f
#define PIVOT_ENTER_RAD 0.64f
#define PIVOT_EXIT_RAD 0.18f
#define HALF_TURN_TIE_RAD 0.14f
#define TRACK_LOOKAHEAD_M 0.18f
#define TRACK_MIN_STEER_DISTANCE_M 0.13f
#define BRAKING_GAIN_PER_S 2.4f
#define IMU_CORRECTION 0.20f
#define LIDAR_COVERAGE_SECTOR_Q6 (15u * 64u)
#define LIDAR_FULL_COVERAGE ((1u << 24u) - 1u)
#define LIDAR_MIN_MM 50u
#define LIDAR_MAX_MM 12000u
#define LIDAR_UNALIGNED_STOP_MM 404u
#define LIDAR_OBSERVATION_HALF_ANGLE_Q6 (15u * 64u)
#define LIDAR_OBSERVATION_BIN_Q6 (10u * 64u)
#define LIDAR_DIRECTION_BINS 3u
#define LIDAR_DIRECTION_MASK ((1u << LIDAR_DIRECTION_BINS) - 1u)
#define LIDAR_STALE_MS 300u
#define REVERSE_STALE_MS 200u
#define REVERSE_SCAN_BINS 5u
#define REVERSE_SCAN_MASK ((1u << REVERSE_SCAN_BINS) - 1u)
#define REVERSE_YAW_LIMIT_RAD 0.085f
#define REVERSE_CROSS_TRACK_M 0.012f
#define REVERSE_HISTORY_SPACING_M 0.005f
#define REVERSE_HISTORY_GAP_M 0.025f
#define REVERSE_HISTORY_END_TOLERANCE_M 0.010f

unsigned NavBodyClearanceRadiusMm(void)
{
    const float forward_extent = fmaxf(AMR_BODY_FORWARD_MM, AMR_BODY_REAR_MM);
    const float half_width = AMR_BODY_HALF_WIDTH_MM;
    return (unsigned)ceilf(sqrtf(forward_extent * forward_extent + half_width * half_width)) + AMR_BODY_MARGIN_MM;
}

NavPoint NavLidarOrigin(const NavPose *pose)
{
    const float f = 0.001f * AMR_LIDAR_FORWARD_MM;
    const float r = 0.001f * AMR_LIDAR_RIGHT_MM;
    const float c = cosf(pose->yaw_rad), s = sinf(pose->yaw_rad);
    return (NavPoint){pose->x_m + f * c + r * s, pose->y_m + f * s - r * c};
}

void NavLidarResetSweep(NavLidarGuard *guard)
{
    guard->coverage = 0u;
    guard->usable_returns = 0u;
    guard->tracking_sweep = false;
    guard->sweep = (NavLidarStatus){0};
    guard->status.ready = false;
}

static void record_closest(NavLidarHit *closest, NavLidarHit hit)
{
    if (hit.distance_mm != 0u &&
        (closest->distance_mm == 0u || hit.distance_mm < closest->distance_mm)) {
        *closest = hit;
    }
}

uint16_t NavLidarBodyAngleQ6(uint16_t raw_q6, uint16_t front_q6)
{
    return (uint16_t)((front_q6 + NAV_LIDAR_FULL_TURN_Q6 - raw_q6) % NAV_LIDAR_FULL_TURN_Q6);
}

uint16_t NavLidarCorrectRange(uint16_t reported_mm)
{
    if (reported_mm <= AMR_LIDAR_RANGE_BIAS_MM) return 0u;
    return (uint16_t)(reported_mm - AMR_LIDAR_RANGE_BIAS_MM);
}

uint16_t NavLidarAngleDeltaQ6(uint16_t angle_q6, uint16_t centre_q6)
{
    const unsigned delta = angle_q6 > centre_q6 ? (unsigned)angle_q6 - centre_q6
                                                : (unsigned)centre_q6 - angle_q6;
    const unsigned wrapped = delta > NAV_LIDAR_FULL_TURN_Q6 / 2u ? NAV_LIDAR_FULL_TURN_Q6 - delta : delta;
    return (uint16_t)wrapped;
}

void NavLidarStoreCentreSample(uint16_t *range_mm, uint16_t *delta_q6,
                               uint16_t sample_mm, uint16_t sample_delta_q6)
{
    if (*range_mm == 0u || sample_delta_q6 < *delta_q6 ||
        (sample_delta_q6 == *delta_q6 && sample_mm < *range_mm)) {
        *range_mm = sample_mm;
        *delta_q6 = sample_delta_q6;
    }
}

static void lidar_mark_hazard(NavLidarGuard *guard, NavLidarZone zone, NavLidarHit hit)
{
    record_closest(&guard->sweep.hazards[zone], hit);
    record_closest(&guard->status.hazards[zone], hit);
}

bool NavLidarObserve(NavLidarGuard *guard, uint16_t angle_q6, uint16_t distance_mm,
                     uint8_t quality, bool new_sweep, uint32_t tick_ms, int16_t front_q6)
{
    if (new_sweep) {
        if (guard->tracking_sweep) {
            if (guard->coverage == LIDAR_FULL_COVERAGE && guard->usable_returns >= 3u) {
                guard->sweep.scan_tick = tick_ms;
                guard->sweep.ready = true;
                guard->status = guard->sweep;
            } else {
                guard->status.ready = false;
            }
        }
        guard->tracking_sweep = true;
        guard->coverage = 0u;
        guard->usable_returns = 0u;
        guard->sweep = (NavLidarStatus){0};
    }
    guard->coverage |= 1u << (angle_q6 / LIDAR_COVERAGE_SECTOR_Q6);
    if (quality < AMR_LIDAR_MIN_QUALITY || distance_mm == 0u || distance_mm > LIDAR_MAX_MM) return false;
    const NavLidarHit hit = { .distance_mm = distance_mm, .angle_q6 = angle_q6 };
    record_closest(&guard->sweep.nearest, hit);
    record_closest(&guard->status.nearest, hit);

    const bool calibrated = front_q6 >= 0 && (unsigned)front_q6 < NAV_LIDAR_FULL_TURN_Q6;
    if (distance_mm <= (calibrated ? AMR_LIDAR_NEAR_STOP_MM : LIDAR_UNALIGNED_STOP_MM)) {
        lidar_mark_hazard(guard, LIDAR_NEAR, hit);
    }
    if (distance_mm < LIDAR_MIN_MM) {
        if (calibrated && NavLidarAngleDeltaQ6(NavLidarBodyAngleQ6(angle_q6, (uint16_t)front_q6),
                                               NAV_LIDAR_FULL_TURN_Q6 / 2u) <= 45u * 64u) {
            record_closest(&guard->sweep.reverse_obstacle, hit);
            record_closest(&guard->status.reverse_obstacle, hit);
        }
        return false;
    }
    if (guard->usable_returns < 3u) ++guard->usable_returns;
    if (!calibrated) return true;

    const unsigned body_angle = NavLidarBodyAngleQ6(angle_q6, (uint16_t)front_q6);
    const unsigned half_turn = NAV_LIDAR_FULL_TURN_Q6 / 2u;
    const unsigned from_front = body_angle <= half_turn ? body_angle : NAV_LIDAR_FULL_TURN_Q6 - body_angle;
    const bool behind = from_front > NAV_LIDAR_FULL_TURN_Q6 / 4u;
    const unsigned gap = behind ? half_turn - from_front : from_front;
    const NavLidarZone zone = behind ? LIDAR_REAR : LIDAR_FRONT;
    if (gap <= LIDAR_OBSERVATION_HALF_ANGLE_Q6) {
        const unsigned centre = behind ? half_turn : 0u;
        const unsigned offset = (body_angle + NAV_LIDAR_FULL_TURN_Q6 - centre + LIDAR_OBSERVATION_HALF_ANGLE_Q6) %
                                NAV_LIDAR_FULL_TURN_Q6;
        const unsigned bin = offset / LIDAR_OBSERVATION_BIN_Q6;
        const unsigned direction_start = behind ? LIDAR_DIRECTION_BINS : 0u;
        const unsigned bit = direction_start + (bin < LIDAR_DIRECTION_BINS ? bin : LIDAR_DIRECTION_BINS - 1u);
        guard->sweep.direction_coverage |= (uint8_t)(1u << bit);
    }
    const float turn_radius = (float)NavBodyClearanceRadiusMm();
    const float body_limit = turn_radius + fabsf((float)AMR_LIDAR_FORWARD_MM) + fabsf((float)AMR_LIDAR_RIGHT_MM);
    const float corridor_depth = AMR_LIDAR_CORRIDOR_LENGTH_MM;
    const float corridor_width = AMR_LIDAR_CORRIDOR_HALF_WIDTH_MM;
    const float range_squared = (float)distance_mm * distance_mm;
    const bool near = range_squared <= fmaxf(corridor_depth * corridor_depth + corridor_width * corridor_width,
                                             body_limit * body_limit);
    if (near || (behind && gap <= 35u * 64u)) {
        const float bearing = (float)body_angle * (TWO_PI_F / NAV_LIDAR_FULL_TURN_Q6);
        const float forward = distance_mm * cosf(bearing);
        const float left = distance_mm * sinf(bearing);
        if (near && fabsf(forward) <= corridor_depth && fabsf(left) <= corridor_width) {
            lidar_mark_hazard(guard, zone, hit);
        }
        const float axle_forward = forward + AMR_LIDAR_FORWARD_MM;
        const float axle_left = left - AMR_LIDAR_RIGHT_MM;
        if (near && axle_forward * axle_forward + axle_left * axle_left <= turn_radius * turn_radius) {
            lidar_mark_hazard(guard, LIDAR_NEAR, hit);
        }
        if (behind && axle_forward < 0.0f) {
            const float depth = AMR_BODY_REAR_MM + AMR_REVERSE_DISTANCE_MM + AMR_REVERSE_MARGIN_MM;
            const float width = AMR_BODY_HALF_WIDTH_MM + AMR_REVERSE_MARGIN_MM;
            const bool inside_body = axle_forward > -(AMR_BODY_REAR_MM - 20) &&
                                     fabsf(axle_left) < AMR_BODY_HALF_WIDTH_MM - 20;
            if (!inside_body && -axle_forward <= depth && fabsf(axle_left) <= width) {
                record_closest(&guard->sweep.reverse_obstacle, hit);
                record_closest(&guard->status.reverse_obstacle, hit);
            }
            if (-axle_forward > depth) {
                const float fraction = (depth + AMR_LIDAR_FORWARD_MM) / -forward;
                const float cross = fraction * left - AMR_LIDAR_RIGHT_MM;
                if (cross >= -width && cross < width) {
                    const unsigned lane = (unsigned)((cross + width) * REVERSE_SCAN_BINS / (2.0f * width));
                    if (lane < REVERSE_SCAN_BINS) guard->sweep.reverse_coverage |= (uint8_t)(1u << lane);
                }
            }
        }
    }
    return true;
}

bool NavLidarFresh(const NavLidarStatus *status, uint32_t tick_ms)
{
    return status->ready && tick_ms - status->scan_tick <= LIDAR_STALE_MS;
}

bool NavReverseObserved(const NavLidarStatus *status, uint32_t tick_ms)
{
    return status->ready && tick_ms - status->scan_tick <= REVERSE_STALE_MS &&
           status->reverse_coverage == REVERSE_SCAN_MASK && status->reverse_obstacle.distance_mm == 0u;
}

bool NavLidarDirectionObserved(const NavLidarStatus *status, NavMotion motion)
{
    if (motion != NAV_MOTION_FORWARD && motion != NAV_MOTION_REVERSE) return true;
    const unsigned shift = motion == NAV_MOTION_FORWARD ? 0u : LIDAR_DIRECTION_BINS;
    const unsigned mask = LIDAR_DIRECTION_MASK << shift;
    return (status->direction_coverage & mask) == mask;
}

NavLidarHit NavLidarHazard(const NavLidarStatus *status, NavMotion motion)
{
    NavLidarHit obstacle = status->hazards[LIDAR_NEAR];
    if (motion == NAV_MOTION_FORWARD || motion == NAV_MOTION_REVERSE) {
        record_closest(&obstacle, status->hazards[motion == NAV_MOTION_FORWARD ? LIDAR_FRONT : LIDAR_REAR]);
    }
    return obstacle;
}

NavMotion NavDriveMotion(float left_mps, float right_mps)
{
    const float forward = left_mps + right_mps;
    if (forward > 0.005f) return NAV_MOTION_FORWARD;
    if (forward < -0.005f) return NAV_MOTION_REVERSE;
    if (right_mps > left_mps) return NAV_MOTION_LEFT;
    if (left_mps > right_mps) return NAV_MOTION_RIGHT;
    return NAV_MOTION_IDLE;
}

static float clamp(float value, float low, float high)
{
    return fminf(high, fmaxf(low, value));
}

static float angle_wrap(float angle)
{
    float wrapped = fmodf(angle, TWO_PI_F);
    if (wrapped > PI_F) {
        wrapped -= TWO_PI_F;
    } else if (wrapped < -PI_F) {
        wrapped += TWO_PI_F;
    }
    return wrapped;
}

NavPose NavMapPose(NavPose odom, NavTransform transform)
{
    const float c = cosf(transform.yaw_rad), s = sinf(transform.yaw_rad);
    return (NavPose){transform.x_m + c * odom.x_m - s * odom.y_m,
                     transform.y_m + s * odom.x_m + c * odom.y_m,
                     remainderf(odom.yaw_rad + transform.yaw_rad, TWO_PI_F)};
}

NavTransform NavAlignPose(NavPose odom, NavPose target)
{
    const float turn = remainderf(target.yaw_rad - odom.yaw_rad, TWO_PI_F);
    const float c = cosf(turn), s = sinf(turn);
    return (NavTransform){target.x_m - c * odom.x_m + s * odom.y_m,
                          target.y_m - s * odom.x_m - c * odom.y_m, turn};
}

static bool valid_pose(const NavPose *pose)
{
    return pose != NULL && isfinite(pose->x_m) && isfinite(pose->y_m) &&
           isfinite(pose->yaw_rad);
}

static bool valid_elapsed(float dt_s)
{
    return isfinite(dt_s) && dt_s >= 0.001f && dt_s <= 0.050f;
}

bool NavUpdatePose(NavPose *pose, float left_delta_m, float right_delta_m,
                   float wheelbase_m, float imu_yaw_rad, bool imu_valid)
{
    if (!valid_pose(pose) || !isfinite(left_delta_m) || !isfinite(right_delta_m) ||
        !isfinite(wheelbase_m) || wheelbase_m <= 0.0f) {
        return false;
    }

    const float previous_yaw = angle_wrap(pose->yaw_rad);
    const float encoder_turn = (right_delta_m - left_delta_m) / wheelbase_m;
    if (!isfinite(encoder_turn)) {
        return false;
    }
    float yaw = angle_wrap(previous_yaw + angle_wrap(encoder_turn));
    if (imu_valid && isfinite(imu_yaw_rad)) {
        const float innovation = angle_wrap(angle_wrap(imu_yaw_rad) - yaw);
        yaw = angle_wrap(yaw + IMU_CORRECTION * innovation);
    }

    const float midpoint_yaw = previous_yaw + 0.5f * angle_wrap(yaw - previous_yaw);
    const float travel = 0.5f * left_delta_m + 0.5f * right_delta_m;
    const NavPose next = {
        pose->x_m + travel * cosf(midpoint_yaw),
        pose->y_m + travel * sinf(midpoint_yaw),
        yaw,
    };
    if (!valid_pose(&next)) {
        return false;
    }
    *pose = next;
    return true;
}

void NavResetTracker(NavTracker *tracker)
{
    *tracker = (NavTracker){0};
}

void NavResetPid(NavPid *pid)
{
    *pid = (NavPid){0};
}

static float pid_step(NavPid *pid, float error, float dt_s, bool angular,
                      float kp, float ki, float kd, float feedforward,
                      float lower, float upper)
{
    if (pid->initialized) {
        const float difference = error - pid->previous_error;
        const float derivative = (angular ? angle_wrap(difference) : difference) / dt_s;
        pid->derivative += (dt_s / (0.04f + dt_s)) * (derivative - pid->derivative);
    }
    pid->previous_error = error;
    pid->initialized = true;

    const float possible_integral = clamp(pid->integral + ki * error * dt_s, -0.45f, 0.45f);
    const float base = feedforward + kp * error + kd * pid->derivative;
    const float possible_output = base + possible_integral;
    if ((possible_output <= upper || error < 0.0f) &&
        (possible_output >= lower || error > 0.0f)) {
        pid->integral = possible_integral;
    }
    return clamp(base + pid->integral, lower, upper);
}

static bool braking_waypoint(const NavPath *path, uint16_t index, NavPoint previous)
{
    if (index + 1U == path->count) {
        return true;
    }
    const NavPoint current = path->points[index];
    const NavPoint next = path->points[index + 1U];
    const float ax = current.x_m - previous.x_m;
    const float ay = current.y_m - previous.y_m;
    const float bx = next.x_m - current.x_m;
    const float by = next.y_m - current.y_m;
    /* Brake before a substantial turn so the turn does not cut across the corridor. */
    return ax * bx + ay * by < 0.85f * hypotf(ax, ay) * hypotf(bx, by);
}

static uint16_t pot_limit(uint16_t millivolts, unsigned min_mv, unsigned max_mv,
                          unsigned low, unsigned high)
{
    if (millivolts > 3300u || millivolts <= min_mv) return (uint16_t)low;
    if (millivolts >= max_mv) return (uint16_t)high;
    const unsigned span = max_mv - min_mv;
    return (uint16_t)(low + ((high - low) * (millivolts - min_mv) + span / 2u) / span);
}

NavSpeedLimits NavSpeedFromPots(uint16_t ot1_mv, uint16_t ot2_mv)
{
    return (NavSpeedLimits){
        pot_limit(ot1_mv, AMR_OT1_LOW_MV, AMR_OT1_HIGH_MV, AMR_AUTO_MIN_MM_S, AMR_AUTO_MAX_MM_S),
        pot_limit(ot2_mv, 0u, 3300u, AMR_AUTO_MIN_DEG_S, AMR_AUTO_MAX_DEG_S)
    };
}

NavTrackStatus NavTrackStep(NavTracker *tracker, const NavPath *path,
                           const NavPose *pose, float wheelbase_m, float dt_s,
                           float *left_mps, float *right_mps)
{
    return NavTrackDrive(tracker, path, pose, wheelbase_m, dt_s, NULL, left_mps, right_mps);
}

NavTrackStatus NavTrackDrive(NavTracker *tracker, const NavPath *path,
                             const NavPose *pose, float wheelbase_m, float dt_s,
                             const NavSpeedLimits *limits, float *left_mps, float *right_mps)
{
    if (left_mps == NULL || right_mps == NULL) {
        return NAV_TRACK_INVALID;
    }
    *left_mps = 0.0f;
    *right_mps = 0.0f;
    if (limits && (limits->straight_mm_s < AMR_AUTO_MIN_MM_S ||
                   limits->straight_mm_s > AMR_AUTO_MAX_MM_S ||
                   limits->pivot_deg_s < AMR_AUTO_MIN_DEG_S ||
                   limits->pivot_deg_s > AMR_AUTO_MAX_DEG_S)) return NAV_TRACK_INVALID;
    if (tracker == NULL || path == NULL || path->count == 0U ||
        path->count > NAV_MAX_WAYPOINTS || tracker->waypoint_index > path->count ||
        !valid_pose(pose) || !valid_elapsed(dt_s) ||
        !isfinite(wheelbase_m) || wheelbase_m <= 0.0f) {
        return NAV_TRACK_INVALID;
    }
    if (!tracker->initialized) {
        tracker->route_start = (NavPoint){pose->x_m, pose->y_m};
        tracker->initialized = true;
    }

    while (tracker->waypoint_index < path->count) {
        const uint16_t index = tracker->waypoint_index;
        const NavPoint target = path->points[index];
        const NavPoint start = index == 0u ? tracker->route_start : path->points[index - 1u];
        const float sx = target.x_m - start.x_m, sy = target.y_m - start.y_m;
        const float dx = target.x_m - pose->x_m, dy = target.y_m - pose->y_m;
        const float length = hypotf(sx, sy), distance = hypotf(dx, dy);
        if (!isfinite(length) || !isfinite(distance)) return NAV_TRACK_INVALID;
        const bool has_segment = length > 0.001f;
        const float remaining = has_segment ? (dx * sx + dy * sy) / length : distance;
        const float tolerance = index + 1U == path->count ?
                                NAV_ENDPOINT_TOLERANCE_M : NAV_WAYPOINT_TOLERANCE_M;
        if (distance <= tolerance || (index + 1u < path->count && remaining <= 0.0f &&
                                      distance <= NAV_ENDPOINT_TOLERANCE_M)) {
            ++tracker->waypoint_index;
            tracker->turning = false;
            tracker->half_turn = false;
            continue;
        }

        float aim_x = dx, aim_y = dy;
        if (has_segment) {
            const float behind_target = clamp(remaining - TRACK_LOOKAHEAD_M, 0.0f, length) / length;
            aim_x -= behind_target * sx;
            aim_y -= behind_target * sy;
        }
        float yaw_error = angle_wrap(atan2f(aim_y, aim_x) - angle_wrap(pose->yaw_rad));
        tracker->turning = fabsf(yaw_error) > (tracker->turning ? PIVOT_EXIT_RAD : PIVOT_ENTER_RAD);
        float forward = 0.0f, turn;
        float wheel_cap = MAX_WHEEL_MPS;
        if (tracker->turning) {
            /* Hold the turn direction through the ±pi wrap. */
            if (fabsf(yaw_error) >= PI_F - HALF_TURN_TIE_RAD) tracker->half_turn = true;
            if (fabsf(yaw_error) < 0.5f * PI_F) tracker->half_turn = false;
            if (tracker->half_turn && yaw_error < 0.0f) yaw_error += TWO_PI_F;
            const float cap = limits ? limits->pivot_deg_s * (PI_F / 180.0f) : MAX_PIVOT_RATE_RAD_S;
            const float rate = clamp(3.0f * yaw_error, -cap, cap);
            turn = rate * 0.5f * wheelbase_m;
        } else {
            const bool braking = braking_waypoint(path, index, start);
            float cruise = MAX_LINEAR_MPS;
            if (limits) {
                /* Reserve the extra 50 mm/s for aligned straights. Fade it
                 * out before turns/stops and when correcting a heading error. */
                const float requested = limits->straight_mm_s * 0.001f;
                const float aligned = clamp((0.15f - fabsf(yaw_error)) / 0.10f, 0.0f, 1.0f);
                const float room = braking ? clamp((distance - 0.20f) / 0.20f, 0.0f, 1.0f) : 1.0f;
                cruise = fminf(requested, MAX_LINEAR_MPS) +
                         fmaxf(0.0f, requested - MAX_LINEAR_MPS) * aligned * room;
                wheel_cap = cruise;
            }
            const float speed = braking ? fminf(cruise, BRAKING_GAIN_PER_S * distance) : cruise;
            forward = speed * cosf(yaw_error);
            const float aim_distance = fmaxf(TRACK_MIN_STEER_DISTANCE_M, hypotf(aim_x, aim_y));
            const float steering = forward * wheelbase_m * sinf(yaw_error) / aim_distance;
            turn = clamp(steering, -0.75f * forward, 0.75f * forward);
        }
        const float left = forward - turn;
        const float right = forward + turn;
        const float peak = fmaxf(fabsf(left), fabsf(right));
        const float scale = peak > wheel_cap ? wheel_cap / peak : 1.0f;
        *left_mps = scale * left;
        *right_mps = scale * right;
        return NAV_TRACK_RUNNING;
    }
    return NAV_TRACK_ARRIVED;
}

void NavReverseHistoryRecord(NavReverseHistory *history, const NavPose *pose)
{
    if (!valid_pose(pose)) {
        history->count = 0u;
        return;
    }
    if (history->count != 0u) {
        const unsigned last = (history->next + NAV_REVERSE_HISTORY_SAMPLES - 1u) % NAV_REVERSE_HISTORY_SAMPLES;
        const float dx = pose->x_m - history->samples[last].x_m;
        const float dy = pose->y_m - history->samples[last].y_m;
        const float step_sq = dx * dx + dy * dy;
        if (step_sq < REVERSE_HISTORY_SPACING_M * REVERSE_HISTORY_SPACING_M) return;
        if (step_sq > REVERSE_HISTORY_GAP_M * REVERSE_HISTORY_GAP_M) history->count = 0u;
    }
    history->samples[history->next] = *pose;
    history->next = (history->next + 1u) % NAV_REVERSE_HISTORY_SAMPLES;
    if (history->count < NAV_REVERSE_HISTORY_SAMPLES) ++history->count;
}

bool NavReverseHistoryCovers(const NavReverseHistory *history, const NavPose *pose)
{
    return NavReverseHistorySpan(history, pose, 0.001f * AMR_REVERSE_DISTANCE_MM, false);
}

bool NavReverseHistorySpan(const NavReverseHistory *history, const NavPose *pose,
                           float distance, bool rejoin)
{
    if (history->count == 0u || !valid_pose(pose) || !isfinite(distance) || distance <= 0.0f)
        return false;
    unsigned index = (history->next + NAV_REVERSE_HISTORY_SAMPLES - 1u) % NAV_REVERSE_HISTORY_SAMPLES;
    const float c = cosf(pose->yaw_rad), s = sinf(pose->yaw_rad);
    unsigned available = history->count;
    if (rejoin) {
        while (available > 1u) {
            const NavPose at = history->samples[index];
            if (c * (at.x_m - pose->x_m) + s * (at.y_m - pose->y_m) <= 0.0f) break;
            index = (index + NAV_REVERSE_HISTORY_SAMPLES - 1u) % NAV_REVERSE_HISTORY_SAMPLES;
            --available;
        }
    }
    const NavPose last = history->samples[index];
    const float dx = last.x_m - pose->x_m, dy = last.y_m - pose->y_m;
    const float join = rejoin ? REVERSE_HISTORY_GAP_M : REVERSE_HISTORY_END_TOLERANCE_M;
    if (dx * dx + dy * dy > join * join ||
        fabsf(angle_wrap(last.yaw_rad - pose->yaw_rad)) > REVERSE_YAW_LIMIT_RAD) return false;

    const float band = 0.001f * AMR_REVERSE_MARGIN_MM;
    float previous_along = 0.0f, previous_across = 0.0f;
    for (unsigned i = 0u; i < available; ++i) {
        const NavPose sample = history->samples[index];
        const float x = pose->x_m - sample.x_m, y = pose->y_m - sample.y_m;
        const float along = c * x + s * y, across = c * y - s * x;
        if (along < previous_along - 0.001f) return false;
        if (along >= distance) {
            const float fraction = (distance - previous_along) / (along - previous_along);
            return fabsf(previous_across + fraction * (across - previous_across)) <= band;
        }
        if (fabsf(across) > band) return false;
        previous_along = along;
        previous_across = across;
        index = (index + NAV_REVERSE_HISTORY_SAMPLES - 1u) % NAV_REVERSE_HISTORY_SAMPLES;
    }
    return false;
}

NavPoint NavReverseEnd(const NavPose *pose)
{
    const float distance = 0.001f * AMR_REVERSE_DISTANCE_MM;
    return (NavPoint){pose->x_m - distance * cosf(pose->yaw_rad),
                      pose->y_m - distance * sinf(pose->yaw_rad)};
}

float NavReverseRemaining(const NavPose *origin, const NavPose *pose)
{
    return 0.001f * AMR_REVERSE_DISTANCE_MM +
           (pose->x_m - origin->x_m) * cosf(origin->yaw_rad) +
           (pose->y_m - origin->y_m) * sinf(origin->yaw_rad);
}

NavTrackStatus NavReverseStep(const NavPose *origin, const NavPose *pose,
                              float *left_mps, float *right_mps)
{
    *left_mps = *right_mps = 0.0f;
    if (!valid_pose(origin) || !valid_pose(pose)) return NAV_TRACK_INVALID;
    const float yaw = angle_wrap(pose->yaw_rad - origin->yaw_rad);
    const float cross = (pose->y_m - origin->y_m) * cosf(origin->yaw_rad) -
                        (pose->x_m - origin->x_m) * sinf(origin->yaw_rad);
    const float remaining = NavReverseRemaining(origin, pose);
    if (fabsf(yaw) > REVERSE_YAW_LIMIT_RAD || fabsf(cross) > REVERSE_CROSS_TRACK_M ||
        remaining > 0.001f * AMR_REVERSE_DISTANCE_MM + 0.01f)
        return NAV_TRACK_INVALID;
    if (remaining <= 0.003f) return NAV_TRACK_ARRIVED;
    const float speed = clamp(1.8f * remaining, 0.025f, AMR_REVERSE_SPEED_MPS);
    const float steer = clamp(0.14f * yaw, -0.009f, 0.009f);
    *left_mps = -fminf(AMR_REVERSE_SPEED_MPS, speed - steer);
    *right_mps = -fminf(AMR_REVERSE_SPEED_MPS, speed + steer);
    return NAV_TRACK_RUNNING;
}

float NavMotorStep(NavPid *pid, float target_mps, float actual_mps, float dt_s, float applied_duty)
{
    if (pid == NULL) {
        return 0.0f;
    }
    if (!valid_elapsed(dt_s) || !isfinite(target_mps) || !isfinite(actual_mps) ||
        !isfinite(applied_duty) || fabsf(target_mps) < 0.001f || target_mps * applied_duty < 0.0f) {
        NavResetPid(pid);
        return 0.0f;
    }

    const float target = clamp(target_mps, -MAX_WHEEL_MPS, MAX_WHEEL_MPS);
    const float error = target - actual_mps;
    const float feedforward = 1.8f * target + copysignf(0.08f, target);
    /* Use the slew limit as the PID saturation bound to avoid integrator windup. */
    const float ceiling = fminf(1.0f, fabsf(applied_duty) + AMR_PWM_RISE_PER_S * dt_s);
    const float lower = target > 0.0f ? 0.0f : -ceiling;
    const float upper = target > 0.0f ? ceiling : 0.0f;
    return pid_step(pid, error, dt_s, false, 1.1f, 2.2f, 0.012f, feedforward, lower, upper);
}
