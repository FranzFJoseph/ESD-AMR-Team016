#include "nav.h"
#include "amr_config.h"

#include <math.h>
#include <stddef.h>

#define PI_F 3.14159265359f
#define TWO_PI_F (2.0f * PI_F)
#define MAX_LINEAR_MPS 0.20f
#define MAX_REVERSE_MPS 0.10f
#define MAX_WHEEL_MPS 0.35f
#define MAX_YAW_RATE_RAD_S 1.8f
#define TURN_IN_PLACE_RAD 0.70f
#define REVERSE_HEADING_RAD (100.0f * PI_F / 180.0f)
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
    /* Accepted below-range echoes contribute only to the closest hit and near guard. */
    if (distance_mm < LIDAR_MIN_MM) return false;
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
    if (range_squared <= fmaxf(corridor_depth * corridor_depth + corridor_width * corridor_width,
                               body_limit * body_limit)) {
        const float bearing = (float)body_angle * (TWO_PI_F / NAV_LIDAR_FULL_TURN_Q6);
        const float forward = distance_mm * cosf(bearing);
        const float left = distance_mm * sinf(bearing);
        if (fabsf(forward) <= corridor_depth && fabsf(left) <= corridor_width) {
            lidar_mark_hazard(guard, zone, hit);
        }
        const float axle_forward = forward + AMR_LIDAR_FORWARD_MM;
        const float axle_left = left - AMR_LIDAR_RIGHT_MM;
        if (axle_forward * axle_forward + axle_left * axle_left <= turn_radius * turn_radius) {
            lidar_mark_hazard(guard, LIDAR_NEAR, hit);
        }
    }
    return true;
}

bool NavLidarFresh(const NavLidarStatus *status, uint32_t tick_ms)
{
    return status->ready && tick_ms - status->scan_tick <= LIDAR_STALE_MS;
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

static bool braking_waypoint(const NavPath *path, uint16_t index)
{
    if (index + 1U == path->count) {
        return true;
    }
    if (index == 0U) {
        return false;
    }

    const NavPoint previous = path->points[index - 1U];
    const NavPoint current = path->points[index];
    const NavPoint next = path->points[index + 1U];
    const float ax = current.x_m - previous.x_m;
    const float ay = current.y_m - previous.y_m;
    const float bx = next.x_m - current.x_m;
    const float by = next.y_m - current.y_m;
    /* Brake before a substantial turn so the turn does not cut across the corridor. */
    return ax * bx + ay * by < 0.85f * hypotf(ax, ay) * hypotf(bx, by);
}

NavTrackStatus NavTrackStep(NavTracker *tracker, const NavPath *path,
                           const NavPose *pose, float wheelbase_m, float dt_s,
                           float *left_mps, float *right_mps)
{
    if (left_mps == NULL || right_mps == NULL) {
        return NAV_TRACK_INVALID;
    }
    *left_mps = 0.0f;
    *right_mps = 0.0f;
    if (tracker == NULL || path == NULL || path->count == 0U ||
        path->count > NAV_MAX_WAYPOINTS || tracker->waypoint_index > path->count ||
        !valid_pose(pose) || !valid_elapsed(dt_s) ||
        !isfinite(wheelbase_m) || wheelbase_m <= 0.0f) {
        return NAV_TRACK_INVALID;
    }

    while (tracker->waypoint_index < path->count) {
        const uint16_t index = tracker->waypoint_index;
        const float dx = path->points[index].x_m - pose->x_m;
        const float dy = path->points[index].y_m - pose->y_m;
        const float distance = hypotf(dx, dy);
        if (!isfinite(distance)) {
            return NAV_TRACK_INVALID;
        }
        const float tolerance = index + 1U == path->count ?
                                NAV_ENDPOINT_TOLERANCE_M : NAV_WAYPOINT_TOLERANCE_M;
        if (distance <= tolerance) {
            ++tracker->waypoint_index;
            NavResetPid(&tracker->heading);
            continue;
        }

        float yaw_error = angle_wrap(atan2f(dy, dx) - angle_wrap(pose->yaw_rad));
        /* Keep the chosen direction for this segment as heading and odometry change. */
        if (!tracker->heading.initialized) tracker->reverse = fabsf(yaw_error) >= REVERSE_HEADING_RAD;
        if (tracker->reverse) yaw_error = angle_wrap(yaw_error + PI_F);
        const float yaw_rate = pid_step(&tracker->heading, yaw_error, dt_s, true,
                                        3.0f, 0.12f, 0.035f, 0.0f,
                                        -MAX_YAW_RATE_RAD_S, MAX_YAW_RATE_RAD_S);
        float speed = tracker->reverse ? MAX_REVERSE_MPS : MAX_LINEAR_MPS;
        if (braking_waypoint(path, index)) {
            speed = fminf(speed, BRAKING_GAIN_PER_S * distance);
        }
        const float forward = (tracker->reverse ? -speed : speed) *
                              fmaxf(0.0f, 1.0f - fabsf(yaw_error) / TURN_IN_PLACE_RAD);
        float turn = yaw_rate * 0.5f * wheelbase_m;
        if (forward < 0.0f) {
            /* Steer in reverse using two backward wheel targets. */
            const float turn_limit = -0.85f * forward;
            turn = clamp(turn, -turn_limit, turn_limit);
        }
        const float left = forward - turn;
        const float right = forward + turn;
        const float peak = fmaxf(fabsf(left), fabsf(right));
        const float scale = peak > MAX_WHEEL_MPS ? MAX_WHEEL_MPS / peak : 1.0f;
        *left_mps = scale * left;
        *right_mps = scale * right;
        return NAV_TRACK_RUNNING;
    }
    return NAV_TRACK_ARRIVED;
}

float NavMotorStep(NavPid *pid, float target_mps, float actual_mps, float dt_s)
{
    if (pid == NULL) {
        return 0.0f;
    }
    if (!valid_elapsed(dt_s) || !isfinite(target_mps) || !isfinite(actual_mps) ||
        fabsf(target_mps) < 0.001f) {
        NavResetPid(pid);
        return 0.0f;
    }

    const float target = clamp(target_mps, -MAX_WHEEL_MPS, MAX_WHEEL_MPS);
    const float error = target - actual_mps;
    const float feedforward = 1.8f * target + copysignf(0.08f, target);
    const float lower = target > 0.0f ? 0.0f : -1.0f;
    const float upper = target > 0.0f ? 1.0f : 0.0f;
    return pid_step(pid, error, dt_s, false, 1.1f, 2.2f, 0.012f, feedforward, lower, upper);
}
