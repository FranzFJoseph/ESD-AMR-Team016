#ifndef CODING_DAY4_NAV_H
#define CODING_DAY4_NAV_H

#include <stdbool.h>
#include <stdint.h>

#define NAV_MAX_WAYPOINTS 64U
#define NAV_INITIAL_YAW_RAD 1.57079632679f
#define NAV_WAYPOINT_TOLERANCE_M 0.025f
#define NAV_ENDPOINT_TOLERANCE_M 0.040f
#define NAV_LIDAR_FULL_TURN_Q6 (360u * 64u)

typedef struct {
    float x_m;
    float y_m;
} NavPoint;

/* The start faces +y. Heading is measured counterclockwise from +x. */
typedef struct {
    float x_m;
    float y_m;
    float yaw_rad;
} NavPose;

typedef struct {
    float x_m, y_m, yaw_rad;
} NavTransform;

NavPose NavMapPose(NavPose odom, NavTransform transform);
NavTransform NavAlignPose(NavPose odom, NavPose target);

/* The rectangular chassis turns about the drive axle midpoint. */
unsigned NavBodyClearanceRadiusMm(void);
NavPoint NavLidarOrigin(const NavPose *pose);

/* Points exclude the start and include the exact destination. */
typedef struct {
    uint16_t count;
    NavPoint points[NAV_MAX_WAYPOINTS];
} NavPath;

typedef struct {
    float integral;
    float previous_error;
    float derivative;
    bool initialized;
} NavPid;

typedef struct {
    uint16_t waypoint_index;
    NavPoint route_start;
    bool initialized;
    bool turning;
    bool half_turn;
} NavTracker;

typedef enum {
    NAV_TRACK_INVALID = 0,
    NAV_TRACK_RUNNING,
    NAV_TRACK_ARRIVED,
} NavTrackStatus;

/* Positive wheel travel moves the car forward. The IMU yaw uses the pose frame. */
bool NavUpdatePose(NavPose *pose, float left_delta_m, float right_delta_m,
                   float wheelbase_m, float imu_yaw_rad, bool imu_valid);

void NavResetTracker(NavTracker *tracker);
typedef struct {
    uint16_t straight_mm_s, pivot_deg_s;
} NavSpeedLimits;
NavSpeedLimits NavSpeedFromPots(uint16_t ot1_mv, uint16_t ot2_mv);
NavTrackStatus NavTrackDrive(NavTracker *tracker, const NavPath *path,
                             const NavPose *pose, float wheelbase_m, float dt_s,
                             const NavSpeedLimits *limits, float *left_mps, float *right_mps);
/* Track the active segment and pivot in place for large heading changes. */
NavTrackStatus NavTrackStep(NavTracker *tracker, const NavPath *path,
                           const NavPose *pose, float wheelbase_m, float dt_s,
                           float *left_mps, float *right_mps);

void NavResetPid(NavPid *pid);
/* Limit duty increases from the last applied output. A zero target stops immediately. */
float NavMotorStep(NavPid *pid, float target_mps, float actual_mps, float dt_s, float applied_duty);

typedef enum {
    NAV_MOTION_IDLE, NAV_MOTION_FORWARD, NAV_MOTION_REVERSE, NAV_MOTION_LEFT, NAV_MOTION_RIGHT
} NavMotion;

NavMotion NavDriveMotion(float left_mps, float right_mps);

typedef struct {
    uint16_t distance_mm;
    uint16_t angle_q6;
} NavLidarHit;

typedef enum { LIDAR_NEAR, LIDAR_FRONT, LIDAR_REAR, LIDAR_ZONE_COUNT } NavLidarZone;

typedef struct {
    uint32_t scan_tick;
    NavLidarHit nearest;
    NavLidarHit hazards[LIDAR_ZONE_COUNT];
    NavLidarHit reverse_obstacle;
    uint8_t direction_coverage;
    uint8_t reverse_coverage;
    bool ready;
} NavLidarStatus;

typedef struct {
    NavLidarStatus status;
    NavLidarStatus sweep;
    uint32_t coverage;
    uint8_t usable_returns;
    bool tracking_sweep;
} NavLidarGuard;

/* A discontinuity invalidates motion clearance until the next complete sweep. */
void NavLidarResetSweep(NavLidarGuard *guard);
/* Convert clockwise scanner Q6 to counterclockwise Q6 from the vehicle front. */
uint16_t NavLidarBodyAngleQ6(uint16_t raw_q6, uint16_t front_q6);
/* Remove the measured range offset. A return inside the offset becomes absent. */
uint16_t NavLidarCorrectRange(uint16_t reported_mm);
/* Shortest signed distance between two Q6 bearings, in [0, 180°]. */
uint16_t NavLidarAngleDeltaQ6(uint16_t angle_q6, uint16_t centre_q6);
/* Keep the return nearest the bin centre. The shortest return in a wide bin
 * lies on a different ray and pulls an oblique side wall inward. */
void NavLidarStoreCentreSample(uint16_t *range_mm, uint16_t *delta_q6,
                               uint16_t sample_mm, uint16_t sample_delta_q6);
/* Update scan and guard state. Return true when the point is suitable for mapping. */
/* front_q6 is the Q6 front angle of the chassis, or -1 when uncalibrated. */
bool NavLidarObserve(NavLidarGuard *guard, uint16_t angle_q6, uint16_t distance_mm,
                     uint8_t quality, bool new_sweep, uint32_t tick_ms, int16_t front_q6);
bool NavLidarFresh(const NavLidarStatus *status, uint32_t tick_ms);
bool NavLidarDirectionObserved(const NavLidarStatus *status, NavMotion motion);
NavLidarHit NavLidarHazard(const NavLidarStatus *status, NavMotion motion);

/* A recent full sweep must see through the left, centre and right of the
 * rear swept corridor. Returns from inside the chassis do not grant coverage. */
bool NavReverseObserved(const NavLidarStatus *status, uint32_t tick_ms);

#define NAV_REVERSE_HISTORY_SAMPLES 128u
typedef struct {
    NavPose samples[NAV_REVERSE_HISTORY_SAMPLES];
    uint8_t count, next;
} NavReverseHistory;

/* Remember the driven approach in the encoder odometry frame. */
void NavReverseHistoryRecord(NavReverseHistory *history, const NavPose *pose);
bool NavReverseHistoryCovers(const NavReverseHistory *history, const NavPose *pose);
/* For successive, separately checked exit retreats, find the current position
 * on the original approach without recording the reverse movement as evidence. */
bool NavReverseHistorySpan(const NavReverseHistory *history, const NavPose *pose,
                           float distance, bool rejoin);

NavPoint NavReverseEnd(const NavPose *pose);
float NavReverseRemaining(const NavPose *origin, const NavPose *pose);
NavTrackStatus NavReverseStep(const NavPose *origin, const NavPose *pose,
                              float *left_mps, float *right_mps);

#endif
