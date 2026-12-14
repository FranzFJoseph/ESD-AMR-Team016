#include "amr_config.h"
#include "commands.h"
#include "imu_heading.h"
#include "nav.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void test_imu_requires_stable_recovery(void)
{
    ImuSampleRun samples = {0};
    for (uint32_t now = 10000u; now <= 50000u; now += 10000u) {
        ImuSampleObserve(&samples, now);
        assert(ImuSampleReady(&samples, now) == (now == 50000u));
    }
    ImuSampleMiss(&samples);
    assert(ImuSampleReady(&samples, 60000u));
    assert(!ImuSampleReady(&samples, 101000u));
    ImuSampleObserve(&samples, 110000u);
    assert(!ImuSampleReady(&samples, 110000u));
    ImuSampleMiss(&samples);
    for (uint32_t now = 120000u; now <= 160000u; now += 10000u) {
        ImuSampleObserve(&samples, now);
        assert(ImuSampleReady(&samples, now) == (now == 160000u));
    }
}

enum { FRONT_CENTRE_ONLY = 2u, FRONT_COMPLETE = 7u };
static const uint16_t drive_log_front_q6 = 173u * 64u;

static void observe_sweep(NavLidarGuard *guard, unsigned front_bins, uint32_t start, uint16_t front_q6)
{
    for (unsigned sector = 0u; sector < 24u; ++sector) {
        const unsigned front_bit = sector == 23u ? 1u : sector == 0u ? 2u : sector == 1u ? 4u : 0u;
        const uint8_t quality = front_bit == 0u || (front_bins & front_bit) != 0u ? 10u : 0u;
        const uint16_t angle = (front_q6 + sector * 15u * 64u) % (360u * 64u);
        NavLidarObserve(guard, angle, 1000u, quality, sector == 0u,
                        start + sector * 4u, front_q6);
    }
}

static void test_lidar_single_obstacle_and_blind_direction(void)
{
    NavLidarGuard guard = {0};
    observe_sweep(&guard, FRONT_CENTRE_ONLY, 100u, PART2_LIDAR_FRONT_Q6);
    NavLidarObserve(&guard, 0u, 0u, 0u, true, 200u, PART2_LIDAR_FRONT_Q6);
    assert(NavLidarFresh(&guard.status, 200u));
    assert(!NavLidarDirectionObserved(&guard.status, NAV_MOTION_FORWARD));
    assert(NavLidarDirectionObserved(&guard.status, NAV_MOTION_REVERSE));

    /* One off-centre return lies inside the wider projected corridor. */
    const uint16_t angle = (PART2_LIDAR_FRONT_Q6 + 28u * 64u) % (360u * 64u);
    NavLidarObserve(&guard, angle, 375u, 10u, false, 206u, PART2_LIDAR_FRONT_Q6);
    assert(NavLidarHazard(&guard.status, NAV_MOTION_FORWARD).distance_mm == 375u);
    assert(NavLidarHazard(&guard.status, NAV_MOTION_REVERSE).distance_mm == 0u);
    NavLidarObserve(&guard, 0u, 0u, 0u, true, 300u, PART2_LIDAR_FRONT_Q6);
    assert(!NavLidarFresh(&guard.status, 300u));

    NavLidarResetSweep(&guard);
    observe_sweep(&guard, FRONT_COMPLETE, 400u, PART2_LIDAR_FRONT_Q6);
    NavLidarObserve(&guard, 0u, 0u, 0u, true, 500u, PART2_LIDAR_FRONT_Q6);
    assert(NavLidarDirectionObserved(&guard.status, NAV_MOTION_FORWARD));
    assert(NavLidarHazard(&guard.status, NAV_MOTION_FORWARD).distance_mm == 0u);
    NavLidarResetSweep(&guard);
    assert(!NavLidarFresh(&guard.status, 501u));
}

static void test_contact_reported_as_off_axis_return(void)
{
    NavLidarGuard guard = {0};
    /* 310 mm is outside the directional corridor when it arrives from the side. */
    const uint16_t side = (PART2_LIDAR_FRONT_Q6 + 90u * 64u) % (360u * 64u);
    NavLidarObserve(&guard, side, AMR_LIDAR_NEAR_STOP_MM + 1u, 10u, true, 100u, PART2_LIDAR_FRONT_Q6);
    assert(NavLidarHazard(&guard.status, NAV_MOTION_FORWARD).distance_mm == 0u);
    NavLidarObserve(&guard, side, 310u, 10u, false, 101u, PART2_LIDAR_FRONT_Q6);
    assert(guard.status.nearest.distance_mm == 310u);
    assert(NavLidarHazard(&guard.status, NAV_MOTION_FORWARD).distance_mm == 310u);
    assert(NavLidarHazard(&guard.status, NAV_MOTION_REVERSE).distance_mm == 310u);
    assert(NavLidarHazard(&guard.status, NAV_MOTION_LEFT).distance_mm == 310u);
}

static void test_below_range_return_stops_without_granting_clearance(void)
{
    NavLidarGuard guard = {0};
    NavLidarObserve(&guard, PART2_LIDAR_FRONT_Q6, 0u, 10u, true, 100u, PART2_LIDAR_FRONT_Q6);
    assert(NavLidarHazard(&guard.status, NAV_MOTION_FORWARD).distance_mm == 0u);
    assert(!NavLidarObserve(&guard, PART2_LIDAR_FRONT_Q6, 45u, 3u, false, 101u, PART2_LIDAR_FRONT_Q6));
    assert(NavLidarHazard(&guard.status, NAV_MOTION_FORWARD).distance_mm == 45u);
    assert(guard.usable_returns == 0u && guard.sweep.direction_coverage == 0u);
}

static void test_lidar_quality_filter_applies_to_mapping_and_guard(void)
{
    NavLidarGuard guard = {0};
    const uint16_t front = PART2_LIDAR_FRONT_Q6;
    const uint16_t approaching = 10684u;
    observe_sweep(&guard, FRONT_COMPLETE & ~FRONT_CENTRE_ONLY, 100u, PART2_LIDAR_FRONT_Q6);
    assert(!NavLidarObserve(&guard, front, 290u, 1u, false, 196u, front));
    assert(!NavLidarObserve(&guard, front, 300u, 2u, false, 197u, front));
    assert(!NavLidarObserve(&guard, front, 40u, 2u, false, 198u, front));
    assert(!NavLidarObserve(&guard, approaching, 349u, 2u, false, 199u, front));
    assert(NavLidarHazard(&guard.status, NAV_MOTION_FORWARD).distance_mm == 0u);
    assert(!NavLidarObserve(&guard, front, 290u, 2u, true, 200u, front));
    assert(NavLidarFresh(&guard.status, 200u));
    assert(!NavLidarDirectionObserved(&guard.status, NAV_MOTION_FORWARD));
    assert(guard.status.nearest.distance_mm == 1000u);
    assert(NavLidarHazard(&guard.status, NAV_MOTION_FORWARD).distance_mm == 0u);
    assert(NavLidarHazard(&guard.status, NAV_MOTION_REVERSE).distance_mm == 0u);

    assert(NavLidarObserve(&guard, approaching, 349u, 3u, false, 201u, front));
    assert(NavLidarHazard(&guard.status, NAV_MOTION_FORWARD).distance_mm == 349u);
    assert(NavLidarHazard(&guard.status, NAV_MOTION_REVERSE).distance_mm == 0u);
    assert(NavLidarObserve(&guard, front, 300u, 3u, false, 202u, front));
    assert(NavLidarHazard(&guard.status, NAV_MOTION_FORWARD).distance_mm == 300u);
    assert(NavLidarHazard(&guard.status, NAV_MOTION_REVERSE).distance_mm == 300u);
}

static void test_forward_bearing_from_drive_log(void)
{
    NavLidarGuard guard = {0};
    const uint16_t approaching = 10684u; /* 166.94°, observed at 349 mm in the log. */
    const uint16_t body = NavLidarBodyAngleQ6(approaching, drive_log_front_q6);
    assert(body < 10u * 64u);
    NavLidarObserve(&guard, approaching, 349u, 10u, true, 100u, drive_log_front_q6);
    assert(NavLidarHazard(&guard.status, NAV_MOTION_FORWARD).distance_mm == 349u);
    assert(NavLidarHazard(&guard.status, NAV_MOTION_REVERSE).distance_mm == 0u);
    NavLidarObserve(&guard, 12973u, 398u, 10u, true, 200u, drive_log_front_q6);
    assert(guard.sweep.hazards[LIDAR_FRONT].distance_mm == 398u);
    assert(guard.sweep.hazards[LIDAR_NEAR].distance_mm == 0u);
    assert(NavBodyClearanceRadiusMm() == 189u);
}

static void test_return_with_front_obstacle(void)
{
    NavLidarGuard guard = {0};
    observe_sweep(&guard, FRONT_COMPLETE, 100u, drive_log_front_q6);
    NavLidarObserve(&guard, 12902u, 398u, 10u, false, 195u, drive_log_front_q6);
    NavLidarObserve(&guard, 0u, 0u, 0u, true, 200u, drive_log_front_q6);
    assert(NavLidarHazard(&guard.status, NAV_MOTION_FORWARD).distance_mm == 398u);

    /* Reproduce the reported stopped pose and return target. */
    NavPose pose = {-0.001f, 0.366f, 107.2f * 0.01745329252f};
    const NavPath home = {.count = 1u, .points = {{0.0f, 0.0f}}};
    NavTracker tracker = {0};
    for (unsigned tick = 0u; tick < 800u; ++tick) {
        float left, right;
        const NavTrackStatus status = NavTrackStep(&tracker, &home, &pose, 0.171f, 0.010f,
                                                   &left, &right);
        if (status == NAV_TRACK_ARRIVED) {
            assert(hypotf(pose.x_m, pose.y_m) <= NAV_ENDPOINT_TOLERANCE_M);
            return;
        }
        assert(status == NAV_TRACK_RUNNING);
        assert(left + right >= -0.001f);
        assert(NavDriveMotion(left, right) != NAV_MOTION_REVERSE);
        assert(NavUpdatePose(&pose, left * 0.010f, right * 0.010f, 0.171f, 0.0f, false));
    }
    assert(!"nose-forward tracking did not reach home");
}

static void test_maze_origin_commands(void)
{
    Cmd_t cmd;
    assert(ParseVehicleCommand("ORIGIN 0 1 90", &cmd));
    assert(cmd.kind == 'Z' && cmd.a == 0 && cmd.b == 1 && cmd.heading_deg == 90);
    assert(ParseVehicleCommand("ORIGIN 4 0 270", &cmd));
    assert(cmd.kind == 'Z' && cmd.a == 4 && cmd.b == 0 && cmd.heading_deg == 270);
    assert(!ParseVehicleCommand("ORIGIN 5 0 90", &cmd));
    assert(!ParseVehicleCommand("ORIGIN 0 -1 90", &cmd));
    assert(!ParseVehicleCommand("ORIGIN 0 1 89", &cmd));
    assert(!ParseVehicleCommand("ORIGIN 0.5 1 90", &cmd));
    assert(!ParseVehicleCommand("ORIGIN 0 1 90 0", &cmd));
    assert(ParseVehicleCommand("EXIT 1.4 2.1", &cmd));
    assert(cmd.kind == 'X' && cmd.a == 1400 && cmd.b == 2100);
}

static void test_oled_write_command(void)
{
    Cmd_t cmd;
    assert(ParseVehicleCommand("OLED 0", &cmd) && cmd.kind == 'O' && cmd.a == 0);
    assert(ParseVehicleCommand("OLED\t1  ", &cmd) && cmd.kind == 'O' && cmd.a == 1);
    assert(!ParseVehicleCommand("OLED1", &cmd));
    assert(!ParseVehicleCommand("OLED", &cmd));
    assert(!ParseVehicleCommand("OLED -1", &cmd));
    assert(!ParseVehicleCommand("OLED 2", &cmd));
    assert(!ParseVehicleCommand("OLED 1 0", &cmd));
}

static void test_maze_pose_alignment(void)
{
    const NavPose odom = {0.41f, -0.16f, 1.12f};
    const NavPose anchor = {0.0f, 0.7f, NAV_INITIAL_YAW_RAD};
    NavTransform transform = NavAlignPose(odom, anchor);
    NavPose mapped = NavMapPose(odom, transform);
    assert(hypotf(mapped.x_m - anchor.x_m, mapped.y_m - anchor.y_m) < 0.00001f);
    assert(fabsf(mapped.yaw_rad - anchor.yaw_rad) < 0.00001f);

    NavPose there = odom;
    assert(NavUpdatePose(&there, 0.1f, 0.1f, 0.171f, 0.0f, false));
    mapped = NavMapPose(there, transform);
    assert(hypotf(mapped.x_m, mapped.y_m - 0.8f) < 0.00001f);

    const NavPose other_anchor = {2.8f, 0.0f, -NAV_INITIAL_YAW_RAD};
    transform = NavAlignPose(odom, other_anchor);
    mapped = NavMapPose(there, transform);
    assert(hypotf(mapped.x_m - 2.8f, mapped.y_m + 0.1f) < 0.00001f);
    assert(fabsf(mapped.yaw_rad + NAV_INITIAL_YAW_RAD) < 0.00001f);
}

static void test_lidar_range_bias(void)
{
    assert(NavLidarCorrectRange(472u) == 207u);
    assert(NavLidarCorrectRange(564u) == 299u);
    assert(NavLidarCorrectRange(350u) == 85u);
    assert(NavLidarCorrectRange(265u) == 0u);
    assert(NavLidarCorrectRange(0u) == 0u);
}

static void test_side_wall_bin_keeps_centre_ray(void)
{
    assert(NavLidarAngleDeltaQ6(10u, 0u) == 10u);
    assert(NavLidarAngleDeltaQ6(0u, 23030u) == 10u);
    assert(NavLidarAngleDeltaQ6(23030u, 0u) == 10u);

    /* Wall 350 mm to the right. This 5° bin is centred 70° off the wall
     * normal, so the near edge is about 915 mm and the centre ray is 1023 mm.
     * Plotting 915 mm on the centre ray would pull the wall in to ~313 mm. */
    const uint16_t centre_delta = 0u;
    const uint16_t edge_delta = 160u;
    uint16_t range = 0u;
    uint16_t delta = 0xFFFFu;
    NavLidarStoreCentreSample(&range, &delta, 915u, edge_delta);
    NavLidarStoreCentreSample(&range, &delta, 1023u, centre_delta);
    assert(range == 1023u && delta == 0u);

    range = 0u;
    delta = 0xFFFFu;
    NavLidarStoreCentreSample(&range, &delta, 1023u, centre_delta);
    NavLidarStoreCentreSample(&range, &delta, 915u, edge_delta);
    assert(range == 1023u && delta == 0u);

    range = 0u;
    delta = 0xFFFFu;
    NavLidarStoreCentreSample(&range, &delta, 900u, 60u);
    NavLidarStoreCentreSample(&range, &delta, 700u, 60u);
    assert(range == 700u && delta == 60u);
}

static void test_corner_tracking_and_half_turn(void)
{
    NavTracker tracker = {0};
    NavPath path = {.count = 1u, .points = {{-0.70f, 0.0f}}};
    float left, right;
    for (unsigned i = 0; i < 6u; ++i) {
        const NavPose pose = {0.0f, 0.0f, (i % 2u == 0u) ? 0.004f : -0.004f};
        assert(NavTrackStep(&tracker, &path, &pose, 0.171f, 0.010f, &left, &right) ==
               NAV_TRACK_RUNNING);
        assert(left < 0.0f && right > 0.0f);
    }

    path = (NavPath){.count = 5u, .points = {{2.8f, 2.1f}, {2.1f, 2.1f}, {2.1f, 1.4f},
                                            {1.4f, 1.4f}, {1.4f, 2.1f}}};
    NavPose pose = {2.8f, 0.0f, NAV_INITIAL_YAW_RAD + 0.14f};
    NavResetTracker(&tracker);
    unsigned pivots = 0u;
    bool was_turning = false;
    for (unsigned i = 0; i < 4000u; ++i) {
        NavPose measured = pose;
        measured.yaw_rad += (i % 2u == 0u) ? 0.010f : -0.010f;
        const NavTrackStatus state = NavTrackStep(&tracker, &path, &measured, 0.171f, 0.010f, &left, &right);
        if (state == NAV_TRACK_ARRIVED) {
            assert(pivots == 4u && hypotf(pose.x_m - 1.4f, pose.y_m - 2.1f) <= NAV_ENDPOINT_TOLERANCE_M);
            return;
        }
        assert(state == NAV_TRACK_RUNNING);
        if (tracker.waypoint_index == 0u) assert(!tracker.turning && fabsf(pose.x_m - 2.8f) < 0.06f);
        if (tracker.turning && !was_turning) ++pivots;
        was_turning = tracker.turning;
        assert(NavUpdatePose(&pose, left * 0.010f, right * 0.010f, 0.171f, 0.0f, false));
    }
    assert(!"corner route did not complete");
}

static void test_pwm_soft_start_and_restart(void)
{
    const float dt = 0.010f;
    const float maximum_step = AMR_PWM_RISE_PER_S * dt;
    const float target = AMR_WHEEL_LIMIT_MPS;
    NavPid motor = {0}, cruise_reference = {0};
    float reference_duty = 0.0f;
    int16_t pwm = 0;
    for (unsigned cycle = 0u; cycle < 100u; ++cycle) {
        const float duty = NavMotorStep(&motor, target, 0.0f, dt, pwm * 0.001f);
        const int16_t next = (int16_t)(duty * 1000.0f);
        assert(next >= pwm && (float)(next - pwm) <= maximum_step * 1000.0f + 0.01f);
        if (cycle == 0u) assert(next > 0 && duty <= maximum_step);
        if (cycle < 20u) assert(motor.integral == 0.0f);
        pwm = next;
        reference_duty = NavMotorStep(&cruise_reference, target, 0.0f, dt, 1.0f);
    }
    assert(pwm > 900 && fabsf(pwm * 0.001f - reference_duty) < 0.001f);
    assert(NavMotorStep(&motor, 0.0f, 0.0f, dt, pwm * 0.001f) == 0.0f);
    assert(!motor.initialized);
    assert(fabsf(NavMotorStep(&motor, target, 0.0f, dt, 0.0f) - maximum_step) < 1e-6f);

    assert(NavMotorStep(&motor, -AMR_REVERSE_SPEED_MPS, 0.0f, dt, 0.6f) == 0.0f);
    assert(fabsf(NavMotorStep(&motor, -AMR_REVERSE_SPEED_MPS, 0.0f, dt, 0.0f) + maximum_step) < 1e-6f);
    assert(NavMotorStep(&motor, target, 0.0f, 0.0f, 0.6f) == 0.0f);
    assert(fabsf(NavMotorStep(&motor, target, 0.0f, 0.020f, 0.0f) - 2.0f * maximum_step) < 1e-6f);

    NavResetPid(&motor);
    const float cruise = 1.8f * target + 0.08f;
    assert(fabsf(NavMotorStep(&motor, target, target, dt, cruise) - cruise) < 1e-6f);
    assert(fabsf(NavMotorStep(&motor, target, target, dt, 1.0f) - cruise) < 1e-6f);
}

static void test_auto_pots(void)
{
    const uint16_t straight_mv[] = {1,315,635}, turn_mv[] = {0,1650,3300};
    const unsigned speeds[] = {120,210,300}, rates[] = {60,73,85};
    const NavPose start = {0};
    /* Every integer speed must be reachable on this car, with no wrap at
     * the ends and no change to the original OT2 calibration. */
    unsigned previous = 120u;
    for (unsigned mv=0; mv<=3300u; ++mv) {
        const NavSpeedLimits sample = NavSpeedFromPots((uint16_t)mv,(uint16_t)mv);
        assert(sample.straight_mm_s >= previous && sample.straight_mm_s <= previous+1u);
        assert(sample.straight_mm_s <= 300u);
        if (mv <= 5u) assert(sample.straight_mm_s == 120u);
        if (mv >= 625u) assert(sample.straight_mm_s == 300u);
        assert(sample.pivot_deg_s == 60u + (25u * mv + 1650u) / 3300u);
        previous = sample.straight_mm_s;
    }
    assert(NavSpeedFromPots(212,633).straight_mm_s == 180u);
    assert(NavSpeedFromPots(281,633).straight_mm_s == 200u);
    assert(NavSpeedFromPots(349,633).straight_mm_s == 220u);
    assert(NavSpeedFromPots(453,633).straight_mm_s == 250u);
    assert(NavSpeedFromPots(635,633).pivot_deg_s == 65u);
    assert(NavSpeedFromPots(3301,633).straight_mm_s == 120u);
    puts("PASS 3301 mV values, 120..300 mm/s reachable, OT2 identical to EXP-033");
    for (int i=0;i<3;++i) for (int j=0;j<3;++j) {
        const NavSpeedLimits limits = NavSpeedFromPots(straight_mv[i],turn_mv[j]);
        assert(limits.straight_mm_s == speeds[i] && limits.pivot_deg_s == rates[j]);
        NavTracker tracker = {0};
        float l, r;
        NavPath path = {.count=1,.points={{1,0}}};
        assert(NavTrackDrive(&tracker,&path,&start,.171f,.01f,&limits,&l,&r)==NAV_TRACK_RUNNING);
        assert(fabsf(l-speeds[i]*.001f)<1e-6f && fabsf(r-l)<1e-6f);
        path.points[0]=(NavPoint){0,1};
        NavResetTracker(&tracker);
        assert(NavTrackDrive(&tracker,&path,&start,.171f,.01f,&limits,&l,&r)==NAV_TRACK_RUNNING);
        assert(l<0 && fabsf(l+r)<1e-6f && fabsf((r-l)*57.2957795f/.171f-rates[j])<.001f);
        NavResetTracker(&tracker);
        path.points[0]=(NavPoint){.15f,0};
        assert(NavTrackDrive(&tracker,&path,&start,.171f,.01f,&limits,&l,&r)==NAV_TRACK_RUNNING);
        assert(l<=.25001f && r<=.25001f);
        path.points[0]=(NavPoint){.045f,0};
        assert(NavTrackDrive(&tracker,&path,&start,.171f,.01f,&limits,&l,&r)==NAV_TRACK_RUNNING);
        assert(l<.110f && l>0 && r==l);
        path.points[0]=(NavPoint){.03f,0};
        assert(NavTrackDrive(&tracker,&path,&start,.171f,.01f,&limits,&l,&r)==NAV_TRACK_ARRIVED);
        assert(l==0 && r==0);
    }
    assert(NavSpeedFromPots(UINT16_MAX,UINT16_MAX).straight_mm_s==120u);
    assert(NavSpeedFromPots(UINT16_MAX,UINT16_MAX).pivot_deg_s==60u);
    puts("PASS 9 independent OT1/OT2 settings, end braking, invalid inputs");
}

int main(void)
{
    test_auto_pots();
    test_lidar_range_bias();
    test_side_wall_bin_keeps_centre_ray();
    test_imu_requires_stable_recovery();
    test_lidar_single_obstacle_and_blind_direction();
    test_contact_reported_as_off_axis_return();
    test_below_range_return_stops_without_granting_clearance();
    test_lidar_quality_filter_applies_to_mapping_and_guard();
    test_forward_bearing_from_drive_log();
    test_return_with_front_obstacle();
    test_maze_origin_commands();
    test_oled_write_command();
    test_maze_pose_alignment();
    test_corner_tracking_and_half_turn();
    test_pwm_soft_start_and_restart();
    puts("PWM ramp, zero and reversal, integrator limiting, and steady cruise checks passed");
    puts("IMU, LiDAR guards, nose-forward return, maze origin command and pose alignment checks passed");
}
