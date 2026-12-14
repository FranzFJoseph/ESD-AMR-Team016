"""Host-run the actual Task_Plan loop with a scripted final approach (EXP-031).
No hardware, original grid or encoder samples are assumed. All coordinates are m.
"""
import subprocess
import tempfile
from pathlib import Path

root = Path(__file__).resolve().parents[1]
source = (root / "Core/Src/main.c").read_text(encoding="utf-8-sig")


def part(a, b):
    start = source.index(a)
    return source[start:source.index(b, start)]


head = r"""
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "amr_maze.h"
#include "amr_plan.h"
#include "commands.h"
#define check(x) do {if (!(x)) {fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #x); exit(1);}} while (0)
#define TRACK_MM 171.0f
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
"""
stubs = r"""
enum { osOK, Q_Cmd, Q_Path };
static uint32_t tick, newest_command, path_version, path_drop, grid_consumed, grid_version;
static uint8_t grid_row[AMR_MAP_SIZE], grid_row_number;
static uint32_t osKernelGetTickCount(void) {return tick;}
static AmrStatus amr_status;
static AmrMap occupancy;
static NavPose raw_pose = {1.385f, 1.422f, 3.132866f};
static NavTransform map_transform;
static NavReport nav_report = {.imu_ready=true};
static ControlReport control_report;
static MazeOrigin maze_origin;
static NavLidarStatus lidar_status = {.ready=true,.reverse_coverage=31};
static bool lidar_receiving = true;
static PlanDiagnostic plan_log[PLAN_DIAGNOSTIC_SLOTS];
static unsigned plan_log_read, plan_log_write;
static Cmd_t pending;
static PathMessage active;
static NavTracker tracker;
static unsigned steps, returns, departures, home_commands, at_exit_ms, stop_ms;
static unsigned failures, blocked_at, checked, repairs, stopped_retreats;
static const char *scenario;
#define IS(x) (strcmp(scenario,(x))==0)
#define CORNER (strncmp(scenario,"turn_",5)==0)
static const NavPose end = {1.361f,2.008f,1.592613f};
static const NavPoint parent = {1.354f,1.354f};

static void occupy(float x, float y) {
    int i,j;
    check(AmrMapWorldToCell(x,y,&i,&j));
    occupancy.evidence[j*AMR_MAP_SIZE+i] = 12;
}
static bool set_maze_origin(Cmd_t c, NavPose odom, NavPose anchor) {
    (void)c;(void)odom;(void)anchor;
    ++maze_origin.revision;
    memset(occupancy.evidence,-8,sizeof occupancy.evidence);
    if (CORNER) return true;
    if (!IS("clear") && !IS("late_wall")) occupy(1.569f,2.014f);
    if (IS("long_wall"))
        for (int j=25; j<=33; ++j) occupy(1.540f,j*.070f);
    return true;
}
static int osMessageQueueReset(int q) {(void)q;return osOK;}
static int osMessageQueueGet(int q, Cmd_t *c, void *priority, int wait) {
    (void)q;(void)priority;(void)wait;
    if (!pending.kind) return 1;
    *c=pending;pending.kind=0;return osOK;
}
static int osMessageQueuePut(int q, PathMessage *p, int priority, int wait) {
    (void)q;(void)priority;(void)wait;
    active=*p;
    nav_report=(NavReport){.command=p->command,.path_sequence=p->sequence,.imu_ready=true};
    NavResetTracker(&tracker);
    if (p->command.kind=='E') {
        check(!p->path.count && tick>=22000u && !failures);
        ++failures;
        return osOK;
    }
    if (CORNER && p->command.kind=='P') {
        check(p->path.count==1 && !p->trims_sequence);
        NavPoint dest=p->path.points[0];
        if (!departures) {
            check(fabsf(dest.x_m-.677f)<.001f && fabsf(dest.y_m)<.001f);
            ++departures;
        } else {
            check(!returns && blocked_at && fabsf(dest.x_m-.677f)<.001f && fabsf(dest.y_m-.677f)<.001f);
            check(AmrPlanSpinClear(&occupancy,(NavPoint){raw_pose.x_m,raw_pose.y_m},0.f));
            if (IS("turn_repair") || IS("turn_rehit")) check(!steps && p->verified_turn && repairs==1);
            else check(steps==1 && !p->verified_turn);
            ++returns;
        }
        nav_report.state=NAV_RUNNING;
        return osOK;
    }
    if (p->command.kind=='P') {
        check(p->path.count>0);
        const NavPoint dest=p->path.points[p->path.count-1u];
        if (p->trims_sequence) {
            check(IS("late_wall") && !at_exit_ms && p->path.count==2);
            check(hypotf(dest.x_m-1.354f,dest.y_m-2.031f)<.001f);
            nav_report.state=NAV_RUNNING;
            return osOK;
        }
        if (!departures) {
            check(hypotf(dest.x_m-1.354f,dest.y_m-2.031f)<.001f);
            if (IS("wall")) check(p->path.count==2);
            if (IS("single") || IS("clear")) check(p->path.count==1);
            ++departures;
        } else {
            check(at_exit_ms && tick-at_exit_ms>=500 && !IS("single"));
            check(hypotf(dest.x_m-parent.x_m,dest.y_m-parent.y_m)<.001f);
            check(AmrPlanSpinClear(&occupancy,(NavPoint){raw_pose.x_m,raw_pose.y_m},0));
            check(AmrPlanStartRejection(&occupancy,&lidar_status,&raw_pose,&p->path,.171f)==NULL);
            ++returns;
        }
        nav_report.state=NAV_RUNNING;
    } else if (p->command.kind==PATH_EXIT_RETREAT) {
        if (CORNER) check(!steps && !returns && blocked_at && tick-blocked_at>=600 && checked);
        else check(at_exit_ms && tick-at_exit_ms>=500 && !returns && steps<AMR_EXIT_MAX_RETREATS);
        check(NavReverseObserved(&lidar_status,tick));
        check(p->path.count==1 && hypotf(raw_pose.x_m-p->path.points[0].x_m,
                                          raw_pose.y_m-p->path.points[0].y_m)<=.09001f);
        ++steps;
        nav_report.state=NAV_RUNNING;
    } else check(p->command.kind=='I' || p->command.kind=='S');
    return osOK;
}
static bool update_slam(AmrStatus *s, bool *stationary) {
    if (tick%100!=0) return false;
    s->scan_tick=tick;
    ++s->scans;
    *stationary=nav_report.state!=NAV_RUNNING;
    if (CORNER && blocked_at) {
        int x,y;
        check(AmrMapWorldToCell(.84f,0,&x,&y));
        unsigned index=y*AMR_MAP_SIZE+x;
        occupancy.scans=s->scans;
        occupancy.turn_tick=tick;
        occupancy.free_mask[index/8]|=1u<<(index%8);
        for(unsigned i=0;i<AMR_SCAN_BINS;i++)occupancy.turn_scan.distance_mm[i]=900;
        if (!IS("turn_repair") && !IS("turn_rehit")) {
            occupancy.hit_mask[index/8]|=1u<<(index%8);
            occupancy.turn_scan.distance_mm[0]=150;
        }
        if (IS("turn_rehit") && returns) occupancy.turn_scan.distance_mm[0]=120;
    }
    return true;
}
static uint32_t timing_begin(int t) {(void)t;return tick;}
static void timing_end(int t,uint32_t began) {
    (void)t;(void)began;
    if (!CORNER && amr_status.state==AMR_AT_EXIT && !at_exit_ms) {
        at_exit_ms=tick;
        check(amr_status.exit_ms>0);
        check(hypotf(raw_pose.x_m-1.354f,raw_pose.y_m-2.031f)<=NAV_ENDPOINT_TOLERANCE_M);
        if (!IS("clear")) {
            const NavPath manual={.count=2,.points={{1.291f,1.68f},{0,.677f}}};
            check(!strcmp(AmrPlanStartRejection(&occupancy,&lidar_status,&raw_pose,&manual,.171f),
                          "start_turn_clearance"));
            check(!AmrPlanMotionClear(&occupancy,&raw_pose,NAV_MOTION_LEFT));
            check(!AmrPlanMotionClear(&occupancy,&raw_pose,NAV_MOTION_RIGHT));
        }
    }
    if (amr_status.state==AMR_FAILED)
        check(failures==1 && amr_status.reason==AMR_RECOVERY_BLOCKED);
    while (plan_log_read!=plan_log_write) {
        PlanDiagnostic d=plan_log[plan_log_read];
        if (!strcmp(d.reason,"turn_verify_retreat")) ++checked;
        if (!strcmp(d.reason,"turn_map_rechecked")) ++repairs;
        if (!strcmp(d.reason,"turn_retreat_stopped")) ++stopped_retreats;
        if (CORNER && !strncmp(d.reason,"turn_",5))
            check(d.selection.current==1 && d.selection.next==6);
        if (at_exit_ms && !returns && !strncmp(d.reason,"exit_",5))
            check(d.selection.current==17 && d.selection.next==12);
        plan_log_read=(plan_log_read+1)%PLAN_DIAGNOSTIC_SLOTS;
    }
}
static void wait_period(uint32_t *deadline, unsigned dt) {
    tick=(*deadline+=dt);
    if (tick==25) pending=CORNER?(Cmd_t){.kind='Z'}:(Cmd_t){.kind='Z',.a=2,.b=2,.heading_deg=90};
    if (CORNER && tick==100) pending=(Cmd_t){.kind='X',.a=677,.b=677};
    if (CORNER && tick==250) pending=(Cmd_t){.kind='M'};
    if (IS("single") && tick==250) pending=(Cmd_t){.kind='M'};
    if (tick==400) pending=(Cmd_t){.kind='A',.id=++newest_command};
    if ((IS("home") || IS("home_idle")) && at_exit_ms && !home_commands &&
        tick-at_exit_ms >= (IS("home") ? 850u : 250u)) {
        pending=(Cmd_t){.kind='H',.id=++newest_command};
        ++home_commands;
    }
    if ((IS("stop") || IS("turn_stop")) && steps && !stop_ms) {
        pending=(Cmd_t){.kind='S',.id=++newest_command};
        stop_ms=tick;
    }
    if (tick%100==0) lidar_status.scan_tick=tick;
    if (CORNER) {
        if (blocked_at && IS("turn_blind")) lidar_status.reverse_coverage=30;
        if (blocked_at && IS("turn_rear_hit")) lidar_status.reverse_obstacle.distance_mm=190;
        if (steps && IS("turn_abort")) occupy(raw_pose.x_m-.19f,raw_pose.y_m);
        if (nav_report.state!=NAV_RUNNING) return;
        if (active.command.kind=='P' && !returns) {
            raw_pose.x_m=fminf(.647f,(tick-400u)*.00025f);
            nav_report.motion=NAV_MOTION_FORWARD;
            if (raw_pose.x_m>=.647f) {
                nav_report.state=NAV_DONE;nav_report.index=1;
                blocked_at=tick;
                occupy(.84f,0);
            }
            return;
        }
    }
    if (at_exit_ms && IS("blind")) lidar_status.reverse_coverage=30;
    if (at_exit_ms && IS("rear_hit")) lidar_status.reverse_obstacle.distance_mm=205;
    if (at_exit_ms && IS("rear_map")) occupy(1.36f,1.80f);
    if (at_exit_ms && IS("no_pivot"))
        for (int j=20; j<=33; ++j) occupy(1.540f,j*.070f);
    if (nav_report.state!=NAV_RUNNING) return;
    if (active.command.kind=='P' && !returns && !IS("tracked") && !IS("fast") && !IS("slow")) {
        float frac=fminf(1.f,(tick-400)/1600.f);
        if (IS("late_wall") && frac>.2f) occupy(1.569f,2.014f);
        if (IS("gap") && frac>.8f) frac=1;
        raw_pose=(NavPose){1.385f+(end.x_m-1.385f)*frac,1.422f+(end.y_m-1.422f)*frac,end.yaw_rad};
        nav_report.motion=NAV_MOTION_FORWARD;
        if (frac>=1.f) {nav_report.state=NAV_DONE;nav_report.index=active.path.count;}
        return;
    }
    for (int i=0;i<5;i++) {
        float l,r;
        const bool rev=active.command.kind==PATH_EXIT_RETREAT;
        const unsigned ot1 = IS("fast") ? 635u : IS("slow") ? 1u : 315u;
        const unsigned ot2 = IS("fast") ? 3300u : IS("slow") ? 0u : 1650u;
        const NavSpeedLimits limits=NavSpeedFromPots(ot1,ot2);
        NavTrackStatus result=rev?NavReverseStep(&active.reverse_origin,&raw_pose,&l,&r):
            NavTrackDrive(&tracker,&active.path,&raw_pose,.171f,.005f,&limits,&l,&r);
        check(result!=NAV_TRACK_INVALID);
        if (result==NAV_TRACK_ARRIVED) {
            nav_report.state=NAV_DONE;
            nav_report.index=active.path.count;
            break;
        }
        if (rev) check(l<0 && r<0 && l>=-.05501f && r>=-.05501f);
        nav_report.motion=NavDriveMotion(l,r);
        check(AmrPlanMotionClear(&occupancy,&raw_pose,nav_report.motion));
        check(NavUpdatePose(&raw_pose,l*.005f,r*.005f,.171f,raw_pose.yaw_rad+(r-l)*.005f/.171f,true));
    }
    if (steps && IS("new_obstacle")) occupy(raw_pose.x_m,raw_pose.y_m-.18f);
}
"""
tail = r"""
int main(int argc,char **argv) {
    check(argc==2); scenario=argv[1];
    if (CORNER) raw_pose=(NavPose){0};
    Task_Plan(NULL);
    check(departures==1);
    if (CORNER) {
        if (IS("turn_stop")) check(stop_ms && amr_status.state==AMR_STOPPED && steps==1 && !returns);
        else if (IS("turn_blind") || IS("turn_rear_hit") || IS("turn_abort"))
            check(failures==1 && !returns && steps==(unsigned)IS("turn_abort") &&
                  stopped_retreats==(unsigned)IS("turn_abort"));
        else if (IS("turn_rehit")) check(returns==1 && !steps && failures && nav_report.state!=NAV_RUNNING);
        else check(returns==1 && amr_status.state==AMR_COMPLETE && steps==(unsigned)IS("turn_retreat"));
    }
    else if (IS("single")) check(!at_exit_ms && amr_status.state==AMR_COMPLETE && !returns && !steps);
    else if (IS("stop")) check(stop_ms && amr_status.state==AMR_STOPPED && !returns && steps==1);
    else if (IS("blind") || IS("rear_hit") || IS("rear_map") || IS("no_pivot") || IS("gap") || IS("new_obstacle"))
        check(at_exit_ms && amr_status.state==AMR_FAILED && failures==1 && !returns && steps==(unsigned)IS("new_obstacle"));
    else {
        check(at_exit_ms && amr_status.state==AMR_COMPLETE && returns==1 && amr_status.return_ms>0);
        check(IS("clear")?steps==0:steps>0);
        check(hypotf(raw_pose.x_m-parent.x_m,raw_pose.y_m-parent.y_m)<=NAV_ENDPOINT_TOLERANCE_M);
        check(newest_command==((IS("home") || IS("home_idle"))?2u:1u));
    }
    printf("PASS %s: retreat steps=%u, return routes=%u, state=%u\n",scenario,steps,returns,amr_status.state);
    return 0;
}
"""
# Only bound the infinite loop. Keep mission transitions and the real queue producer intact.
task = part("static void Task_Plan(void *arg)\n{", "static float limit_magnitude")
assert task.count("for (;;)") == 1
code = (head + part("#define AMR_SCAN_STALE_MS", "/* -----")
        + part("#define PATH_EXIT_RETREAT", "static TaskTiming timings") + stubs
        + part("static uint32_t queue_path(", "static bool update_slam(")
        + part("static bool mission_active(uint8_t state)\n{", "static bool set_maze_origin(")
        + part("static void remember_blocked_step(", "static void Task_Plan(void *arg)\n{")
        + task.replace("for (;;)", "while (tick < 30000)") + tail)
with tempfile.TemporaryDirectory() as tmp:
    c = Path(tmp) / "exit.c"
    exe = Path(tmp) / "exit.exe"
    c.write_text(code, encoding="utf-8")
    subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-O1", "-ICore/Inc", str(c),
                    *["Core/Src/" + src + ".c" for src in ("amr_maze", "amr_map", "amr_plan", "nav")],
                    "-lm", "-o", str(exe)], cwd=root, check=True)
    for case in ("wall", "long_wall", "clear", "single", "home", "blind", "rear_hit", "rear_map",
                 "no_pivot", "gap", "new_obstacle", "stop", "home_idle", "tracked", "late_wall", "fast", "slow",
                 "turn_retreat", "turn_blind", "turn_rear_hit", "turn_abort", "turn_stop", "turn_repair", "turn_rehit"):
        subprocess.run([str(exe), case], check=True)
