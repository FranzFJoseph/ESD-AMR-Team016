/* EXP-034: local occupancy estimated from a later dashboard screenshot.
 * Rows 70..92, columns 68..95. Treat unknown pixels and the border as
 * occupied. Only the cells under the chassis icon are assumed traversed. */
#include "amr_maze.h"
#include "amr_plan.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static AmrMap map;
static const NavPose start = {2.126f,2.088f,-147.7f*.01745329252f};
static const NavPose stalled = {2.027f,1.384f,-85.6f*.01745329252f};
static const char *rows[] = {
    ".....??????????????.........",
    "...####################.....",
    ".###.#?#.##..########.#.....",
    ".#.#..#..##############.....",
    "##.#.................##.....",
    "##.#............RR...##.....",
    "##.#............RRR..##.....",
    "##.#............RRR..##.....",
    ".#.#.................##.....",
    ".#.#.................##.....",
    ".#.#........#........##.....",
    ".#.#........#........#......",
    ".#.#........#........#......",
    ".#.#.......##...............",
    ".#.#......?##...............",
    ".#.#......?##...............",
    ".#.#.....??##...............",
    ".#.#....???##...............",
    ".#.#...????##...............",
    ".#.#..?????##...............",
    ".#.#.??????##...............",
    ".#...??????.................",
    ".##......?###########.......",
};

static void load_map(void)
{
    AmrMapReset(&map);
    memset(map.evidence,12,sizeof map.evidence);
    for (unsigned y=0;y<sizeof rows/sizeof *rows;y++) {
        for (unsigned x=0;x<28;x++) {
            char v=rows[y][x];
            map.evidence[(70+y)*AMR_MAP_SIZE+68+x]=(v=='.'||v=='R') ? -8 : 12;
        }
    }
}

static AmrMazeSearch branch(void)
{
    return (AmrMazeSearch){.active=true,.round_trip=true,.depth=3,.stack={23,19,18},.next=13,
        .visited=(1u<<18)|(1u<<19)|(1u<<23),.goal=17,.step=AMR_MAZE_ADVANCE};
}

static NavPose follow(NavPose p, const NavPath *path)
{
    NavTracker tracker={0};
    NavSpeedLimits caps={300,84};
    for (int i=0;i<1400;i++) {
        float l,r;
        assert(AmrPlanActiveSegmentClear(&map,&p,path,0));
        NavTrackStatus state=NavTrackDrive(&tracker,path,&p,.171f,.010f,&caps,&l,&r);
        if (state==NAV_TRACK_ARRIVED) {
            assert(AmrPlanSpinClear(&map,(NavPoint){p.x_m,p.y_m},0));
            return p;
        }
        assert(state==NAV_TRACK_RUNNING);
        assert(AmrPlanMotionClear(&map,&p,NavDriveMotion(l,r)));
        assert(NavUpdatePose(&p,l*.010f,r*.010f,.171f,p.yaw_rad+(r-l)*.010f/.171f,true));
    }
    assert(0);
    return p;
}

static void paired_corner(void)
{
    load_map();
    NavPath path={.count=1,.points={{1.354f,1.354f}}};
    NavLidarStatus scan={.ready=true};
    assert(NavBodyClearanceRadiusMm()==189);
    assert(AmrPlanPathClear(&map,&stalled,&path,0));
    assert(!strcmp(AmrPlanStartRejection(&map,&scan,&stalled,&path,.171f),"start_turn_clearance"));
    AmrMazeSearch s=branch();
    AmrMazeWalls walls={0};
    AmrMazeStraight straight={0};
    assert(!AmrMazePrepareRoute(&s,&walls,&map,&start,false,&straight,&path));
    assert(s.depth==3 && s.next==13 && path.count==1 && s.reserved);
    assert(s.reserved_from==13 && s.reserved_to==12 && !(s.visited&(1u<<13)));
    NavPoint first=path.points[0], second=s.reserved_stop;
    assert(first.y_m>1.40f && second.y_m>1.40f);
    NavPose p=follow(start,&path);
    AmrMazeArrive(&s,&walls);
    assert(s.depth==4 && (s.visited&(1u<<13)) && !(s.visited&(1u<<12)));
    assert(AmrMazeSelect(&s,&walls,&p,false) && s.next==12);
    AmrMazeSearch rerun=s;
    assert(!AmrMazePrepareRoute(&s,&walls,&map,&p,false,&straight,&path));
    assert(path.count==1 && path.points[0].y_m==second.y_m && path.points[0].x_m==second.x_m);
    NavPose end=follow(p,&path);
    AmrMazeArrive(&s,&walls);
    assert(s.depth==5 && s.stack[4]==12);
    printf("PASS EXP-034 paired stops y=%.3f/%.3f, actual y=%.3f/%.3f, DFS arrival only after motion\n",
           first.y_m,second.y_m,p.y_m,end.y_m);
    int x,y;
    assert(AmrMapWorldToCell(second.x_m,second.y_m,&x,&y));
    map.evidence[y*AMR_MAP_SIZE+x]=12;
    (void)AmrMazePrepareRoute(&rerun,&walls,&map,&p,false,&straight,&path);
    assert(!rerun.reserved);
    assert(path.count!=1 || path.points[0].x_m!=second.x_m || path.points[0].y_m!=second.y_m);
    load_map();
    s=branch();
    const NavPose approach={2.06f,1.725f,-1.70f};
    path=(NavPath){.count=1,.points={{3*(.001f*AMR_MAZE_CELL_MM),2*(.001f*AMR_MAZE_CELL_MM)}}};
    straight=(AmrMazeStraight){0};
    assert(AmrMazeRefreshStop(&s,&walls,&map,&approach,false,&straight,&path));
    assert(s.reserved && path.points[0].y_m>1.4f);
    puts("PASS revalidate second stop against new wall and refresh an approaching target");
}

static void check_scans(void)
{
    const NavPose p={0,0,0};
    const int index=56*AMR_MAP_SIZE+59;
    const unsigned byte=index/8, bit=1u<<(index%8);
    for (int scenario=0;scenario<=9;scenario++) {
        AmrMapReset(&map);
        AmrTurnProof proof={0};
        map.evidence[index]=12;
        for (int n=1;n<=3;n++) {
            AmrScan scan={0};
            for (unsigned i=0;i<AMR_SCAN_BINS;i++) scan.distance_mm[i]=900u;
            NavPose at=p;
            assert(AmrMapUpdate(&map,&scan,&at,false,0,0,0));
            map.turn_scan=scan;
            map.turn_tick=100u*n;
            if (scenario==1) map.maze_wall_mask[byte]|=bit;
            if (scenario==2) map.hit_mask[byte]|=bit;
            if (scenario==3) map.turn_scan.distance_mm[0]=0;
            if (scenario==4) map.turn_scan.distance_mm[0]=225;
            if (scenario==5 && n==2) map.turn_tick=100;
            if (scenario==6) map.free_mask[byte]&=~bit;
            if (scenario==7) map.turn_scan.distance_mm[0]=1;
            if (scenario==8) map.turn_scan.distance_mm[40]=130;
            if (scenario==9 && n==2) at.x_m+=.007f;
            bool changed=AmrPlanRecheckTurn(&map,&at,n*100u,&proof);
            assert(changed==(scenario==0 && n==3));
            assert(AmrPlanSpinClear(&map,(NavPoint){0,0},0)==changed);
            if (changed) {
                assert(AmrMapCell(&map,59,56)==AMR_CELL_UNKNOWN);
                assert(AmrPlanProofStillClear(&map,&p,n*100u,&proof));
                assert(!AmrPlanProofStillClear(&map,&p,n*100u+201u,&proof));
                map.turn_scan.distance_mm[1]=0;
                assert(!AmrPlanProofStillClear(&map,&p,n*100u,&proof));
            }
        }
    }
    puts("PASS three independent scans, no clearing of protected, hit, unobserved or stale cells");
}

int main(void)
{
    paired_corner();
    check_scans();
    return 0;
}
