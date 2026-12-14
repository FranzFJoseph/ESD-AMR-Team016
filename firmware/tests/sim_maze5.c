#include "amr_plan.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

/* 5x5 spiral. Every cell is visited once, and walls block every shortcut,
 * so the efficient route is this corridor and it turns at each corner. */
static const int spiral[][2] = {
    {0, 0}, {1, 0}, {2, 0}, {3, 0}, {4, 0},
    {4, 1}, {4, 2}, {4, 3}, {4, 4},
    {3, 4}, {2, 4}, {1, 4}, {0, 4},
    {0, 3}, {0, 2}, {0, 1},
    {1, 1}, {2, 1}, {3, 1},
    {3, 2}, {3, 3},
    {2, 3}, {1, 3},
    {1, 2}, {2, 2},
};

#define SPIRAL_CELLS (sizeof spiral / sizeof spiral[0])
#define PITCH_M 0.677f

static AmrMap map;
static int open_cell[5][5];

static int maze_index(float metres)
{
    return (int)floorf((metres + 0.5f * PITCH_M) / PITCH_M);
}

static void build_maze(void)
{
    AmrMapReset(&map);
    for (unsigned i = 0; i < SPIRAL_CELLS; ++i) {
        open_cell[spiral[i][1]][spiral[i][0]] = 1;
    }
    for (int y = 0; y < AMR_MAP_SIZE; ++y) {
        for (int x = 0; x < AMR_MAP_SIZE; ++x) {
            const NavPoint centre = AmrMapCellCenter(x, y);
            const int mx = maze_index(centre.x_m);
            const int my = maze_index(centre.y_m);
            const int inside = mx >= 0 && my >= 0 && mx < 5 && my < 5 && open_cell[my][mx];
            map.evidence[y * AMR_MAP_SIZE + x] = inside ? -8 : 8;
        }
    }
}

static int count_turns(const NavPose *start, const NavPath *path)
{
    int turns = 0;
    float previous = 0.0f;
    int have_previous = 0;
    NavPoint from = {start->x_m, start->y_m};
    for (unsigned i = 0; i < path->count; ++i) {
        const float dx = path->points[i].x_m - from.x_m;
        const float dy = path->points[i].y_m - from.y_m;
        if (hypotf(dx, dy) < 0.05f) {
            from = path->points[i];
            continue;
        }
        const float heading = atan2f(dy, dx);
        if (have_previous && fabsf(remainderf(heading - previous, 6.28318530718f)) > 0.5f) {
            ++turns;
        }
        previous = heading;
        have_previous = 1;
        from = path->points[i];
    }
    return turns;
}

int main(void)
{
    int seen[5][5] = {0};
    for (unsigned i = 0; i < SPIRAL_CELLS; ++i) {
        if (spiral[i][0] < 0 || spiral[i][0] > 4 || spiral[i][1] < 0 || spiral[i][1] > 4 ||
            seen[spiral[i][1]][spiral[i][0]]) {
            fprintf(stderr, "spiral cell repeated or out of range\n");
            return 1;
        }
        seen[spiral[i][1]][spiral[i][0]] = 1;
        if (i > 0) {
            const int dx = abs(spiral[i][0] - spiral[i - 1][0]);
            const int dy = abs(spiral[i][1] - spiral[i - 1][1]);
            if (dx + dy != 1) {
                fprintf(stderr, "spiral step %u is not a neighbour\n", i);
                return 1;
            }
        }
    }

    build_maze();
    const NavPose start = {0.0f, 0.0f, NAV_INITIAL_YAW_RAD};
    const NavPoint goal = {2.0f * PITCH_M, 2.0f * PITCH_M};
    NavPath path = {0};
    const AmrPlanResult result = AmrPlanRoute(&map, &start, goal, false, NULL, 0, &path);
    printf("plan %d  waypoints %u\n", (int)result, (unsigned)path.count);
    if (result != AMR_PLAN_GOAL) return 1;

    NavPoint from = {start.x_m, start.y_m};
    float length = 0.0f;
    printf("start (%.3f, %.3f)\n", start.x_m, start.y_m);
    for (unsigned i = 0; i < path.count; ++i) {
        length += hypotf(path.points[i].x_m - from.x_m, path.points[i].y_m - from.y_m);
        printf("  %u  (%.3f, %.3f)\n", i, path.points[i].x_m, path.points[i].y_m);
        from = path.points[i];
    }
    const float ideal = (SPIRAL_CELLS - 1u) * PITCH_M;
    printf("length %.3f m   corridor centreline %.3f m   extra %.0f%%\n",
           length, ideal, 100.0f * (length / ideal - 1.0f));
    printf("turns %d\n", count_turns(&start, &path));
    printf("goal hit %d\n",
           hypotf(path.points[path.count - 1u].x_m - goal.x_m,
                  path.points[path.count - 1u].y_m - goal.y_m) < 0.02f);
    return 0;
}
