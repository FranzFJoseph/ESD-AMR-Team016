#ifndef AMR_MAZE_H
#define AMR_MAZE_H

#include "amr_config.h"
#include "amr_map.h"

#define AMR_MAZE_CELL_COUNT (AMR_MAZE_CELLS * AMR_MAZE_CELLS)
#define AMR_MAZE_EDGE_COUNT (2u * AMR_MAZE_CELLS * (AMR_MAZE_CELLS + 1u))
#define AMR_MAZE_STRAIGHT_CELLS 3u

typedef struct {
    uint8_t evidence[AMR_MAZE_EDGE_COUNT];
    uint64_t confirmed;
    uint64_t crossed;
} AmrMazeWalls;

typedef enum {
    AMR_MAZE_NO_STEP, AMR_MAZE_ADVANCE, AMR_MAZE_PARENT, AMR_MAZE_RECENTER,
} AmrMazeStep;

typedef struct {
    bool active, round_trip;
    uint8_t goal, depth, next;
    uint8_t stack[AMR_MAZE_CELL_COUNT];
    uint32_t visited;
    uint64_t blocked_edges; /* Occupancy-confirmed closures for this mission. */
    AmrMazeStep step;
    uint8_t clear_scans, blocked_scans;
    /* One provisional endpoint. A reservation never changes DFS progress. */
    bool reserved;
    uint8_t reserved_from, reserved_to;
    NavPoint reserved_stop;
} AmrMazeSearch;

typedef enum { AMR_MAZE_WAIT, AMR_MAZE_RETRY, AMR_MAZE_ABANDON, AMR_MAZE_SKIP_BLOCKED } AmrMazeRecovery;

typedef struct {
    int8_t current, next, wall_confirmed; /* -1 when unavailable or no edge is crossed. */
} AmrMazeSelection;

typedef struct {
    AmrMazeStep step;
    uint8_t cells[AMR_MAZE_STRAIGHT_CELLS];
    uint8_t count, passed;
} AmrMazeStraight;

#define AMR_EXIT_MAX_RETREATS 6u
/* Mid-maze recovery never commits a DFS step. */
const char *AmrMazeTurnRetreat(const AmrMazeSearch *search, const AmrMazeWalls *walls,
                               const AmrMap *map, const NavPose *pose, const NavPose *odom,
                               const NavReverseHistory *approach, const NavLidarStatus *scan,
                               uint32_t now, const NavPath *path);
/* Only the first parent from an actually reached exit can use this recovery. */
const char *AmrMazeExitRetreat(const AmrMazeSearch *search, const AmrMazeWalls *walls,
                               const AmrMap *map, const NavPose *pose, const NavPose *odom,
                               const NavReverseHistory *approach, const NavLidarStatus *scan,
                               uint32_t now, unsigned used);

/* Call once per newly painted sweep in an explicitly anchored maze frame. */
void AmrMazeObserveWalls(AmrMazeWalls *walls, AmrMap *map);
bool AmrMazeStart(AmrMazeSearch *search, NavPoint home, NavPoint goal);
/* Restored 2026-12-11: free exploration. Same depth-first search, but there is
 * no exit cell to walk to, so unvisited cells are ordered by heading alone and
 * the search ends only when the whole reachable maze has been visited. */
#define AMR_MAZE_GOAL_NONE 0xFFu
bool AmrMazeStartExplore(AmrMazeSearch *search, NavPoint home);
bool AmrMazeAtGoal(const AmrMazeSearch *search, bool returning);
bool AmrMazeSelect(AmrMazeSearch *search, const AmrMazeWalls *walls,
                    const NavPose *pose, bool returning);
bool AmrMazeStepHasWall(const AmrMazeSearch *search, const AmrMazeWalls *walls);
AmrMazeSelection AmrMazeSelectedEdge(const AmrMazeSearch *search, const AmrMazeWalls *walls);
bool AmrMazePlanStep(const AmrMazeSearch *search, const AmrMazeWalls *walls,
                      const AmrMap *map, const NavPose *pose, NavPath *path);
void AmrMazeArrive(AmrMazeSearch *search, AmrMazeWalls *walls);
/* Extend a direct route only through observed-clear, collinear DFS steps. */
void AmrMazeExtendStraight(AmrMazeStraight *straight, const AmrMazeSearch *search,
                           const AmrMazeWalls *walls, const AmrMap *map,
                           const NavPose *pose, bool returning, NavPath *path);
/* Commit intermediate cells from the controller's reached waypoint count.
 * The caller handles arrival at the route's final point. */
bool AmrMazeCommitStraight(AmrMazeStraight *straight, AmrMazeSearch *search,
                           AmrMazeWalls *walls, uint8_t reached);
/* Prepare the next DFS route, reserving turn room when available. Return
 * NULL on success or the diagnostic token for the failed route check. */
const char *AmrMazePrepareRoute(AmrMazeSearch *search, const AmrMazeWalls *walls,
                                const AmrMap *map, const NavPose *pose, bool returning,
                                AmrMazeStraight *straight, NavPath *path);
/* Update only an as-yet unreached final waypoint when new scans show a turn. */
bool AmrMazeRefreshStop(AmrMazeSearch *search, const AmrMazeWalls *walls,
                         const AmrMap *map, const NavPose *pose, bool returning,
                         const AmrMazeStraight *straight, NavPath *path);
void AmrMazeBeginRescan(AmrMazeSearch *search);
/* Call only for a distinct, stationary sweep accepted after the brake settled. */
AmrMazeRecovery AmrMazeRescan(AmrMazeSearch *search, const AmrMazeWalls *walls,
                              const AmrMap *map, const NavPose *pose, bool clear);
void AmrMazeAbandon(AmrMazeSearch *search, const NavPose *pose);

#endif
