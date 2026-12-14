#ifndef AMR_PLAN_H
#define AMR_PLAN_H

#include "amr_config.h"
#include "amr_map.h"

/* Driving clearance. The in-place spin circle stays the rear corner plus
 * margin (189 mm) and is not used for the route. Planning uses the body
 * half-width alone, so the corridor centre stays inside the footprint.
 * The route stays on that centreline toward the goal. A blocked axis
 * steps into the nearest unknown cell before a known detour. */
#define AMR_PLAN_CLEARANCE_MM AMR_BODY_HALF_WIDTH_MM

typedef enum {
    AMR_PLAN_NONE = 0,
    AMR_PLAN_FRONTIER,
    AMR_PLAN_GOAL
} AmrPlanResult;

typedef struct {
    uint16_t cell;
    uint8_t direction; /* 0: +x, 1: -x, 2: +y, 3: -y */
} AmrPlanBlockedStep;

/* Planner scratch storage belongs to the task that owns the map. */
AmrPlanResult AmrPlanRoute(const AmrMap *map, const NavPose *pose, NavPoint goal,
                           bool allow_frontiers, const NavPoint *rejected,
                           uint8_t rejected_count, NavPath *path);
AmrPlanResult AmrPlanRouteAvoiding(const AmrMap *map, const NavPose *pose, NavPoint goal,
                                   bool allow_frontiers, const NavPoint *rejected,
                                   uint8_t rejected_count, const AmrPlanBlockedStep *blocked,
                                   uint8_t blocked_count, NavPath *path);

/* Directed cell crossings in the remaining polyline, with x first at a corner. */
bool AmrPlanFirstStep(const NavPose *pose, const NavPath *path, uint16_t waypoint_index,
                       AmrPlanBlockedStep *step);
bool AmrPlanPathAvoids(const NavPose *pose, const NavPath *path, uint16_t waypoint_index,
                        const AmrPlanBlockedStep *blocked, uint8_t blocked_count);

/* Return the exclusive end of the clear prefix, starting at waypoint_index.
 * With require_observed, all centreline cells must also be observed free. */
uint16_t AmrPlanClearPrefix(const AmrMap *map, const NavPose *pose, const NavPath *path,
                            uint16_t waypoint_index, bool require_observed);
/* Check every remaining segment against occupied cells. */
bool AmrPlanPathClear(const AmrMap *map, const NavPose *pose,
                      const NavPath *path, uint16_t waypoint_index);
/* Cells the polyline actually enters. Near a wall is not a block. */
uint16_t AmrPlanOccupiedPrefix(const AmrMap *map, const NavPose *pose, const NavPath *path,
                               uint16_t waypoint_index);

#endif
