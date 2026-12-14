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
/* Recheck the swept footprint from the live pose to the current waypoint. */
bool AmrPlanActiveSegmentClear(const AmrMap *map, const NavPose *pose, const NavPath *path,
                               uint16_t waypoint_index);
/* Check every remaining segment against occupied cells. */
bool AmrPlanPathClear(const AmrMap *map, const NavPose *pose,
                      const NavPath *path, uint16_t waypoint_index);
/* Body clearance for an in-place pivot and a stop-and-departure manoeuvre.
 * The allowance covers uncertainty in where the axle stops. */
bool AmrPlanSpinClear(const AmrMap *map, NavPoint point, float allowance_m);
typedef struct {
    NavPose pose;
    uint32_t scan, tick;
    uint16_t cells[12];
    uint8_t count, consecutive;
} AmrTurnProof;
/* Call only on distinct, accepted stationary sweeps after the drive has settled. */
bool AmrPlanRecheckTurn(AmrMap *map, const NavPose *pose, uint32_t now, AmrTurnProof *proof);
bool AmrPlanLiveTurnSafe(const AmrMap *map, uint32_t now);
bool AmrPlanProofStillClear(const AmrMap *map, const NavPose *pose, uint32_t now,
                            const AmrTurnProof *proof);
bool AmrPlanMotionClear(const AmrMap *map, const NavPose *pose, NavMotion motion);
const char *AmrPlanStartRejection(const AmrMap *map, const NavLidarStatus *scan,
                                   const NavPose *pose, const NavPath *path, float track_m);
bool AmrPlanManeuverClear(const AmrMap *map, const NavPose *pose, NavPoint goal, float allowance_m);
/* A bounded straight retreat can clear an existing front overlap. It may
 * enter only a rear sweep with no occupied cells. Admission requires the
 * end pose to recover ordinary planning clearance. */
bool AmrPlanReverseClear(const AmrMap *map, const NavPose *pose, float distance_m, bool require_escape);
/* Cells the polyline actually enters. Near a wall is not a block. */
uint16_t AmrPlanOccupiedPrefix(const AmrMap *map, const NavPose *pose, const NavPath *path,
                               uint16_t waypoint_index);

#endif
