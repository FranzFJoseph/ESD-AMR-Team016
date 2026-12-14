#ifndef EBU6470U_AMR_MAP_H
#define EBU6470U_AMR_MAP_H

#include "nav.h"

#define AMR_MAP_SIZE 112
#define AMR_MAP_CELLS (AMR_MAP_SIZE * AMR_MAP_SIZE)
#define AMR_CELL_MM 70
#define AMR_CELL_M (0.001f * AMR_CELL_MM)
#define AMR_MAP_ORIGIN_M (-(0.5f * AMR_MAP_SIZE + 0.5f) * AMR_CELL_M)
#define AMR_MAP_LIMIT_M (AMR_MAP_ORIGIN_M + AMR_MAP_SIZE * AMR_CELL_M)
#define AMR_SCAN_BINS 144
#define AMR_ICP_POINTS (AMR_SCAN_BINS / 2)
#define AMR_MAP_MASK_BYTES ((AMR_MAP_CELLS + 7) / 8)

typedef struct {
    /* The bin centre is i * 2.5 degrees left of the chassis front. Zero is invalid. */
    uint16_t distance_mm[AMR_SCAN_BINS];
} AmrScan;

typedef enum {
    AMR_CELL_UNKNOWN,
    AMR_CELL_FREE,
    AMR_CELL_OCCUPIED,
} AmrCell;

typedef struct {
    NavPoint point;
    NavPoint normal;
} AmrIcpPoint;

typedef struct {
    int8_t evidence[AMR_MAP_CELLS];
    uint32_t scans;
    uint32_t icp_accepted;
    float icp_translation_m;
    float icp_rotation_rad;
    float icp_residual_m;
    bool heading_anchored; /* Translation on straight runs, yaw only on corroborated pivots. */
    /* Scratch buffers and the previous scan are local to the map owner task. */
    uint8_t free_mask[AMR_MAP_MASK_BYTES];
    uint8_t near_hit_free_mask[AMR_MAP_MASK_BYTES];
    uint8_t hit_mask[AMR_MAP_MASK_BYTES];
    uint8_t maze_wall_mask[AMR_MAP_MASK_BYTES];
    /* Shortest accepted return in each bin, separate from centre-ray mapping. */
    AmrScan turn_scan;
    uint32_t turn_tick;
    AmrIcpPoint reference[AMR_ICP_POINTS];
    uint8_t reference_count;
    NavPose reference_pose;
} AmrMap;

void AmrMapReset(AmrMap *map);
/* The pose supplied is the odometry prediction at the middle of the scan.
 * The travel arguments are the axle motion from the start of that revolution
 * to its end, expressed in the map frame. A moving chassis can receive a gated ICP correction.
 * An anchored pivot also solves yaw against the walls already mapped, and a
 * sweep that still misses those walls is left unpainted. Stationary
 * scans still update the map and the reference, but do not move the pose. */
bool AmrMapUpdate(AmrMap *map, const AmrScan *scan, NavPose *pose, bool moving,
                  float x_travel_m, float y_travel_m, float yaw_travel_rad);

/* Commit the very same midpoint pose used for scan integration. Travel and
 * midpoint are in raw odometry coordinates. A rejected scan changes no transform. */
bool AmrMapUpdateOdom(AmrMap *map, const AmrScan *scan, NavPose odom, NavTransform *transform,
                      bool moving, float dx, float dy, float turn);

bool AmrMapWorldToCell(float x_m, float y_m, int *x, int *y);
NavPoint AmrMapCellCenter(int x, int y);
/* A position outside the finite map is occupied for planning purposes. */
AmrCell AmrMapCell(const AmrMap *map, int x, int y);

#endif
