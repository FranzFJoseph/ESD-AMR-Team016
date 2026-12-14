#ifndef AMR_CONFIG_H
#define AMR_CONFIG_H

#define AMR_MAZE_CELLS 5u
/* Measured wall-to-wall on 2026-12-09: left perpendicular 310 mm,
 * right 367 mm. The maze pitch follows that clear width. */
#define AMR_MAZE_CELL_MM 677
#define AMR_ORIGIN_START_TOLERANCE_M 0.15f

/* Maze coordinates count cell centres from the bottom-left cell. */
#ifndef AMR_EXIT_X_MM
#define AMR_EXIT_X_MM (2 * AMR_MAZE_CELL_MM)
#endif
#ifndef AMR_EXIT_Y_MM
#define AMR_EXIT_Y_MM (3 * AMR_MAZE_CELL_MM)
#endif

/* Raw chassis front from the stationary parallel-wall check on 2026-12-11. */
#ifndef PART2_LIDAR_FRONT_Q6
#define PART2_LIDAR_FRONT_Q6 (180u * 64u)
#endif

/* 2026-12-14: near-field avoidance removed at the request of the operator;
 * the guard no longer raises hazards, this value is kept for the parameter page only. */
#define AMR_LIDAR_NEAR_STOP_MM 0u

/* Cardboard at 210 mm read about 472 mm, and at 297 mm read about 564 mm.
 * Subtract that 265 mm offset once. A corrected return below 50 mm is inside
 * the C1 minimum and is not mapped, which also drops the old 300 mm ghosts. */
#define AMR_LIDAR_RANGE_BIAS_MM 265u
#define AMR_LIDAR_MIN_MAP_MM 50u

/* Quality 1–2 repeatedly produced unconfirmed short echoes in field captures. */
#define AMR_LIDAR_MIN_QUALITY 3u

/* Tail wiring sits in the scan plane. Returns within this range and within
 * ±50° of the rearward axis are the chassis, not a world obstacle. */
#define AMR_MAP_REAR_IGNORE_MM 400u
#define AMR_MAP_REAR_HALF_DEG 50u

/* Millimetres from the drive axle midpoint. Measure the outermost parts
 * including wheels and mounts. Approximate measurements on 2026-12-02. */
#define AMR_BODY_FORWARD_MM 66
#define AMR_BODY_REAR_MM 130
#define AMR_BODY_HALF_WIDTH_MM 99
/* 2026-12-14: chassis margin removed on request. */
#define AMR_BODY_MARGIN_MM 0
/* Positive towards the nose and towards the right wheel, respectively. */
#define AMR_LIDAR_FORWARD_MM 24
#define AMR_LIDAR_RIGHT_MM 0

#define AMR_LIDAR_CORRIDOR_LENGTH_MM 350
#define AMR_LIDAR_CORRIDOR_HALF_WIDTH_MM 200

/* Forward counts increase on TIM8 (left) and decrease on TIM3 (right).
 * Convert both wheel distances to positive forward. */
#ifndef PART2_ENCODER_L
#define PART2_ENCODER_L 1
#endif
#ifndef PART2_ENCODER_R
#define PART2_ENCODER_R (-1)
#endif

/* PC3 / ADC1_IN13 option. Enable only after measuring the four key levels.
 * Set each centre to its pressed 12-bit count and keep the windows disjoint. */
#ifndef AMR_ADC_KEYS
#define AMR_ADC_KEYS 0
#endif
#define AMR_ADC_KEY_START  600u
#define AMR_ADC_KEY_HOME  1250u
#define AMR_ADC_KEY_STOP  1900u
#define AMR_ADC_KEY_MODE  2550u
#define AMR_ADC_KEY_WINDOW 120u

#define AMR_WHEEL_LIMIT_MPS 0.25f
/* Manual motor cap above is unchanged. OT1/OT2 govern autonomous motion. */
#define AMR_AUTO_MIN_MM_S 120u
#define AMR_AUTO_MAX_MM_S 300u
/* OT1 on this car measured about 1..635 mV at the two physical stops.
 * Leave a small plateau at each end. OT2 retains its independent scale. */
#define AMR_OT1_LOW_MV 5u
#define AMR_OT1_HIGH_MV 625u
#if AMR_OT1_HIGH_MV <= AMR_OT1_LOW_MV || AMR_OT1_HIGH_MV > 3300u
#error "Invalid OT1 calibration range"
#endif
#define AMR_AUTO_MIN_DEG_S 60u
#define AMR_AUTO_MAX_DEG_S 85u
#define AMR_PWM_RISE_PER_S 2.0f

#define AMR_REVERSE_DISTANCE_MM 90
#define AMR_REVERSE_MARGIN_MM 0
#define AMR_REVERSE_SPEED_MPS 0.055f
#define AMR_REVERSE_TIMEOUT_US 3000000u

/* Restored 2026-12-11: the SSD1306 panel on the OLED carrier (I2C1 0x3C) was
 * compiled out for the last runs. The driver and the page renderer were never
 * removed, so bringing it back is a switch plus the key scan in main.c. */
#ifndef AMR_ENABLE_OLED
#define AMR_ENABLE_OLED 1
#endif

/* Live lidar braking and the encoder-stall abort are off. The planner still
 * avoids cells already marked occupied. Set either macro to 1 to restore it. */
#define AMR_ENABLE_LIDAR_ESTOP 0
#define AMR_ENABLE_ENCODER_STALL_STOP 0

#endif
