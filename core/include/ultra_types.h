/* ultra_types.h — shared enums, IDs, and sentinel constants for the Ultrasonic-SLAM
 * embedded core. Pure declarations; safe to include from C or C++.
 *
 * See docs/09 §4 (sensor contract), docs/01 (sensor roles), docs/00 (cell legend).
 */
#ifndef ULTRA_TYPES_H
#define ULTRA_TYPES_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── Tick rate (architectural constant, NOT tunable) ───────────────────────────
 * The core advances one state-machine step per tick; the sim runs at 20 Hz.
 * Matches TIMER_MS=50 in ultra_mapper.hpp. */
#define ULTRA_TIMER_MS 50

/* ── Logical ultrasonic sensors (all 5 mandatory — docs/09 §12.1) ──────────────
 * The user maps these roles onto physical sensors. The two diagonals are required
 * for corner detection; there is NO degraded <5-sensor mode. */
typedef enum {
  US_FRONT = 0,       /* 0deg   — wall/obstacle ahead            */
  US_FRONT_LEFT = 1,  /* +45deg — diagonal corner detect (left)  */
  US_FRONT_RIGHT = 2, /* -45deg — diagonal corner detect (right) */
  US_LEFT = 3,        /* +90deg — left side wall / open gap      */
  US_RIGHT = 4,       /* -90deg — right side wall / open gap     */
  US_COUNT = 5
} ultra_sensor_id_t;

/* ── Ultrasonic range sentinels (the medianRange() contract — docs/09 §4.3) ─────
 * The HAL's read_distance_m() MUST honour these so the core reasons correctly:
 *   - nothing in range / open space      -> return ULTRA_RANGE_OPEN_M (10.0)
 *   - wall clip / below min sensor range -> return ULTRA_RANGE_WALL_M (0.01)
 *   - otherwise the metric distance in metres.
 * ULTRA_RANGE_MIN_VALID_M is the >=-threshold below which a reading is a wall clip. */
#define ULTRA_RANGE_OPEN_M 1.0f
#define ULTRA_RANGE_WALL_M 0.01f
#define ULTRA_RANGE_MIN_VALID_M 0.02f

/* ── Grid cell values (identical to the sim — docs/00) ─────────────────────────
 * 0=unknown, 1=free, 2=wall. (3=path is a render-only value used by the web layer,
 * never stored in the core grid.) */
typedef enum {
  CELL_UNKNOWN = 0,
  CELL_FREE = 1,
  CELL_WALL = 2
} ultra_cell_t;

/* ── Grid cardinal directions (matches DIR_* in ultra_mapper.hpp) ──────────────*/
typedef enum {
  DIR_TOP = 0,
  DIR_RIGHT = 1,
  DIR_DOWN = 2,
  DIR_LEFT = 3
} ultra_dir_t;

/* ── Top-level run mode (set by the user / web UI — docs/14 §4.1) ──────────────*/
typedef enum {
  ULTRA_MODE_IDLE = 0,
  ULTRA_MODE_MAP_OFFLINE = 1, /* map bounded by on-device arena, stop when full   */
  ULTRA_MODE_MAP_HYBRID = 2,  /* flush minimap chunks to server, continue mapping */
  ULTRA_MODE_NAV = 3          /* navigate a loaded map                            */
} ultra_mode_t;

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ULTRA_TYPES_H */
