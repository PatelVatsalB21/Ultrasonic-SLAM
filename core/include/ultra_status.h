/* ultra_status.h — the per-tick snapshot the web/debug layer reads.
 *
 * Replaces the sim's mapper_status.json / nav_status.json file writes (docs/15 §3A).
 * The adapter serialises this struct to the WebSocket `status` message (docs/14 §4.2).
 * Pure data; no allocation.
 */
#ifndef ULTRA_STATUS_H
#define ULTRA_STATUS_H

#include "ultra_types.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ultra_status_s {
  ultra_mode_t mode;
  uint8_t state;          /* core state-machine state (see ultra_state_name()) */
  bool estopped;

  /* Pose (grid + heading) */
  int32_t cell_x;
  int32_t cell_y;
  float heading_rad;
  float heading_deg;

  /* Telemetry mirror (what the calibration page shows live — docs/14 §6.3) */
  float us_m[US_COUNT];   /* the five reduced sensor distances */
  float yaw_rad;
  float odom_m;
  float cmd_lin;
  float cmd_ang;

  /* Effective thresholds currently applied (docs/14 §6.3) */
  float eff_min_safe_front;
  float eff_min_safe_side;
  float eff_brake;

  /* Map */
  uint16_t map_w;
  uint16_t map_h;
  uint32_t blocks_mapped;
  bool map_full;
  bool flush_in_flight;

  /* Nav */
  bool nav_active;
  bool nav_arrived;
  bool nav_replanning;
  uint32_t nav_path_len;
} ultra_status_t;

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ULTRA_STATUS_H */
