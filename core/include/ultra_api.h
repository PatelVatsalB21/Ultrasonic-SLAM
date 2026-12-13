/* ultra_api.h — the public, ABI-stable C API for the Ultrasonic-SLAM core.
 *
 * Callable from C or C++ (and the Arduino IDE, which compiles C++ for the ESP32).
 * The core is C++ internally but exposes this extern "C" surface (docs/09 §7).
 *
 * Lifecycle:   ultra_config_default() -> tweak -> ultra_begin() -> ultra_update() each tick.
 * Non-blocking: ultra_update() runs ONE tick and returns fast (docs/09 §8).
 *
 * Instance model: This C API operates on a single global SLAM instance per process
 * (ideal for single-robot MCU firmware and one-robot-per-process ROS 2 nodes).
 */
#ifndef ULTRA_API_H
#define ULTRA_API_H

#define ULTRA_SLAM_VERSION_MAJOR 0
#define ULTRA_SLAM_VERSION_MINOR 1
#define ULTRA_SLAM_VERSION_PATCH 0
#define ULTRA_SLAM_VERSION_STR   "0.1.0"

#include "ultra_config.h"
#include "ultra_hal.h"
#include "ultra_status.h"
#include "ultra_types.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Fill cfg with the current sim-derived defaults (a safe starting point; re-tune on
 * hardware via the calibration page). Returns false if cfg is NULL. */
bool ultra_config_default(ultra_config_t *cfg);

/* Phase 1 — lightweight init (no large allocations).
 * Stores cfg and hal; the core is now "begun" and ultra_update() / ultra_set_mode() are
 * valid. map_size from cfg is remembered for the default alloc size; no buffers are
 * allocated here. Returns false if cfg or hal is NULL.
 *
 * Lifecycle (deferred alloc):
 *   ultra_config_default() -> tweak -> ultra_begin()    <-- lightweight, WiFi-safe
 *       -> ultra_map_alloc(map_size)                    <-- call before map_start
 *           -> ultra_update() each tick (mapping)
 *       -> ultra_map_free()                             <-- call on map_stop
 *       -> ultra_nav_load_map() / ultra_nav_use_current_map()  <-- auto-allocs nav
 *           -> ultra_update() each tick (navigation)
 *       -> ultra_nav_free()                             <-- call on nav_stop
 */
bool ultra_begin(const ultra_config_t *cfg, const ultra_hal_t *hal);

/* Phase 2a — allocate mapper grid + explore scratch for map_size × map_size.
 * Frees any previously allocated mapper buffers first.  Re-initialises the mapper core.
 * Returns false if already in an active mapping session or malloc fails.
 * Must be called BEFORE ultra_set_mode(MAP_OFFLINE). */
bool ultra_map_alloc(uint16_t map_size);

/* Free the mapper grid + explore scratch and stop the mapper FSM.
 * Safe to call even if not allocated. */
void ultra_map_free(void);

/* Free the nav grid + nav scratch and stop the nav FSM.
 * Safe to call even if not allocated. */
void ultra_nav_free(void);

/* Advance exactly one state-machine tick. Non-blocking. Call at ~ULTRA_TIMER_MS cadence. */
void ultra_update(void);

/* Switch run mode (IDLE / MAP_OFFLINE / MAP_HYBRID / NAV). */
void ultra_set_mode(ultra_mode_t mode);

/* Latch / clear emergency stop (halts all motion; docs/14 §3.3). */
void ultra_estop(void);
void ultra_clear_estop(void);

/* ── Cooperative Pause / Resume (chassis servicing & multi-sensor hook) ─────────
 * Allows chassis firmware or external consumers (multi-sensor payloads, gyro recalibration)
 * to request the mapping or navigation FSM to safely park at the next atomic block or turn
 * boundary.
 *
 * Workflow:
 *   1. Consumer calls ultra_request_pause().
 *   2. FSM finishes its current single block or in-place turn, commands {0,0}, and enters PAUSED.
 *   3. Consumer detects ultra_is_paused() == true (or reads status.state == PAUSED).
 *   4. Consumer performs its stationary task (gyro recal, camera snapshot, lidar sweep, etc.).
 *   5. Consumer calls ultra_resume() to continue the mission with zero odometry loss.
 *
 * Pausing is NOT an e-stop: ultra_estop() overrides both. ultra_clear_estop() does NOT
 * automatically resume a paused session (both flags are independent). */
void ultra_request_pause(void);
void ultra_pause(void);  /* alias for ultra_request_pause */
void ultra_resume(void);
bool ultra_is_paused(void);
bool ultra_is_pause_requested(void);

/* Fill out the current status snapshot (returns false if not begun / out is NULL). */
bool ultra_get_status(ultra_status_t *out);

/* Read the live config (returns false if not begun / out is NULL). */
bool ultra_get_config(ultra_config_t *out);

/* Live-apply tunable config (calibration). Keeps buffers + FSM state; map_size change is
 * ignored (would need a re-begin). Returns false if not begun / cfg is NULL. */
bool ultra_apply_config(const ultra_config_t *cfg);

/* Borrow the packed grid for rendering/upload. Returns a pointer to the internal
 * 2-bit-packed buffer (4 cells/byte) and writes its dims; valid until the next
 * ultra_update(). Returns NULL if not begun. (Packing layout documented in the .c.) */
const uint8_t *ultra_get_grid_packed(uint16_t *w, uint16_t *h);

/* Human-readable name for a status.state value (for logs / the web UI). */
const char *ultra_state_name(uint8_t state);

/* ── HYBRID mapping (mode MAP_HYBRID; docs/19) ──────────────────────────────────
 * Re-initialise the mapper on a bounded band (band_cols × 3) and begin a hybrid session:
 * evicted rows are streamed via hal->map_chunk and paced by hal->hybrid_can_send (both must be
 * set). band_cols must exceed the room's per-row X-span (size it from free RAM); if the sweep
 * ever needs a horizontal scroll the session flags "too wide" and ultra_update halts + logs
 * (v1 does not corrupt — docs/19 §5). Returns false if not begun / band_cols==0 / alloc fails. */
bool ultra_hybrid_begin(uint16_t band_cols);

/* True once the sweep exceeded band_cols (room too wide for this device in v1). */
bool ultra_hybrid_too_wide(void);

/* Chunks flushed so far this session (diagnostics). */
uint32_t ultra_hybrid_chunks(void);

/* Hybrid EXPLORE_UNKNOWN external-planner hooks (browser/server plans frontier paths). */
bool ultra_hybrid_explore_needs_plan(int32_t *out_gx, int32_t *out_gy,
                                     int32_t *out_start_dir, float *out_front_m);
bool ultra_hybrid_set_explore_path(const int32_t *gx_gy_pairs, int count);
void ultra_hybrid_set_explore_done(void);

/* ── Navigation (mode ULTRA_MODE_NAV; docs/03, docs/18) ─────────────────────────
 * Load a map, place the car, then set a point-to-point target OR start a full-coverage
 * scan. ultra_update() drives the nav FSM while mode == NAV. All return false if not
 * begun / bad args. */
bool ultra_nav_load_map(const char *ascii);                 /* `?`/`.`/`#` rows */
bool ultra_nav_use_current_map(void);                       /* adopt the mapper's built grid */
/* Hybrid navigation: car holds only a (2*win_r+1)^2 local sliding window; browser holds
 * the global (global_w x global_h) map and generates/replans waypoint trajectories. */
bool ultra_nav_hybrid_begin(uint16_t global_w, uint16_t global_h, uint16_t win_r);
bool ultra_nav_is_hybrid(void);
bool ultra_nav_hybrid_needs_window(int32_t *out_cx, int32_t *out_cy, int32_t *out_r);
void ultra_nav_hybrid_set_window(int32_t cx, int32_t cy, int32_t r, const uint8_t *cells);
bool ultra_nav_hybrid_needs_plan(int32_t *out_mode, int32_t *out_cx, int32_t *out_cy,
                                 int32_t *out_tx, int32_t *out_ty);
bool ultra_nav_hybrid_set_path(const int32_t *xy_pairs, int count, int32_t tx, int32_t ty);
void ultra_nav_hybrid_set_scan_done(void);
void ultra_nav_hybrid_set_blocked(void);
bool ultra_nav_hybrid_take_cell_update(int32_t *out_x, int32_t *out_y, uint8_t *out_val);
bool ultra_nav_set_position(int32_t x, int32_t y, float map_yaw_rad);
bool ultra_nav_target_valid(int32_t x, int32_t y);         /* legal p2p target? (read-only) */
bool ultra_nav_set_target(int32_t x, int32_t y);            /* point-to-point   */
bool ultra_nav_start_scan(void);                            /* full coverage    */
bool ultra_nav_stop(void);                                  /* halt navigation  */
float ultra_nav_map_yaw_rad(void);                          /* current yaw in map frame */
int  ultra_nav_take_event(void);                            /* 0 none, 1 arrived, 2 blocked */
/* Copy the current planned path into out_xy as (x,y) pairs (out_xy needs 2*max_pairs ints);
 * returns the number of cells written (0 if no active path). For the dashboard path overlay. */
int  ultra_nav_get_path(int32_t *out_xy, int max_pairs);
const char *ultra_nav_state_name(uint8_t state);            /* NavState -> text */

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ULTRA_API_H */
