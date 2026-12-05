/* ultra_api.h — the public, ABI-stable C API for the Ultrasonic-SLAM core.
 *
 * Callable from C or C++ (and the Arduino IDE, which compiles C++ for the ESP32).
 * The core is C++ internally but exposes this extern "C" surface (docs/09 §7).
 *
 * Lifecycle:   ultra_config_default() -> tweak -> ultra_begin() -> ultra_update() each tick.
 * Non-blocking: ultra_update() runs ONE tick and returns fast (docs/09 §8).
 */
#ifndef ULTRA_API_H
#define ULTRA_API_H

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

/* ── Pause / resume (chassis servicing hook) ────────────────────────────────────────
 * Allows chassis firmware to momentarily freeze the FSM for hardware servicing without
 * triggering an e-stop or losing FSM state. While paused:
 *   - ultra_update() commands set_velocity(0,0) every tick and returns immediately.
 *   - FSM state, map, heading, and odometry are preserved intact.
 *   - ultra_resume() returns the FSM to exactly the state it was in before pause.
 *
 * Intended use-cases (chassis decides when; API does not care why):
 *   - Gyro bias recalibration during a natural motion pause.
 *   - Any hardware settling that requires physical standstill.
 *
 * Pausing is NOT an e-stop: ultra_estop() overrides both. ultra_clear_estop() does NOT
 * automatically resume a paused session (both flags are independent). */
void ultra_pause(void);
void ultra_resume(void);
bool ultra_is_paused(void);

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

/* ── Navigation (mode ULTRA_MODE_NAV; docs/03, docs/18) ─────────────────────────
 * Load a map, place the car, then set a point-to-point target OR start a full-coverage
 * scan. ultra_update() drives the nav FSM while mode == NAV. All return false if not
 * begun / bad args. */
bool ultra_nav_load_map(const char *ascii);                 /* `?`/`.`/`#` rows */
bool ultra_nav_use_current_map(void);                       /* adopt the mapper's built grid */
bool ultra_nav_set_position(int32_t x, int32_t y, float map_yaw_rad);
bool ultra_nav_target_valid(int32_t x, int32_t y);         /* legal p2p target? (read-only) */
bool ultra_nav_set_target(int32_t x, int32_t y);            /* point-to-point   */
bool ultra_nav_start_scan(void);                            /* full coverage    */
bool ultra_nav_stop(void);                                  /* halt navigation  */
int  ultra_nav_take_event(void);                            /* 0 none, 1 arrived, 2 blocked */
/* Copy the current planned path into out_xy as (x,y) pairs (out_xy needs 2*max_pairs ints);
 * returns the number of cells written (0 if no active path). For the dashboard path overlay. */
int  ultra_nav_get_path(int32_t *out_xy, int max_pairs);
const char *ultra_nav_state_name(uint8_t state);            /* NavState -> text */

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ULTRA_API_H */
