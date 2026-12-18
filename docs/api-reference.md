# Application Note & C API Reference

This Application Note explains how to integrate **Ultrasonic-SLAM** into your own firmware or simulation using the **5 public C headers** in [`core/include/`](../core/include):

1. [`ultra_api.h`](../core/include/ultra_api.h) — Public lifecycle, mode, pause/estop, mapping, and navigation functions (`extern "C"`).
2. [`ultra_config.h`](../core/include/ultra_config.h) — Tunable geometry, motion, drift, and planner parameters ([full field guide → **Config Reference**](config-reference.md)).
3. [`ultra_hal.h`](../core/include/ultra_hal.h) — Hardware Abstraction Layer callbacks you implement for your sensors & drivetrain.
4. [`ultra_status.h`](../core/include/ultra_status.h) — Per-tick snapshot struct for telemetry, UI dashboards, and diagnostics.
5. [`ultra_types.h`](../core/include/ultra_types.h) — Shared enums, sensor IDs, grid cell values, and sentinel constants.

> **Versioning & Instance Model:** `ultra_api.h` defines `ULTRA_SLAM_VERSION_MAJOR` (`0`), `ULTRA_SLAM_VERSION_MINOR` (`1`), `ULTRA_SLAM_VERSION_PATCH` (`0`), and `ULTRA_SLAM_VERSION_STR` (`"0.1.0"`). The API manages **one global SLAM instance per process** (ideal for single-robot MCU firmware or one-robot-per-process ROS 2 nodes).

---

## 1. End-to-End Application Note (Step-by-Step Usage)

### Step 1 — Initialize Config & HAL (`ultra_begin`)
Call `ultra_config_default(&cfg)` first, override chassis dimensions and calibration, populate `ultra_hal_t`, and call `ultra_begin(&cfg, &hal)`. `ultra_begin()` allocates **no large buffers**—safe to run before Wi-Fi/networking starts.

```c
#include "ultra_api.h"

ultra_config_t cfg;
ultra_config_default(&cfg);
cfg.car_width_m     = 0.26f;
cfg.car_length_m    = 0.30f;
cfg.wheel_base_m    = 0.24f;
cfg.oneblock_dist_m = 0.30f;
cfg.map_size        = 40;      // 40x40 grid (Offline mode)

ultra_hal_t hal = {0};
hal.read_distance_m = my_read_us_m;
hal.read_yaw_rad    = my_read_yaw_rad;
hal.read_odom_m     = my_read_odom_m;
hal.set_velocity    = my_set_velocity;
hal.log_line        = my_log_line; // optional (NULL allowed)

if (!ultra_begin(&cfg, &hal)) {
  // Invalid pointer
}
```

### Step 2 — Allocate & Run Offline Mapping (or Hybrid Streaming)
- **Offline mode:** Call `ultra_map_alloc(cfg.map_size)` then `ultra_set_mode(ULTRA_MODE_MAP_OFFLINE)`.
- **Hybrid mode:** Ensure `hal.map_chunk` and `hal.hybrid_can_send` are set, call `ultra_hybrid_begin(band_cols)` then `ultra_set_mode(ULTRA_MODE_MAP_HYBRID)`.

### Step 3 — Tick Deterministically at 20 Hz (`ULTRA_TIMER_MS = 50 ms`)
Call `ultra_update()` once every `50 ms`. It reads your HAL callbacks, advances one FSM tick, and invokes `hal.set_velocity(lin, ang)`.

```c
if (now_ms - last_tick_ms >= ULTRA_TIMER_MS) {
  last_tick_ms += ULTRA_TIMER_MS;
  ultra_update();

  ultra_status_t st;
  if (ultra_get_status(&st)) {
    // Inspect st.state, st.cell_x, st.cell_y, st.blocks_mapped, etc.
  }
}
```

### Step 4 — Transition to Navigation (`ULTRA_MODE_NAV`)
1. Free mapper memory if done (`ultra_map_free()`), or adopt the mapped grid in-place first (`ultra_nav_use_current_map()`), or load a saved ASCII map (`ultra_nav_load_map(ascii)`).
2. Set the robot's pose in map coordinates: `ultra_nav_set_position(x, y, map_yaw_rad)`.
3. Switch mode: `ultra_set_mode(ULTRA_MODE_NAV)`.
4. Command either point-to-point (`ultra_nav_set_target(tx, ty)`) or full coverage (`ultra_nav_start_scan()`).
5. Poll `ultra_nav_take_event()` each tick (`1` = arrived, `2` = blocked). Call `ultra_nav_free()` when finished.

---

## 2. `ultra_types.h` — Enums, Sentinels & Constants

| Symbol | Values / Definition | Meaning & Usage |
| --- | --- | --- |
| `ULTRA_TIMER_MS` | `50` | Fixed tick period in ms (**20 Hz**). All timing/settle/timeout counters assume 50 ms ticks. |
| `ultra_sensor_id_t` | `US_FRONT=0`, `US_FRONT_LEFT=1`, `US_FRONT_RIGHT=2`, `US_LEFT=3`, `US_RIGHT=4`, `US_COUNT=5` | Logical sensor indices passed to `hal.read_distance_m(sensor)` (`0°`, `+45°`, `-45°`, `+90°`, `-90°`). All 5 are required. |
| `ULTRA_RANGE_OPEN_M` | `1.0f` | Sentinel returned by `read_distance_m()` when no obstacle is within range / open space. |
| `ULTRA_RANGE_WALL_M` | `0.01f` | Sentinel returned when reading is below minimum valid sensor range (wall clip). |
| `ULTRA_RANGE_MIN_VALID_M` | `0.02f` | Minimum valid metric distance threshold (`< 0.02 m` treated as wall clip). |
| `ultra_cell_t` | `CELL_UNKNOWN=0`, `CELL_FREE=1`, `CELL_WALL=2` | 2-bit occupancy grid cell encoding (`?` / `.` / `#`). |
| `ultra_dir_t` | `DIR_TOP=0`, `DIR_RIGHT=1`, `DIR_DOWN=2`, `DIR_LEFT=3` | Cardinal grid directions used internally by mapper/nav lattice. |
| `ultra_mode_t` | `ULTRA_MODE_IDLE=0`, `ULTRA_MODE_MAP_OFFLINE=1`, `ULTRA_MODE_MAP_HYBRID=2`, `ULTRA_MODE_NAV=3` | Top-level operating mode passed to `ultra_set_mode()`. |

---

## 3. `ultra_hal.h` — Hardware Abstraction Callbacks (`ultra_hal_t`)

| Field | Signature | Required? | Units, Format & Contract |
| --- | --- | --- | --- |
| `read_distance_m` | `float (*)(void *user, ultra_sensor_id_t)` | **Yes** | Non-blocking cached range in **metres**. Must honor `ULTRA_RANGE_OPEN_M` / `ULTRA_RANGE_WALL_M`. Never block on `pulseIn()`. |
| `read_yaw_rad` | `float (*)(void *user)` | **Yes** | Fused heading in **radians**, normalized to `(-π, π]`, **CCW positive** (REP-103). |
| `read_odom_m` | `float (*)(void *user)` | **Yes** | **Signed** accumulated forward distance in **metres** since power-on (increases forward, decreases in reverse). Core diffs consecutive ticks to get `ds`. |
| `set_velocity` | `void (*)(void *user, float lin, float ang)` | **Yes** | Motion command sink: `lin` in **m/s**, `ang` in **rad/s** (CCW+). Called once per `ultra_update()`. |
| `log_line` | `void (*)(void *user, const char *line)` | Optional (`NULL`) | Non-blocking, non-allocating sink for pre-formatted null-terminated diagnostic strings. |
| `map_chunk` | `void (*)(void *user, int32_t gx, int32_t gy, bool horiz, int32_t n, const uint8_t *vals)` | Hybrid Map | Called when a band line is evicted in `ULTRA_MODE_MAP_HYBRID`. `(gx, gy)` is start cell; `horiz=true` means `n` cells along `+X`, else `+Y`; `vals` holds `0/1/2`. |
| `hybrid_can_send` | `bool (*)(void *user)` | Hybrid Map | Back-pressure gate: return `false` when transport queue is full or disconnected; mapper pauses cleanly without losing cells. |
| `region_fetch` | `bool (*)(void *user, int32_t gx, int32_t gy, bool horiz, int32_t n, uint8_t *out)` | Optional | Enables re-entry into previously evicted regions during Hybrid mapping. Fill `out[n]` with `0/1/2` and return `true` when ready (`false` pauses & retries). |
| `user` | `void *` | Optional (`NULL`) | Opaque user context pointer passed as the first argument to every HAL callback above (eliminates global pointers in C++ adapters). |

---

## 4. `ultra_status.h` — Status Snapshot (`ultra_status_t`)

Call `ultra_get_status(&out)` after `ultra_begin()` to inspect live state. `ultra_get_status()` zeros `out` first, then populates the active core fields:

| Field | Type | Format / Units | When Populated & Meaning |
| --- | --- | --- | --- |
| `mode` | `ultra_mode_t` | Enum (`0..3`) | Always populated after `ultra_begin()`. Current active mode (`IDLE`, `MAP_OFFLINE`, `MAP_HYBRID`, `NAV`). |
| `state` | `uint8_t` | FSM enum value | Always populated. `NavState` when `mode == ULTRA_MODE_NAV` (convert via `ultra_nav_state_name()`); otherwise `MapperState` (convert via `ultra_state_name()`). |
| `estopped` | `bool` | `true` / `false` | Always populated. `true` while `ultra_estop()` is latched. |
| `cell_x`, `cell_y` | `int32_t` | Grid cell coords | Current robot cell. In `MAP_HYBRID`, reported in global coordinates (`winGx0 + cx`, `winGy0 + cy`); otherwise local grid coordinates. |
| `map_w`, `map_h` | `uint16_t` | Cells | Active grid dimensions (`0` before `ultra_map_alloc()` / nav load). In Hybrid Nav, returns `global_w` × `global_h`. |
| `blocks_mapped` | `uint32_t` | Cell count | Count of `CELL_FREE` cells in the active grid (`0` in Hybrid Nav where global grid lives off-device). |
| `eff_min_safe_front` | `float` | Metres | Effective `min_safe_dist_front` currently active in `cfg`. |
| `eff_min_safe_side` | `float` | Metres | Effective `min_safe_dist_side` currently active in `cfg`. |
| `eff_brake` | `float` | Metres | Effective `forward_brake_margin_m` currently active in `cfg`. |
| `nav_active` | `bool` | `true` / `false` | Populated when `mode == ULTRA_MODE_NAV`. `true` while executing a path or scan. |
| `nav_arrived` | `bool` | `true` / `false` | Populated when `mode == ULTRA_MODE_NAV`. `true` once goal is reached. |
| `nav_replanning` | `bool` | `true` / `false` | Populated when `mode == ULTRA_MODE_NAV`. `true` while recovering/replanning around an obstacle. |
| `nav_path_len` | `uint32_t` | Waypoints | Populated when `mode == ULTRA_MODE_NAV`. Remaining/active waypoint count (`ultra_nav_get_path()`). |
| `heading_rad`, `heading_deg` | `float` | Radians / degrees | Current heading (`ultra_nav_map_yaw_rad()` when in `NAV`, otherwise cached `read_yaw_rad()`). |
| `us_m[5]` | `float[5]` | Metres | Cached readings from the latest `ultra_update()` tick (`US_FRONT`..`US_RIGHT`). |
| `yaw_rad`, `odom_m` | `float` | Radians / metres | Latest cached `read_yaw_rad()` and `read_odom_m()` values from `ultra_update()`. |
| `cmd_lin`, `cmd_ang` | `float` | `m/s`, `rad/s` | Velocity last emitted to `hal.set_velocity()` (`0, 0` when stopped/paused/estopped). |
| `flush_in_flight` | `bool` | `true` / `false` | `true` in `MAP_HYBRID` while waiting on a `region_fetch` / scroll flush. |
| `map_full` | `bool` | `true` / `false` | `true` in `MAP_HYBRID` if room width exceeded `band_cols` (`tooWide`). |

---

## 5. `ultra_api.h` — Complete Function Reference

### Lifecycle, Config & Telemetry
| Function | Returns / Notes |
| --- | --- |
| `bool ultra_config_default(ultra_config_t *cfg)` | Fills `cfg` with baseline defaults. Returns `false` if `cfg == NULL`. |
| `bool ultra_begin(const ultra_config_t *cfg, const ultra_hal_t *hal)` | Stores `cfg` and `hal`, resets mode to `IDLE`, clears estop. No large allocations. Returns `false` if `cfg` or `hal` is `NULL`. |
| `bool ultra_map_alloc(uint16_t map_size)` | Allocates `map_size × map_size` 2-bit grid + explore scratch (if `explore_unknown_enabled`). Must be called before `ULTRA_MODE_MAP_OFFLINE`. Returns `false` on OOM. |
| `void ultra_map_free(void)` | Stops mapper FSM and frees mapper grid + explore scratch. Safe if unallocated. |
| `void ultra_nav_free(void)` | Stops nav FSM and frees nav grid + Dijkstra scratch. Safe if unallocated. |
| `void ultra_set_mode(ultra_mode_t mode)` | Switches mode. Switching to `MAP_OFFLINE` without `ultra_map_alloc()` logs an error and reverts to `IDLE`. |
| `void ultra_update(void)` | Runs one non-blocking 20 Hz tick (`50 ms`). |
| `bool ultra_get_status(ultra_status_t *out)` | Populates `out`. Returns `false` if not begun or `out == NULL`. |
| `bool ultra_get_config(ultra_config_t *out)` | Copies live `ultra_config_t` into `out`. |
| `bool ultra_apply_config(const ultra_config_t *cfg)` | Live-updates tunable calibration parameters without resetting FSM or buffers (`map_size` changes are ignored). |
| `const uint8_t *ultra_get_grid_packed(uint16_t *w, uint16_t *h)` | Returns borrowed pointer to 2-bit-packed grid (4 cells/byte, valid until next `ultra_update()`). |
| `const char *ultra_state_name(uint8_t state)` | Converts `MapperState` value to human-readable text. |

### Safety & Cooperative Pause
| Function | Behavior |
| --- | --- |
| `void ultra_estop(void)` / `void ultra_clear_estop(void)` | Latches/clears emergency stop; immediately commands `{0, 0}` velocity. Independent of pause state. |
| `void ultra_request_pause(void)` (`ultra_pause`) | Requests pause at the next safe atomic block/turn boundary (`status.state == PAUSED`). Ideal for stationary sensor sweeps or gyro re-calibration without odometry loss. |
| `void ultra_resume(void)` | Resumes mapping or navigation from `PAUSED`. |
| `bool ultra_is_paused(void)` / `bool ultra_is_pause_requested(void)` | Query whether FSM is parked in `PAUSED` or draining to a safe boundary. |

### Hybrid Mapping (`ULTRA_MODE_MAP_HYBRID`)
| Function | Behavior |
| --- | --- |
| `bool ultra_hybrid_begin(uint16_t band_cols)` | Initializes `band_cols × 3` rolling band. Requires `hal.map_chunk` and `hal.hybrid_can_send`. |
| `bool ultra_hybrid_too_wide(void)` | `true` if sweep exceeded `band_cols` without `region_fetch`. |
| `uint32_t ultra_hybrid_chunks(void)` | Count of evicted row/col chunks flushed so far. |
| `ultra_hybrid_explore_needs_plan(...)` / `set_explore_path(...)` / `set_explore_done()` | External frontier-path planner hooks when `EXPLORE_UNKNOWN` runs in Hybrid mode. |

### Navigation (`ULTRA_MODE_NAV`)
| Function | Behavior |
| --- | --- |
| `bool ultra_nav_load_map(const char *ascii)` | Parses `?`/`.`/`#` newline-delimited ASCII map and auto-allocates trimmed nav buffers. |
| `bool ultra_nav_use_current_map(void)` | Adopts the mapper's in-memory grid directly (trimmed to known bounding box). |
| `bool ultra_nav_set_position(int32_t x, int32_t y, float map_yaw_rad)` | Sets starting grid cell and yaw in map frame. |
| `bool ultra_nav_target_valid(int32_t x, int32_t y)` | Read-only check whether `(x, y)` is a reachable free cell. |
| `bool ultra_nav_set_target(int32_t x, int32_t y)` | Plans and starts point-to-point navigation to `(x, y)`. |
| `bool ultra_nav_start_scan(void)` | Starts full-coverage room sweep across all reachable free cells. |
| `bool ultra_nav_stop(void)` | Halts active navigation. |
| `float ultra_nav_map_yaw_rad(void)` | Current heading in map coordinates (radians). |
| `int ultra_nav_take_event(void)` | Consumes pending nav event (`0` = none, `1` = arrived, `2` = blocked). |
| `int ultra_nav_get_path(int32_t *out_xy, int max_pairs)` | Copies planned `(x, y)` pairs into caller buffer; returns pair count. |
| `const char *ultra_nav_state_name(uint8_t state)` | Converts `NavState` value to human-readable text. |
| `ultra_nav_hybrid_*` | External global-map sliding-window hooks (`begin`, `is_hybrid`, `needs_window`, `set_window`, `needs_plan`, `set_path`, `set_scan_done`, `set_blocked`, `take_cell_update`). |

---

## Related Documentation

- **[`ultra_config_t` Complete Field Reference →](config-reference.md)** (every parameter, default, unit, and FSM effect)
- [Porting to Your Robot (HAL Guide)](porting-hal.md) — Sensor angles, sentinels, and MCU RAM budget
- [Mapping (`UltraMapperCore`)](mapping.md) — Mapper FSM & Hybrid streaming
- [Navigation (`UltraNavCore`)](navigation.md) — 8-dir Dijkstra, full coverage, & obstacle recovery
- [Calibration Guide](calibration.md) — Stage-by-stage hardware tuning
- [Back to Main README](../README.md)
