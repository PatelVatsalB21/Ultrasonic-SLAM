/* ultra_api.cpp — implementation of the public C API (ultra_api.h).
 *
 * Deferred allocation model (docs/09 §6.3 updated):
 *   ultra_begin()     — lightweight: stores cfg+hal, NO malloc.  WiFi AP starts cleanly.
 *   ultra_map_alloc() — allocates mapper grid + explore scratch on demand (at map_start).
 *   ultra_nav_load_map() / ultra_nav_use_current_map()
 *                     — auto-alloc nav grid + Dijkstra scratch at the EXACT loaded map
 *                       dimensions (always smaller than map_size × map_size worst-case).
 *   ultra_map_free() / ultra_nav_free()
 *                     — release each subsystem's heap independently on stop/transition.
 *
 * Compiles for BOTH PlatformIO envs: `native` (host self-check) and `esp32dev` (firmware).
 * Pulls in only the portable core headers — no Arduino, no ROS.
 */
#include "ultra_api.h"
#include "detail/ultra_hybrid.h"
#include "detail/ultra_mapper_core.h"
#include "detail/ultra_nav_core.h"
#include <cstdio>   /* snprintf — needed by the debug log helpers */
#include <stdlib.h>
#include <string.h>

namespace {

UltraMapperCore g_core;
UltraNavCore g_nav;
HybridSession g_hybrid;
ultra_hal_t g_hal{};
ultra_config_t g_cfg{};
ultra_mode_t g_mode = ULTRA_MODE_IDLE;
bool g_begun = false;
bool g_estopped = false;

/* Cached telemetry from latest ultra_update() tick for ultra_get_status(). */
float g_last_us_m[US_COUNT] = {
    ULTRA_RANGE_OPEN_M, ULTRA_RANGE_OPEN_M, ULTRA_RANGE_OPEN_M,
    ULTRA_RANGE_OPEN_M, ULTRA_RANGE_OPEN_M};
float g_last_yaw_rad = 0.0f;
float g_last_odom_m = 0.0f;
float g_last_cmd_lin = 0.0f;
float g_last_cmd_ang = 0.0f;

/* HYBRID session state (docs/19) */
bool g_hybrid_on = false;
bool g_hybrid_done = false;
bool g_hybrid_explore_flushed = false;
uint16_t g_band_cols = 0;
uint8_t *g_hybrid_grid_buf = nullptr; /* the band grid the mapper runs on in hybrid */
uint8_t *g_hybrid_scratch = nullptr;  /* one evicted line (>= band_cols bytes)      */
int32_t *g_hybrid_explore_xy = nullptr; /* external EXPLORE_UNKNOWN waypoint buffer */
static constexpr int kHybridPathCap = 1024;

/* ── Deferred allocation state ──────────────────────────────────────────────────────
 * Mapper and nav buffers are allocated on demand — not at boot — so the WiFi AP can
 * start with the full heap available.  Each subsystem has its own pair of pointers so
 * they can be allocated / freed independently. */
uint8_t *g_grid_buf        = nullptr; /* mapper occupancy grid                      */
uint8_t *g_scratch_map_buf = nullptr; /* mapper EXPLORE_UNKNOWN scratch             */
uint8_t *g_nav_grid_buf    = nullptr; /* nav occupancy grid (separate from mapper)  */
uint8_t *g_nav_scratch_buf = nullptr; /* nav Dijkstra/scan scratch                 */
int32_t *g_nav_hybrid_xy   = nullptr; /* hybrid nav external waypoint buffer        */
bool g_map_allocated = false;         /* true after ultra_map_alloc succeeds        */
bool g_nav_allocated = false;         /* true after nav auto-alloc succeeds         */

/* HybridSession flush → the user's map_chunk HAL sink (docs/19 §7). */
void hybridFlush(void * /*ctx*/, int gx, int gy, bool horiz, int n, const uint8_t *vals) {
  if (g_hal.map_chunk)
    g_hal.map_chunk(g_hal.user, (int32_t)gx, (int32_t)gy, horiz, (int32_t)n, vals);
}

/* HybridSession region-fetch → the user's region_fetch HAL source (docs/19 §5). */
bool hybridFetch(void * /*ctx*/, int gx, int gy, bool horiz, int n, uint8_t *out) {
  return g_hal.region_fetch
             ? g_hal.region_fetch(g_hal.user, (int32_t)gx, (int32_t)gy, horiz, (int32_t)n, out)
             : false;
}

void logf(const char *msg) {
  if (g_hal.log_line)
    g_hal.log_line(g_hal.user, msg);
}

/* Free only mapper buffers (grid + explore scratch). */
void freeMapBuffers() {
  g_core.stop();
  g_core.releaseGrid();
  free(g_grid_buf);        g_grid_buf        = nullptr;
  free(g_scratch_map_buf); g_scratch_map_buf = nullptr;
  g_map_allocated = false;
}

/* Free only nav buffers (nav grid + nav scratch). */
void freeNavBuffers() {
  g_nav.stop();
  free(g_nav_grid_buf);    g_nav_grid_buf    = nullptr;
  free(g_nav_scratch_buf); g_nav_scratch_buf = nullptr;
  free(g_nav_hybrid_xy);   g_nav_hybrid_xy   = nullptr;
  g_nav_allocated = false;
}

/* Free everything (called on re-begin). */
void freeBuffers() {
  freeMapBuffers();  /* nulls g_grid_buf, g_scratch_map_buf */
  freeNavBuffers();  /* nulls g_nav_grid_buf, g_nav_scratch_buf, g_nav_hybrid_xy */
  free(g_hybrid_grid_buf);
  free(g_hybrid_scratch);
  free(g_hybrid_explore_xy);
  g_hybrid_grid_buf   = nullptr;
  g_hybrid_scratch    = nullptr;
  g_hybrid_explore_xy = nullptr;
  g_hybrid_on = false;
}

/* Parse the dims of a ?/./# ASCII map without loading it (first-pass only).  Returns
 * false if the text is empty or exceeds max_size in either axis. */
bool parseAsciiDims(const char *text, uint16_t max_size, uint16_t &cols, uint16_t &rows) {
  int c = 0, r = 0, cur = 0;
  for (const char *s = text; *s; ++s) {
    if (*s == '\n') {
      if (cur > 0) { if (cur > c) c = cur; r++; }
      cur = 0;
    } else if (*s == '?' || *s == '.' || *s == '#') {
      cur++;
    }
  }
  if (cur > 0) { if (cur > c) c = cur; r++; } /* last line without trailing \n */
  if (c <= 0 || r <= 0 || c > (int)max_size || r > (int)max_size)
    return false;
  cols = (uint16_t)c;
  rows = (uint16_t)r;
  return true;
}

/* Allocate nav buffers sized for a cols×rows map.  Frees any previous nav buffers first.
 * Calls g_nav.begin() and g_nav.bindNavScratch().  Returns false on alloc failure. */
bool allocNavFor(uint16_t nav_cols, uint16_t nav_rows) {
  freeNavBuffers(); /* drop any previous nav allocation */
  /* Use max(cols,rows) as the "map_size" for navScratchBytes so the Dijkstra arrays
   * cover the longer axis; this is always <= the actual area — far more RAM-efficient
   * than worst-case map_size × map_size. */
  const uint16_t nav_ms = (nav_cols >= nav_rows) ? nav_cols : nav_rows;
  const size_t grid_bytes    = UltraGrid::bytesFor(nav_ms, nav_ms);
  const size_t scratch_bytes = UltraNavCore::navScratchBytes(nav_ms);

  g_nav_grid_buf    = (uint8_t *)malloc(grid_bytes);
  g_nav_scratch_buf = (uint8_t *)malloc(scratch_bytes);
  if (!g_nav_grid_buf || !g_nav_scratch_buf) {
    logf("[API] nav alloc failed — not enough RAM (map too large?)");
    freeNavBuffers();
    return false;
  }
  /* Use a temporary config with map_size=nav_ms so g_nav.begin() sizes its internals */
  ultra_config_t nav_cfg = g_cfg;
  nav_cfg.map_size = nav_ms;
  if (!g_nav.begin(nav_cfg, g_nav_grid_buf, grid_bytes)) {
    logf("[API] nav core.begin rejected nav grid buffer");
    freeNavBuffers();
    return false;
  }
  if (!g_nav.bindNavScratch(g_nav_scratch_buf, scratch_bytes)) {
    logf("[API] nav bindNavScratch rejected buffer");
    freeNavBuffers();
    return false;
  }
  g_nav_allocated = true;
  {
    static char amsg[96];
    snprintf(amsg, sizeof(amsg),
             "[API] nav alloc OK: cols=%u rows=%u  grid=%zuB scratch=%zuB",
             (unsigned)nav_cols, (unsigned)nav_rows, grid_bytes, scratch_bytes);
    logf(amsg);
  }
  return true;
}

} /* namespace */

extern "C" {

bool ultra_config_default(ultra_config_t *cfg) {
  if (!cfg)
    return false;
  memset(cfg, 0, sizeof(*cfg));

  /* Geometry / lattice (params.yaml; docs/05) */
  cfg->car_width_m = 0.29f;
  cfg->car_length_m = 0.30f;
  cfg->wheel_base_m = 0.29f;
  cfg->oneblock_dist_m = 0.30f;
  cfg->corner_align_front_mount_m = 0.15f; /* front US fwd mount offset (URDF x) */
  cfg->corner_detect_m = 0.60f;            /* front < this while facing a cardinal = corner wall */

  /* Boot corner-align (wall-referenced origin) — ON by default; bounds gyro/odom drift. */
  cfg->corner_align_enable = true;
  cfg->corner_align_wall_conv_m = 0.22f; /* free-cell-centre -> wall face; matches physical arena standoff */
  cfg->corner_align_settle_ticks = 5;

  /* Monitored lock_perp_axis: lock the perpendicular grid axis while a confirmed side wall
   * agrees within budget; let real cross-track drift in otherwise (docs/12, docs/13). */
  cfg->lock_perp_axis = true;
  cfg->lock_perp_monitor_enable = true;
  cfg->lock_perp_budget_m = 0.15f;

  /* Systematic-slip estimator + open-space feed-forward (bounds dead-reckoning between walls,
   * docs/13 §2). Estimator always learns when side walls are seen; FF replay OFF by default. */
  cfg->slip_ff_enable = false;
  cfg->slip_ff_k = 1.0f;
  cfg->slip_ewma_alpha = 0.3f;
  cfg->slip_min_samples = 4;
  cfg->slip_max_per_m = 0.10f;
  cfg->slip_skip_after_turn = 1;

  /* Run-time wall-snap & hard heading squaring — OFF by default for both mapper & nav. */
  cfg->wall_snap_enable = false;
  cfg->wall_snap_k = 0.5f;
  cfg->wall_snap_min_m = 0.10f;
  cfg->wall_snap_max_m = 1.0f; /* anchor only to NEAR walls (HC-SR04 best regime) */
  cfg->wall_snap_gate_m = 0.5f;
  cfg->wall_snap_max_corr_cells = 0.5f;
  cfg->wall_snap_front = false;
  cfg->wall_snap_side_mount_m = 0.0f;
  cfg->wall_snap_hard_mode = false;
  cfg->wall_snap_hard_k = 0.4f;
  cfg->wall_snap_hard_max_gate_rad = 0.12f;
  cfg->wall_snap_hard_max_corr_rad = 0.035f;

  /* Motion / heading (3-zone IMU turn with overshoot recovery) */
  cfg->speed_mps = 0.25f;
  cfg->turn_kp = 4.5f;
  cfg->heading_ki = 1.2f;    /* I-gain for forward PI heading: cancels steady-state left-pull.
                               * Integrator persists across rows and saturates at 75% of max_steer.
                               * Tune up if residual drift persists; down if oscillation. */
  cfg->turn_max_vel = 0.5f;    /* High turn speed outside creep zone */
  cfg->turn_creep_zone = 0.75f; /* 0.75 rad = ~43 degrees: switches to creep mode early to prevent overshoot */
  cfg->turn_creep_vel = 0.075f; /* Enough breakaway torque near corners without overshoot oscillations */
  cfg->turn_stable_ticks = 3;
  cfg->turn_timeout_ticks = 200; /* nav: ~10 s at 20 Hz before a TURNING spin aborts */
  cfg->yaw_tolerance = 0.01f;  /* ~1.15 degrees lattice gate */
  cfg->use_proportional_turn = true;
  cfg->pose_anchored_blocks = true;
  cfg->lattice_phase_clamp_m = 0.05f;  /* clamp phase-error forwarded to next block to ±5cm */
  cfg->realign_yaw_threshold_deg = 2.0f;

  /* Safety / overshoot / brake margins */
  cfg->min_safe_dist = 0.20f;
  cfg->min_safe_dist_side = 0.10f;
  cfg->min_safe_dist_front = 0.20f;
  cfg->corner_front_block_max_m = 0.50f; /* FIX: was 1.0m. With 1.0m, diagonal corner check
                                           * triggered even when front wall was 90cm away —
                                           * a single noise ping on FR=0.15 confirmed a fake
                                           * wall instantly. 0.50m = diagonal only relevant
                                           * when truly approaching a wall. */
  cfg->iterable_dist = 0.40f;
  cfg->iterable_dist_find_space = 0.60f; /* 0.60m for reliable gap opening detection */
  cfg->side_confirm_ticks = 40;         /* legacy — no longer used by FIND_SPACE overshoot logic */
  cfg->find_space_overshoot_m = 0.13f; /* 13 cm past confirmed clear side read before pivoting */
  cfg->reentry_hysteresis = 0.10f; /* NEXT_ROW re-entry gap margin over iterable_dist */
  cfg->commit_roundoff = 0.15f;
  cfg->commit_wobble_m = 0.0f;
  cfg->overshoot_ignore_ratio = 0.5f;
  cfg->forward_brake_margin_m = 0.0f;
  cfg->step_down_brake_margin_m = 0.015f; /* 1.5 cm brake margin: target 0.285m ensures full 0.30m block travel */
  cfg->free_max_side_dist = 0.70f;
  cfg->parallel_extra_margin = 0.05f;   /* FIX: was 0.20m. Threshold was 0.30+0.20=0.50m, meaning
                                          * any side read under 50cm marked a wall. In a normal
                                          * 1.2m corridor L~0.35m was marking the adjacent row as
                                          * wall on every block. 0.05m = threshold now 0.35m,
                                          * only marks when sensor detects < 35cm (actual wall). */
  cfg->corner_front_block_max = 0.40f;

  /* Hardware-only PWM trim (docs/11 Stage 6): additive offset added to the base PWM on
   * each side when the motor is running.  Useful for compensating a stiffer gear motor
   * that needs more torque to break away from static friction.
   *   motor_right_trim = 20  → right side always gets +20 PWM counts when running.
   * Range suggestion: 0–40.  Set via the web calibration page; 0 = no compensation. */
  cfg->motor_left_trim  = 0.0f;
  cfg->motor_right_trim = 0.0f;
  /* Start delays: set both to 0.  The original 20 ms left-side delay was a stiff-motor
   * workaround, but it interacts fatally with the loop architecture: ultra_update() calls
   * hal_set_velocity(0,0) on every 50 ms tick which resets g_was_moving, causing the calib
   * handler to re-arm the delay every tick — L1 (right physical) is permanently blocked. */
  cfg->motor_left_start_delay_ms  = 0.0f;
  cfg->motor_right_start_delay_ms = 0.0f;
  /* Per-motor start/stop delays: default 0 (no extra delay).
   * Tune from dashboard to compensate mismatched gearbox inertia. */
  cfg->motor_fl_start_delay_ms = 50.0f;
  cfg->motor_rl_start_delay_ms = 0.0f;
  cfg->motor_fr_start_delay_ms = 50.0f;
  cfg->motor_rr_start_delay_ms = 0.0f;
  cfg->motor_fl_stop_delay_ms  = 0.0f;
  cfg->motor_rl_stop_delay_ms  = 0.0f;
  cfg->motor_fr_stop_delay_ms  = 0.0f;
  cfg->motor_rr_stop_delay_ms  = 0.0f;

  /* Per-motor PWM curves: default to legacy behaviour (min = MOTOR_MIN_PWM, max = 255).
   * After PCA9685 wiring is done, tune each motor individually from the web dashboard. */
  cfg->motor_fl_min_pwm = 70.0f;  cfg->motor_fl_max_pwm = 100.0f;
  cfg->motor_rl_min_pwm = 50.0f;  cfg->motor_rl_max_pwm = 140.0f;
  cfg->motor_fr_min_pwm = 70.0f;  cfg->motor_fr_max_pwm = 100.0f;
  cfg->motor_rr_min_pwm = 50.0f;  cfg->motor_rr_max_pwm = 140.0f;
  /* Per-motor individual trim: 0 = no correction. */
  cfg->motor_fl_trim = 0.0f;
  cfg->motor_rl_trim = 0.0f;
  cfg->motor_fr_trim = 0.0f;
  cfg->motor_rr_trim = 0.0f;

  cfg->imu_gyro_bias_radps = 0.0f; /* read-only snapshot; overwritten by boot calibration */
  cfg->imu_gyro_scale = 1.0f;      /* calibrated scale multiplier (actual_deg / gyro_deg) */

  /* Map / mode / exploration */
  cfg->map_size = 64;
  cfg->mapping_mode = ULTRA_MODE_MAP_OFFLINE;
  cfg->initial_mapsize = 10;
  cfg->explore_unknown_enabled = false;  /* OFF by default — enable explicitly from dashboard */
  cfg->explore_pose_anchored = true;
  cfg->explore_overwrite_walls = true;
  cfg->explore_turn_penalty = 3;
  cfg->wait_scan_ticks = 8; /* 8 ticks (400ms) ensures multi-cycle integration across 5 US sensors */
  cfg->obstacle_confirm_ticks = 8;
  cfg->pose_gate_enc_safety = 1.5f;

  /* Nav (nav_params.yaml; docs/03, docs/18). The nav core reuses the shared fields above
   * (min_safe_dist*, wall_snap_*, slip_*, turn_skid_comp_*, corner_align_*, forward/
   * reverse_brake_margin_m, wait_scan_ticks) and adds these planner/heading knobs. */
  cfg->overshoot_ignore_ratio = 0.05f;
  cfg->reverse_brake_margin_m = 0.015f;
  cfg->reaim_yaw_threshold = 0.087f;   /* rad (~5.0°) cross-track re-aim dead-band  */
  cfg->reaim_lookahead_cells = 3;      /* pure-pursuit look-ahead cells             */
  cfg->nav_inflate_cost = 4.0f;        /* soft wall-adjacent penalty (p2p only)     */
  cfg->nav_inflate_no_diag = true;     /* forbid diagonal into/out of wall-adjacent */
  cfg->turn_penalty = 3.0f;            /* Dijkstra cost per direction change        */
  cfg->noise_tolerance_blocks = 2;     /* map-vs-reality slack before REPLAN fails  */
  return true;
}

bool ultra_begin(const ultra_config_t *cfg, const ultra_hal_t *hal) {
  if (!cfg || !hal)
    return false;
  if (g_begun)
    freeBuffers(); /* re-begin: drop any previously allocated buffers */
  g_core = UltraMapperCore{};
  g_nav = UltraNavCore{};
  g_hybrid = HybridSession{};
  g_cfg  = *cfg;
  g_hal  = *hal;
  g_mode = ULTRA_MODE_IDLE;
  g_estopped = false;
  for (int i = 0; i < US_COUNT; ++i)
    g_last_us_m[i] = ULTRA_RANGE_OPEN_M;
  g_last_yaw_rad = 0.0f;
  g_last_odom_m = 0.0f;
  g_last_cmd_lin = 0.0f;
  g_last_cmd_ang = 0.0f;
  g_begun = true;
  g_core.setLogCallback([](const char* msg) { logf(msg); });
  g_nav.setLogCallback([](const char* msg) { logf(msg); });
  logf("[API] ultra_begin OK - deferred alloc: call ultra_map_alloc() before mapping");
  /* Stay in IDLE — no buffers allocated yet; ultra_map_alloc() must be called
   * before switching to MAP_OFFLINE. */
  return true;
}

bool ultra_map_alloc(uint16_t map_size) {
  if (!g_begun)
    return false;
  if (map_size == 0)
    map_size = g_cfg.map_size ? g_cfg.map_size : 64;

  /* Free any previous mapper allocation before re-allocating */
  freeMapBuffers();

  const size_t grid_bytes = UltraGrid::bytesFor(map_size, map_size);
  g_grid_buf = (uint8_t *)malloc(grid_bytes);
  if (!g_grid_buf) {
    logf("[API] ultra_map_alloc: grid malloc failed (map_size too large?)");
    freeMapBuffers();
    return false;
  }
  if (!g_core.begin(g_cfg, g_grid_buf, grid_bytes)) {
    logf("[API] ultra_map_alloc: core.begin rejected grid buffer");
    freeMapBuffers();
    return false;
  }

  if (g_cfg.explore_unknown_enabled) {
    const size_t ex_bytes = UltraMapperCore::exploreScratchBytes(map_size);
    g_scratch_map_buf = (uint8_t *)malloc(ex_bytes);
    if (!g_scratch_map_buf) {
      logf("[API] ultra_map_alloc: explore scratch malloc failed — disabling EXPLORE");
      /* Non-fatal: just run without EXPLORE_UNKNOWN */
    } else if (!g_core.bindExploreScratch(g_scratch_map_buf, ex_bytes)) {
      logf("[API] ultra_map_alloc: bindExploreScratch rejected buffer");
      free(g_scratch_map_buf); g_scratch_map_buf = nullptr;
    }
  }

  /* Update stored map_size so nav auto-alloc and status queries see the right value */
  g_cfg.map_size = map_size;
  g_map_allocated = true;
  {
    static char amsg[96];
    snprintf(amsg, sizeof(amsg),
             "[API] ultra_map_alloc OK: map_size=%u grid=%zuB explore=%s",
             (unsigned)map_size, grid_bytes,
             g_scratch_map_buf ? "yes" : "no (disabled/OOM)");
    logf(amsg);
  }
  return true;
}

void ultra_map_free(void) {
  freeMapBuffers();
  logf("[API] ultra_map_free: mapper buffers released");
}

void ultra_nav_free(void) {
  freeNavBuffers();
  logf("[API] ultra_nav_free: nav buffers released");
}

void ultra_update(void) {
  if (!g_begun)
    return;
  if (g_estopped) {
    g_last_cmd_lin = 0.0f;
    g_last_cmd_ang = 0.0f;
    if (g_hal.set_velocity)
      g_hal.set_velocity(g_hal.user, 0.0f, 0.0f);
    return;
  }

  /* Guard: halt if the required buffers haven't been allocated yet */
  if (g_mode == ULTRA_MODE_MAP_OFFLINE && !g_map_allocated) {
    g_last_cmd_lin = 0.0f;
    g_last_cmd_ang = 0.0f;
    if (g_hal.set_velocity) g_hal.set_velocity(g_hal.user, 0.0f, 0.0f);
    return;
  }
  if (g_mode == ULTRA_MODE_NAV && !g_nav_allocated) {
    g_last_cmd_lin = 0.0f;
    g_last_cmd_ang = 0.0f;
    if (g_hal.set_velocity) g_hal.set_velocity(g_hal.user, 0.0f, 0.0f);
    return;
  }

  const bool hybrid = (g_mode == ULTRA_MODE_MAP_HYBRID && g_hybrid_on);

  /* Region-fetch pause (docs/19 §5): a band scroll is blocked waiting for the server's reply →
   * hold the sweep and retry the scroll each tick until the region arrives (the user services the
   * region_request meanwhile). No stepping while waiting, so the car stays put. */
  if (hybrid && g_hybrid.waiting()) {
    g_hybrid.retry(g_core);
    if (g_hybrid.waiting()) {
      g_last_cmd_lin = 0.0f;
      g_last_cmd_ang = 0.0f;
      if (g_hal.set_velocity)
        g_hal.set_velocity(g_hal.user, 0.0f, 0.0f);
      return;
    }
  }

  /* Back-pressure (docs/19 §10): pause the sweep — produce no cell we can't ship — while the
   * outbound/unacked buffer is full or the link is down. Pausing stops motion, so no new cells. */
  if (hybrid && g_hal.hybrid_can_send && !g_hal.hybrid_can_send(g_hal.user)) {
    g_last_cmd_lin = 0.0f;
    g_last_cmd_ang = 0.0f;
    if (g_hal.set_velocity)
      g_hal.set_velocity(g_hal.user, 0.0f, 0.0f);
    return;
  }

  /* Gather HAL inputs (units: metres / radians; sentinels per ultra_types.h). */
  double us[US_COUNT];
  for (int i = 0; i < US_COUNT; ++i) {
    us[i] = g_hal.read_distance_m ? (double)g_hal.read_distance_m(g_hal.user, (ultra_sensor_id_t)i)
                                  : (double)ULTRA_RANGE_OPEN_M;
    g_last_us_m[i] = (float)us[i];
  }
  const double yaw = g_hal.read_yaw_rad ? (double)g_hal.read_yaw_rad(g_hal.user) : 0.0;
  const double odom = g_hal.read_odom_m ? (double)g_hal.read_odom_m(g_hal.user) : 0.0;
  g_last_yaw_rad = (float)yaw;
  g_last_odom_m = (float)odom;

  DriveCmd cmd = (g_mode == ULTRA_MODE_NAV) ? g_nav.step(us, yaw, odom)
                                            : g_core.step(us, yaw, odom);

  if (hybrid) {
    g_hybrid.pump(g_core); /* scroll the band + flush evicted rows via hybridFlush -> HAL */
    if (g_hybrid.waiting()) { /* a scroll is awaiting a region-fetch reply → hold here */
      g_last_cmd_lin = 0.0f;
      g_last_cmd_ang = 0.0f;
      if (g_hal.set_velocity)
        g_hal.set_velocity(g_hal.user, 0.0f, 0.0f);
      return;
    }
    if (g_hybrid.tooWide()) {
      logf("hybrid: room X-span exceeds band_cols — halting (v1: use a wider band; wide rooms are "
           "v2 region-fetch, docs/19 §5)");
      g_estopped = true;
      g_last_cmd_lin = 0.0f;
      g_last_cmd_ang = 0.0f;
      if (g_hal.set_velocity)
        g_hal.set_velocity(g_hal.user, 0.0f, 0.0f);
      return;
    }
    if (g_core.exploreNeedsPlan() && !g_hybrid_explore_flushed) {
      g_hybrid.flushBand(g_core); /* push inside-band WALL/FREE cells before browser plans */
      g_hybrid_explore_flushed = true;
    }
    if (g_core.state() == MapperState::STOPPED && !g_hybrid_done) {
      g_hybrid.finish(g_core); /* flush the final band window */
      g_hybrid_done = true;
    }
  }

  g_last_cmd_lin = (float)cmd.lin;
  g_last_cmd_ang = (float)cmd.ang;
  if (g_hal.set_velocity)
    g_hal.set_velocity(g_hal.user, g_last_cmd_lin, g_last_cmd_ang);
}

void ultra_set_mode(ultra_mode_t mode) {
  if (!g_begun)
    return;
  static const char *mname[] = {"IDLE", "MAP_OFFLINE", "MAP_HYBRID", "NAV"};
  const int mi = (int)mode < 4 ? (int)mode : 0;
  {
    static char modmsg[64];
    snprintf(modmsg, sizeof(modmsg), "[API] set_mode -> %s (was %s)",
             mname[mi], mname[(int)g_mode < 4 ? (int)g_mode : 0]);
    logf(modmsg);
  }
  if (mode != ULTRA_MODE_MAP_HYBRID)
    g_hybrid_on = false; /* leaving hybrid */
  g_mode = mode;
  if (mode == ULTRA_MODE_MAP_OFFLINE) {
    if (!g_map_allocated) {
      logf("[API] ultra_set_mode(MAP_OFFLINE): mapper not allocated — call ultra_map_alloc() first");
      g_mode = ULTRA_MODE_IDLE; /* revert to safe IDLE */
      return;
    }
    g_core.start();
    {
      static char stmsg[72];
      snprintf(stmsg, sizeof(stmsg), "[API] mapper start() -> state=%s",
               ultra_state_name((uint8_t)g_core.state()));
      logf(stmsg);
    }
  } else if (mode == ULTRA_MODE_MAP_HYBRID) {
    /* hybrid is set up via ultra_hybrid_begin() (it owns the band grid + session); if it wasn't
     * called, this mode does nothing until it is. */
  } else {
    if (g_map_allocated) g_core.stop();
    if (mode != ULTRA_MODE_NAV && g_nav_allocated) g_nav.stop();
  }
}

void ultra_estop(void) {
  g_estopped = true;
  g_last_cmd_lin = 0.0f;
  g_last_cmd_ang = 0.0f;
  if (g_hal.set_velocity)
    g_hal.set_velocity(g_hal.user, 0.0f, 0.0f);
}

void ultra_clear_estop(void) { g_estopped = false; }

void ultra_request_pause(void) {
  if (!g_begun) return;
  if (g_mode == ULTRA_MODE_NAV) {
    g_nav.requestPause();
  } else {
    g_core.requestPause();
  }
}

void ultra_pause(void) {
  ultra_request_pause();
}

void ultra_resume(void) {
  if (!g_begun) return;
  if (g_mode == ULTRA_MODE_NAV) {
    g_nav.resume();
  } else {
    g_core.resume();
  }
}

bool ultra_is_paused(void) {
  if (!g_begun) return false;
  if (g_mode == ULTRA_MODE_NAV) {
    return g_nav.isPaused();
  } else {
    return g_core.isPaused();
  }
}

bool ultra_is_pause_requested(void) {
  if (!g_begun) return false;
  if (g_mode == ULTRA_MODE_NAV) {
    return g_nav.isPauseRequested();
  } else {
    return g_core.isPauseRequested();
  }
}

bool ultra_get_status(ultra_status_t *out) {
  if (!out || !g_begun)
    return false;
  memset(out, 0, sizeof(*out));
  out->mode = g_mode;
  out->estopped = g_estopped;

  uint16_t w = 0, h = 0;
  if (g_mode == ULTRA_MODE_NAV) {
    out->state = (uint8_t)g_nav.state();
    out->cell_x = g_nav.cx();
    out->cell_y = g_nav.cy();
    if (g_nav.isHybrid()) {
      w = (uint16_t)g_nav.globalW();
      h = (uint16_t)g_nav.globalH();
    } else {
      g_nav.grid().raw(&w, &h);
      out->blocks_mapped = g_nav.grid().count((uint8_t)CELL_FREE);
    }
    out->nav_active = g_nav.active();
    out->nav_arrived = g_nav.arrived();
    out->nav_replanning = g_nav.replanning();
    out->nav_path_len = (uint32_t)g_nav.pathLen();
  } else {
    out->state = (uint8_t)g_core.state();
    if (g_mode == ULTRA_MODE_MAP_HYBRID && g_hybrid_on) {
      out->cell_x = g_hybrid.winGx0() + g_core.cx();
      out->cell_y = g_hybrid.winGy0() + g_core.cy();
      g_core.grid().raw(&w, &h);
      out->blocks_mapped = g_core.grid().count((uint8_t)CELL_FREE);
    } else {
      out->cell_x = g_core.cx();
      out->cell_y = g_core.cy();
      if (g_map_allocated) {
        g_core.grid().raw(&w, &h);
        out->blocks_mapped = g_core.grid().count((uint8_t)CELL_FREE);
      }
    }
  }
  out->map_w = w;
  out->map_h = h;

  out->eff_min_safe_front = g_cfg.min_safe_dist_front;
  out->eff_min_safe_side = g_cfg.min_safe_dist_side;
  out->eff_brake = g_cfg.forward_brake_margin_m;

  for (int i = 0; i < US_COUNT; ++i)
    out->us_m[i] = g_last_us_m[i];
  out->yaw_rad = g_last_yaw_rad;
  out->heading_rad = (g_mode == ULTRA_MODE_NAV && g_nav_allocated)
                         ? (float)g_nav.mapYaw()
                         : g_last_yaw_rad;
  out->heading_deg = out->heading_rad * (180.0f / 3.14159265f);
  out->odom_m = g_last_odom_m;
  out->cmd_lin = g_last_cmd_lin;
  out->cmd_ang = g_last_cmd_ang;
  out->flush_in_flight = (g_mode == ULTRA_MODE_MAP_HYBRID && g_hybrid_on && g_hybrid.waiting());
  out->map_full = (g_mode == ULTRA_MODE_MAP_HYBRID && g_hybrid_on && g_hybrid.tooWide());
  return true;
}

bool ultra_get_config(ultra_config_t *out) {
  if (!out || !g_begun)
    return false;
  *out = g_cfg;
  return true;
}

bool ultra_apply_config(const ultra_config_t *cfg) {
  if (!cfg || !g_begun)
    return false;
  const uint16_t keep_map_size = g_cfg.map_size; /* map_size is fixed after begin */
  g_cfg = *cfg;
  g_cfg.map_size = keep_map_size;
  g_core.setConfig(g_cfg);
  g_nav.setConfig(g_cfg);
  return true;
}

const uint8_t *ultra_get_grid_packed(uint16_t *w, uint16_t *h) {
  if (!g_begun)
    return nullptr;
  const UltraGrid &grid = (g_mode == ULTRA_MODE_NAV) ? g_nav.grid() : g_core.grid();
  if (!grid.raw(nullptr, nullptr)) return nullptr;
  return grid.raw(w, h);
}

const char *ultra_state_name(uint8_t state) {
  switch ((MapperState)state) {
  case MapperState::IDLE: return "IDLE";
  case MapperState::MOVE_FORWARD: return "MOVE_FORWARD";
  case MapperState::CHECK_CORNER: return "CHECK_CORNER";
  case MapperState::FIND_SPACE: return "FIND_SPACE";
  case MapperState::MOVE_DOWN: return "MOVE_DOWN";
  case MapperState::NEXT_ROW: return "NEXT_ROW";
  case MapperState::RE_ENTRY_RECOVERY: return "RE_ENTRY_RECOVERY";
  case MapperState::EXPLORE_UNKNOWN: return "EXPLORE_UNKNOWN";
  case MapperState::CORNER_ALIGN: return "CORNER_ALIGN";
  case MapperState::STOPPED: return "STOPPED";
  case MapperState::PAUSED: return "PAUSED";
  }
  return "?";
}

/* ── HYBRID mapping C API (docs/19) ──────────────────────────────────────────────── */
bool ultra_hybrid_begin(uint16_t band_cols) {
  if (!g_begun || band_cols == 0)
    return false;
  const uint16_t rows = 3;
  free(g_hybrid_grid_buf);
  free(g_hybrid_scratch);
  free(g_hybrid_explore_xy);
  g_hybrid_grid_buf = nullptr;
  g_hybrid_scratch = nullptr;
  g_hybrid_explore_xy = nullptr;

  const size_t gb = UltraGrid::bytesFor(band_cols, rows);
  g_hybrid_grid_buf = (uint8_t *)malloc(gb);
  g_hybrid_scratch = (uint8_t *)malloc(HybridSession::scratchBytes(band_cols, rows));
  g_hybrid_explore_xy = (int32_t *)malloc((size_t)kHybridPathCap * 2 * sizeof(int32_t));
  if (!g_hybrid_grid_buf || !g_hybrid_scratch || !g_hybrid_explore_xy) {
    logf("ultra_hybrid_begin: band alloc failed (band_cols too large?)");
    free(g_hybrid_grid_buf);
    free(g_hybrid_scratch);
    free(g_hybrid_explore_xy);
    g_hybrid_grid_buf = nullptr;
    g_hybrid_scratch = nullptr;
    g_hybrid_explore_xy = nullptr;
    return false;
  }
  if (!g_core.begin(g_cfg, g_hybrid_grid_buf, gb, band_cols, rows)) {
    logf("ultra_hybrid_begin: core.begin rejected band grid");
    return false;
  }
  g_core.enableExternalExplore(g_hybrid_explore_xy, kHybridPathCap);
  g_core.start();
  g_hybrid.begin(g_core, band_cols, rows, g_hybrid_scratch, hybridFlush, nullptr);
  if (g_hal.region_fetch)
    g_hybrid.setFetch(hybridFetch, nullptr); /* enable wider-than-band (docs/19 §5); else vertical-only */
  g_band_cols = band_cols;
  g_hybrid_done = false;
  g_hybrid_explore_flushed = false;
  g_hybrid_on = true;
  g_estopped = false;
  g_mode = ULTRA_MODE_MAP_HYBRID;
  return true;
}

bool ultra_hybrid_too_wide(void) { return g_hybrid_on && g_hybrid.tooWide(); }

uint32_t ultra_hybrid_chunks(void) { return g_hybrid_on ? g_hybrid.chunksFlushed() : 0; }

bool ultra_hybrid_explore_needs_plan(int32_t *out_gx, int32_t *out_gy,
                                     int32_t *out_start_dir, float *out_front_m) {
  if (!g_begun || !g_hybrid_on || !g_core.exploreNeedsPlan())
    return false;
  if (out_gx) *out_gx = g_hybrid.winGx0() + g_core.cx();
  if (out_gy) *out_gy = g_hybrid.winGy0() + g_core.cy();
  if (out_start_dir) *out_start_dir = g_core.exploreStartDirPublic();
  if (out_front_m) *out_front_m = g_hal.read_distance_m ? g_hal.read_distance_m(g_hal.user, US_FRONT) : 0.0f;
  return true;
}

bool ultra_hybrid_set_explore_path(const int32_t *gx_gy_pairs, int count) {
  if (!g_begun || !g_hybrid_on || !g_hybrid_explore_xy || !gx_gy_pairs || count < 2)
    return false;
  const int n = (count <= kHybridPathCap) ? count : kHybridPathCap;
  const int wx0 = g_hybrid.winGx0();
  const int wy0 = g_hybrid.winGy0();
  for (int i = 0; i < n; ++i) {
    g_hybrid_explore_xy[2 * i] = gx_gy_pairs[2 * i] - wx0;
    g_hybrid_explore_xy[2 * i + 1] = gx_gy_pairs[2 * i + 1] - wy0;
  }
  g_hybrid_explore_flushed = false;
  return g_core.setExternalExplorePath(g_hybrid_explore_xy, n);
}

void ultra_hybrid_set_explore_done(void) {
  if (!g_begun || !g_hybrid_on)
    return;
  g_hybrid_explore_flushed = false;
  g_core.setExternalExploreDone();
}

/* ── Navigation C API ──────────────────────────────────────────────────────────── */
bool ultra_nav_hybrid_begin(uint16_t global_w, uint16_t global_h, uint16_t win_r) {
  if (!g_begun || global_w == 0 || global_h == 0 || win_r == 0)
    return false;
  freeNavBuffers();
  const uint16_t wsize = (uint16_t)(2 * win_r + 1);
  const size_t win_bytes = UltraGrid::bytesFor(wsize, wsize);
  g_nav_grid_buf = (uint8_t *)malloc(win_bytes);
  g_nav_hybrid_xy = (int32_t *)malloc((size_t)kHybridPathCap * 2 * sizeof(int32_t));
  if (!g_nav_grid_buf || !g_nav_hybrid_xy) {
    logf("[API] ultra_nav_hybrid_begin: alloc failed");
    freeNavBuffers();
    return false;
  }
  if (!g_nav.beginHybrid(g_cfg, global_w, global_h, win_r, g_nav_grid_buf, win_bytes,
                         g_nav_hybrid_xy, kHybridPathCap)) {
    logf("[API] ultra_nav_hybrid_begin: beginHybrid failed");
    freeNavBuffers();
    return false;
  }
  g_nav_allocated = true;
  {
    static char hmsg[112];
    snprintf(hmsg, sizeof(hmsg),
             "[API] nav hybrid begin OK: global=%ux%u local_win=%ux%u (%zuB)",
             (unsigned)global_w, (unsigned)global_h, (unsigned)wsize, (unsigned)wsize, win_bytes);
    logf(hmsg);
  }
  return true;
}

bool ultra_nav_is_hybrid(void) {
  return g_begun && g_nav_allocated && g_nav.isHybrid();
}

bool ultra_nav_hybrid_needs_window(int32_t *out_cx, int32_t *out_cy, int32_t *out_r) {
  if (!g_begun || !g_nav_allocated || !g_nav.isHybrid())
    return false;
  int cx = 0, cy = 0, r = 0;
  if (!g_nav.needsHybridWindow(cx, cy, r))
    return false;
  if (out_cx) *out_cx = cx;
  if (out_cy) *out_cy = cy;
  if (out_r) *out_r = r;
  return true;
}

void ultra_nav_hybrid_set_window(int32_t cx, int32_t cy, int32_t r, const uint8_t *cells) {
  if (!g_begun || !g_nav_allocated || !g_nav.isHybrid())
    return;
  g_nav.setHybridWindow((int)cx, (int)cy, (int)r, cells);
}

bool ultra_nav_hybrid_needs_plan(int32_t *out_mode, int32_t *out_cx, int32_t *out_cy,
                                 int32_t *out_tx, int32_t *out_ty) {
  if (!g_begun || !g_nav_allocated || !g_nav.isHybrid())
    return false;
  int mode = 0, cx = 0, cy = 0, tx = -1, ty = -1;
  if (!g_nav.hybridNeedsPlan(mode, cx, cy, tx, ty))
    return false;
  if (out_mode) *out_mode = mode;
  if (out_cx) *out_cx = cx;
  if (out_cy) *out_cy = cy;
  if (out_tx) *out_tx = tx;
  if (out_ty) *out_ty = ty;
  return true;
}

bool ultra_nav_hybrid_set_path(const int32_t *xy_pairs, int count, int32_t tx, int32_t ty) {
  if (!g_begun || !g_nav_allocated || !g_nav.isHybrid())
    return false;
  return g_nav.setHybridPath(xy_pairs, count, (int)tx, (int)ty);
}

void ultra_nav_hybrid_set_scan_done(void) {
  if (!g_begun || !g_nav_allocated || !g_nav.isHybrid())
    return;
  g_nav.setHybridScanDone();
}

void ultra_nav_hybrid_set_blocked(void) {
  if (!g_begun || !g_nav_allocated || !g_nav.isHybrid())
    return;
  g_nav.setHybridBlocked();
}

bool ultra_nav_hybrid_take_cell_update(int32_t *out_x, int32_t *out_y, uint8_t *out_val) {
  if (!g_begun || !g_nav_allocated || !g_nav.isHybrid())
    return false;
  int x = 0, y = 0;
  uint8_t v = 0;
  if (!g_nav.takeHybridCellUpdate(x, y, v))
    return false;
  if (out_x) *out_x = x;
  if (out_y) *out_y = y;
  if (out_val) *out_val = v;
  return true;
}

bool ultra_nav_load_map(const char *ascii) {
  if (!g_begun || !ascii)
    return false;
  /* Find the tight bounding box of known cells ('.' or '#') so surrounding '?'
   * borders are trimmed before allocating nav buffers. */
  const uint16_t max_ms = 128; /* Allow trimmed maps up to 128x128 regardless of g_cfg.map_size */
  int minx = 0x7fffffff, maxx = -1, miny = 0x7fffffff, maxy = -1;
  int x = 0, y = 0;
  for (const char *s = ascii; *s; ++s) {
    if (*s == '\n') {
      if (x > 0) { y++; x = 0; }
    } else if (*s == '?' || *s == '.' || *s == '#') {
      if (*s == '.' || *s == '#') {
        if (x < minx) minx = x;
        if (x > maxx) maxx = x;
        if (y < miny) miny = y;
        if (y > maxy) maxy = y;
      }
      x++;
    }
  }
  if (maxx < 0) {
    logf("[API] ultra_nav_load_map: invalid map (no known cells)");
    return false;
  }
  const uint16_t cols = (uint16_t)(maxx - minx + 1);
  const uint16_t rows = (uint16_t)(maxy - miny + 1);
  if (cols > max_ms || rows > max_ms) {
    logf("[API] ultra_nav_load_map: invalid map (trimmed map larger than 128x128)");
    return false;
  }
  const size_t stride = (size_t)cols + 1; /* cols chars + '\n' */
  char *trimmed = (char *)malloc((size_t)rows * stride + 1);
  if (!trimmed) {
    logf("[API] ultra_nav_load_map: trim buffer alloc failed");
    return false;
  }
  for (uint16_t r = 0; r < rows; ++r) {
    memset(trimmed + r * stride, '?', cols);
    trimmed[r * stride + cols] = '\n';
  }
  trimmed[(size_t)rows * stride] = '\0';

  x = 0; y = 0;
  for (const char *s = ascii; *s; ++s) {
    if (*s == '\n') {
      if (x > 0) { y++; x = 0; }
      if (y > maxy) break;
    } else if (*s == '?' || *s == '.' || *s == '#') {
      if (y >= miny && y <= maxy && x >= minx && x <= maxx)
        trimmed[(size_t)(y - miny) * stride + (size_t)(x - minx)] = *s;
      x++;
    }
  }

  /* (Re-)allocate nav buffers for the trimmed map dimensions */
  if (!allocNavFor(cols, rows)) {
    free(trimmed);
    return false;
  }
  const bool ok = g_nav.loadMapAscii(trimmed);
  free(trimmed);
  if (!ok) {
    logf("[API] ultra_nav_load_map: loadMapAscii failed");
    freeNavBuffers();
  }
  return ok;
}

bool ultra_nav_use_current_map(void) {
  if (!g_begun || !g_map_allocated)
    return false;
  /* Compute the trimmed bounding box of the mapper's built grid so we can size nav
   * buffers to the actual mapped area, not the worst-case map_size square. */
  const UltraGrid &src = g_core.grid();
  const int sw = (int)src.width(), sh = (int)src.height();
  int minx = sw, maxx = -1, miny = sh, maxy = -1;
  for (int y = 0; y < sh; ++y)
    for (int x = 0; x < sw; ++x)
      if (src.get(x, y) != CELL_UNKNOWN) {
        if (x < minx) minx = x;
        if (x > maxx) maxx = x;
        if (y < miny) miny = y;
        if (y > maxy) maxy = y;
      }
  if (maxx < 0) {
    logf("[API] ultra_nav_use_current_map: mapper grid has no known cells");
    return false;
  }
  const uint16_t tcols = (uint16_t)(maxx - minx + 1);
  const uint16_t trows = (uint16_t)(maxy - miny + 1);
  if (!allocNavFor(tcols, trows))
    return false;
  const bool ok = g_nav.loadFromGrid(src); /* adopt the mapper's just-built grid (trimmed) */
  if (!ok) {
    logf("[API] ultra_nav_use_current_map: loadFromGrid failed");
    freeNavBuffers();
  }
  return ok;
}

int ultra_nav_take_event(void) {
  if (!g_begun)
    return 0;
  return g_nav.takeEvent();
}

int ultra_nav_get_path(int32_t *out_xy, int max_pairs) {
  if (!g_begun || !out_xy || max_pairs <= 0)
    return 0;
  int n = g_nav.pathLen();
  if (n > max_pairs)
    n = max_pairs;
  for (int i = 0; i < n; ++i) {
    int x = 0, y = 0;
    g_nav.pathAt(i, x, y);
    out_xy[2 * i] = x;
    out_xy[2 * i + 1] = y;
  }
  return n;
}

bool ultra_nav_set_position(int32_t x, int32_t y, float map_yaw_rad) {
  if (!g_begun)
    return false;
  const bool ok = g_nav.setPosition((int)x, (int)y, (double)map_yaw_rad);
  {
    static char pmsg[80];
    snprintf(pmsg, sizeof(pmsg), "[API] nav_set_position(%ld,%ld yaw=%.3f) -> %s",
             (long)x, (long)y, (double)map_yaw_rad, ok ? "OK" : "FAIL");
    logf(pmsg);
  }
  return ok;
}

bool ultra_nav_target_valid(int32_t x, int32_t y) {
  if (!g_begun)
    return false;
  return g_nav.targetValid((int)x, (int)y);
}

bool ultra_nav_set_target(int32_t x, int32_t y) {
  if (!g_begun)
    return false;
  const bool ok = g_nav.setTarget((int)x, (int)y);
  {
    static char tmsg[64];
    snprintf(tmsg, sizeof(tmsg), "[API] nav_set_target(%ld,%ld) -> %s  nav_state=%s",
             (long)x, (long)y, ok ? "OK" : "FAIL",
             ultra_nav_state_name((uint8_t)g_nav.state()));
    logf(tmsg);
  }
  return ok;
}

bool ultra_nav_start_scan(void) {
  if (!g_begun)
    return false;
  const bool ok = g_nav.startFullScan();
  {
    static char smsg[64];
    snprintf(smsg, sizeof(smsg), "[API] nav_start_scan() -> %s  nav_state=%s",
             ok ? "OK" : "FAIL", ultra_nav_state_name((uint8_t)g_nav.state()));
    logf(smsg);
  }
  return ok;
}

bool ultra_nav_stop(void) {
  if (!g_begun)
    return false;
  g_nav.stop();
  logf("[API] nav_stop() called");
  return true;
}

float ultra_nav_map_yaw_rad(void) {
  if (!g_begun || !g_nav_allocated)
    return 0.0f;
  return static_cast<float>(g_nav.mapYaw());
}

const char *ultra_nav_state_name(uint8_t state) {
  switch ((NavState)state) {
  case NavState::AWAITING_POSITION: return "AWAITING_POSITION";
  case NavState::CORNER_ALIGN: return "CORNER_ALIGN";
  case NavState::IDLE: return "IDLE";
  case NavState::PLANNING: return "PLANNING";
  case NavState::TURNING: return "TURNING";
  case NavState::MOVING: return "MOVING";
  case NavState::OBSTACLE_DETECTED: return "OBSTACLE_DETECTED";
  case NavState::REPLANNING: return "REPLANNING";
  case NavState::ARRIVED: return "ARRIVED";
  case NavState::FULL_SCAN_PLANNING: return "FULL_SCAN_PLANNING";
  case NavState::RETURNING_TO_BASE: return "RETURNING_TO_BASE";
  case NavState::STOPPED: return "STOPPED";
  case NavState::PAUSED: return "PAUSED";
  }
  return "?";
}

} /* extern "C" */
