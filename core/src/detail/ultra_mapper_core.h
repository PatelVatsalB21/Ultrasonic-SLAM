/* ultra_mapper_core.h — the mapper state machine core (C++ internal), being ported
 * incrementally from ultra_mapper.hpp.
 *
 * ===========================================================================
 *  STATUS: INTEGRATION SCAFFOLD (2026-06-26). NOT yet full sim-parity.
 *  Ported & faithful: IDLE (yaw capture) -> MOVE_FORWARD (heading-locked straight
 *  drive + pose-anchored block commit marking cells FREE + front-wall stop) -> STOPPED.
 *  STUBBED (route to STOPPED, marked TODO): CHECK_CORNER, FIND_SPACE, MOVE_DOWN,
 *  NEXT_ROW, RE_ENTRY_RECOVERY, EXPLORE_UNKNOWN — i.e. the serpentine, side-wall
 *  marking (markParallelWalls), segment-fill, and the drift suite (wall-snap / monitored
 *  lock / slip) are NOT here yet. Until they are, the produced map is a single swept row,
 *  verified structurally in the harness — NOT diffed against the sim map_output.txt.
 *  The full map-diff gate (docs/15 §2) turns on when the remaining states land.
 * ===========================================================================
 *
 * Pure compute: consumes the 5 reduced sensor distances + fused yaw + signed odom each
 * tick and returns a drive command. No ROS, no allocation (grid over a caller buffer).
 */
#ifndef ULTRA_MAPPER_CORE_H
#define ULTRA_MAPPER_CORE_H

#include "ultra_blockgate.h"
#include "ultra_config.h"
#include "ultra_grid.h"
#include "ultra_lattice.h"
#include "ultra_pose.h"
#include "ultra_sensor.h"
#include "ultra_types.h"
#include <cmath>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>
#include <utility>

/* Local PI constants — M_PI is NOT guaranteed under strict -std=c++17 / MSVC. */
#ifndef ULTRA_PI
#define ULTRA_PI 3.14159265358979323846
#define ULTRA_HALF_PI 1.57079632679489661923
#endif

/* Full state set (matches ultra_mapper.hpp MapperState) for forward-compat; only a
 * subset is implemented yet (see header banner). */
enum class MapperState {
  IDLE,
  MOVE_FORWARD,
  CHECK_CORNER,
  FIND_SPACE,
  MOVE_DOWN,
  NEXT_ROW,
  RE_ENTRY_RECOVERY,
  EXPLORE_UNKNOWN,
  CORNER_ALIGN,
  STOPPED,
  PAUSED
};

#ifndef ULTRA_DRIVECMD_DEFINED
#define ULTRA_DRIVECMD_DEFINED
struct DriveCmd {
  double lin = 0.0;
  double ang = 0.0;
};
#endif

class UltraMapperCore {
public:
  void setLogCallback(void (*cb)(const char*)) { log_cb_ = cb; }
  
  /* Bind config + grid buffer; place the robot at the grid centre. Returns false if the
   * buffer can't hold a map_size x map_size grid. */
  bool begin(const ultra_config_t &cfg, uint8_t *grid_buf, size_t grid_buflen) {
    const uint16_t n = cfg.map_size ? cfg.map_size : 64;
    return begin(cfg, grid_buf, grid_buflen, n, n);
  }

  /* HYBRID (docs/19): init a non-square band grid (band_cols × band_rows) instead of the
   * map_size square. The FSM is identical; only the working buffer's shape differs. */
  bool begin(const ultra_config_t &cfg, uint8_t *grid_buf, size_t grid_buflen, uint16_t gw,
             uint16_t gh) {
    cfg_ = cfg;
    if (!grid_.init(gw, gh, grid_buf, grid_buflen))
      return false;
    curr_x_ = gw / 2;
    curr_y_ = gh / 2;
    gate_.oneblock_m = cfg.oneblock_dist_m;
    gate_.forward_brake_margin_m = cfg.forward_brake_margin_m;
    gate_.step_down_brake_margin_m = cfg.step_down_brake_margin_m;
    gate_.enc_block_target = cfg.oneblock_dist_m;
    gate_.pose_anchored_blocks = cfg.pose_anchored_blocks;
    lat_.oneblock_m = cfg.oneblock_dist_m;
    state_ = MapperState::IDLE;
    pause_requested_ = false;
    resume_state_ = MapperState::IDLE;
    ex_external_mode_ = false;
    ex_need_plan_ = false;
    ex_ext_done_ = false;
    ex_ext_xy_ = nullptr;
    ex_ext_cap_ = 0;
    return true;
  }

  /* Hybrid external EXPLORE_UNKNOWN: browser/server runs frontier BFS+Dijkstra on the global
   * map and feeds local-band-relative (x,y) waypoints into `xy_buf` (2*max_wps ints). */
  bool enableExternalExplore(int32_t *xy_buf, int max_wps) {
    if (!xy_buf || max_wps < 2)
      return false;
    ex_ext_xy_ = xy_buf;
    ex_ext_cap_ = max_wps;
    ex_external_mode_ = true;
    ex_need_plan_ = false;
    ex_ext_done_ = false;
    return true;
  }

  bool exploreNeedsPlan() const {
    return ex_external_mode_ && state_ == MapperState::EXPLORE_UNKNOWN && ex_need_plan_;
  }

  bool setExternalExplorePath(const int32_t *local_xy, int count) {
    if (!ex_external_mode_ || !ex_ext_xy_ || !local_xy || count < 2)
      return false;
    const int n = (count <= ex_ext_cap_) ? count : ex_ext_cap_;
    for (int i = 0; i < n * 2; ++i)
      ex_ext_xy_[i] = local_xy[i];
    explore_path_len_ = n;
    explore_path_index_ = 1;
    ex_need_plan_ = false;
    ex_ext_done_ = false;
    explore_phase_ = 1;
    logEvent("EXPLORE_UNKNOWN: external path received len=%d from (%d,%d) to (%d,%d)",
             n, curr_x_, curr_y_, (int)ex_ext_xy_[2 * (n - 1)], (int)ex_ext_xy_[2 * (n - 1) + 1]);
    return true;
  }

  void setExternalExploreDone() {
    if (!ex_external_mode_)
      return;
    ex_need_plan_ = false;
    ex_ext_done_ = true;
    explore_path_len_ = 0;
  }
  int exploreStartDirPublic() const { return exploreStartDir(current_yaw_); }

  /* Cooperative pause / breakpoint interface */
  void requestPause() {
    pause_requested_ = true;
    if (state_ == MapperState::IDLE || state_ == MapperState::STOPPED) {
      resume_state_ = state_;
      state_ = MapperState::PAUSED;
      pause_requested_ = false;
      logEvent("[MAP] Immediate pause in stationary state %d", (int)resume_state_);
    }
  }
  bool isPaused() const { return state_ == MapperState::PAUSED; }
  bool isPauseRequested() const { return pause_requested_; }
  void cancelPauseRequest() { pause_requested_ = false; }
  void resume() {
    pause_requested_ = false;
    if (state_ == MapperState::PAUSED) {
      logEvent("[MAP] Resuming from PAUSED -> %d", (int)resume_state_);
      state_ = resume_state_;
    }
  }

  /* Bytes of caller scratch needed by EXPLORE_UNKNOWN for a map_size×map_size arena.
   * Pre-allocated ONCE at init (docs/09 §6.3); never per-solve. Layout (4-byte-first for
   * alignment): dist[float,N*4] | heap_cost[float,CAP] | bfs_q[int32,N] | path[int32,N] |
   * heap_id[int32,CAP] | pdir[u8,N*4] | bfs_seen[u8,N] | targeted[u8,N].   N=ms², CAP=N*4. */
  static constexpr size_t exploreScratchBytes(uint16_t map_size) {
    const size_t N = (size_t)map_size * map_size;
    const size_t CAP = N * 4;
    return N * 4 * sizeof(float)   /* dist  */ + CAP * sizeof(float) /* heap_cost */ +
           N * sizeof(int32_t)     /* bfs_q */ + N * sizeof(int32_t) /* path      */ +
           CAP * sizeof(int32_t)   /* heap_id */ + N * 4 /* pdir */ + N /* seen */ + N /* tgt */;
  }

  /* Bind the EXPLORE_UNKNOWN scratch. Must be called after begin() and before EXPLORE is
   * reached; returns false if buf is too small. Zero-heap: the core only carves pointers. */
  bool bindExploreScratch(uint8_t *buf, size_t len) {
    const uint16_t ms = cfg_.map_size ? cfg_.map_size : 64;
    if (!buf || len < exploreScratchBytes(ms))
      return false;
    const size_t N = (size_t)ms * ms;
    const size_t CAP = N * 4;
    uint8_t *p = buf;
    auto take = [&](size_t bytes) { uint8_t *r = p; p += bytes; return r; };
    ex_dist_ = reinterpret_cast<float *>(take(N * 4 * sizeof(float)));
    ex_heap_cost_ = reinterpret_cast<float *>(take(CAP * sizeof(float)));
    ex_bfs_q_ = reinterpret_cast<int32_t *>(take(N * sizeof(int32_t)));
    ex_path_ = reinterpret_cast<int32_t *>(take(N * sizeof(int32_t)));
    ex_heap_id_ = reinterpret_cast<int32_t *>(take(CAP * sizeof(int32_t)));
    ex_pdir_ = take(N * 4);
    ex_bfs_seen_ = take(N);
    ex_targeted_ = take(N);
    ex_cap_ = (int32_t)CAP;
    for (size_t i = 0; i < N; ++i)
      ex_targeted_[i] = 0;
    ex_bound_ = true;
    return true;
  }

  void start() {
    active_ = true;
    state_ = MapperState::IDLE;   /* BUG-FIX: reset from STOPPED so FSM can restart */
    lattice_anchored_ = false;
    initial_yaw_captured_ = false; /* re-capture yaw on fresh start */
    corner_align_done_ = false;
    idle_us_sample_count_ = 0;
    obs_confirm_ = 0;
    obs_confirm_front_ = 0;
    obs_confirm_right_diag_ = 0;
    obs_confirm_left_diag_ = 0;
    re_entry_ = false;
    recovery_blocks_ = 0;
    recovery_phase_ = 0;
    recovery_stall_ticks_ = 0;
    recovery_stall_odom_ = 0.0;
    /* Reset drift/slip state so a second mapping run starts clean */
    mapper_blocks_since_turn_ = 99;
    mapper_last_perp_wall_seen_ = false;
    mapper_last_perp_e_ = 0.0;
    mapper_slip_cross_fired_ = false;
    mapper_slip_bodyleft_per_m_ = 0.0;
    mapper_slip_samples_ = 0;
    yaw_corr_offset_ = 0.0;
    heading_integral_ = 0.0;
    heading_lock_odom_ = -999.0;
    turn_ticks_ = 0;
    turn_stall_ticks_ = 0;
    turn_prev_yaw_ = 0.0;
    last_turn_stalled_ = false;
    resetSideSamples();
    side_l_wall_ticks_ = 0;
    side_r_wall_ticks_ = 0;
    mark_row_start_pending_ = false;
    find_space_used_ = false;
    explore_used_ = false;
    resetFindSpaceTrackers(true);
    re_entry_ever_ = false;
    recovery_ever_ = false;
  }
  bool cornerAlignDone() const { return corner_align_done_; }
  void stop() {
    active_ = false;
    finalize();
  }

  /* Live-update the tunable parameters (calibration). Keeps the grid + explore scratch and
   * the FSM state; only the config values change. map_size is ignored here (no realloc). */
  void setConfig(const ultra_config_t &cfg) {
    cfg_ = cfg;
    gate_.oneblock_m = cfg.oneblock_dist_m;
    gate_.forward_brake_margin_m = cfg.forward_brake_margin_m;
    gate_.step_down_brake_margin_m = cfg.step_down_brake_margin_m;
    gate_.pose_anchored_blocks = cfg.pose_anchored_blocks;
    lat_.oneblock_m = cfg.oneblock_dist_m;
  }
  const ultra_config_t &config() const { return cfg_; }

  MapperState state() const { return state_; }
  int cx() const { return curr_x_; }
  int cy() const { return curr_y_; }
  const UltraGrid &grid() const { return grid_; }

  /* ── HYBRID support (docs/19) — additive, non-FSM ──────────────────────────────
   * An external HybridSession scrolls a bounded band window over a huge room by (a) reading/
   * writing band cells via gridMut() and (b) renumbering the mapper's persistent CELL coordinates
   * with shiftCoords() so the car stays inside the band. The metric pose mapping is invariant under
   * the shift (curr and the lattice origin move together, so cellToIdealPose/poseToCell are
   * unchanged), so the FSM continues seamlessly — no state-machine logic is touched. These are
   * inert in offline mode (never called). See the byte-parity gate in host_main testHybrid*. */
  UltraGrid &gridMut() { return grid_; }
  void releaseGrid() { grid_.reset(); }
  void shiftCoords(int dx, int dy) {
    curr_x_ += dx;
    curr_y_ += dy;
    row_start_x_ += dx;
    lat_.origin_x += dx;
    lat_.origin_y += dy;
    if (ex_external_mode_ && ex_ext_xy_) {
      for (int i = 0; i < explore_path_len_; ++i) {
        ex_ext_xy_[2 * i] += dx;
        ex_ext_xy_[2 * i + 1] += dy;
      }
    }
  }

  bool findSpaceUsed() const { return find_space_used_; }
  bool exploreUsed() const { return explore_used_; }
  bool reEntryUsed() const { return re_entry_ever_; }
  bool recoveryUsed() const { return recovery_ever_; }

  /* One tick. us[] = reduced distances per ultra_sensor_id_t; yaw = fused heading;
   * odom = signed forward metres. Returns the drive command. */
    DriveCmd step(const double us[US_COUNT], double yaw_rad, double odom_m) {
    current_yaw_ = norm(yaw_rad + yaw_corr_offset_);
    last_odom_m_ = odom_m;
    pose_.update(odom_m, current_yaw_);
    for (int i = 0; i < US_COUNT; ++i)
      us_[i] = us[i];

    if (heading_locked_ && (state_ == MapperState::MOVE_FORWARD || state_ == MapperState::MOVE_DOWN ||
                            state_ == MapperState::FIND_SPACE || state_ == MapperState::RE_ENTRY_RECOVERY)) {
        const double thr = cfg_.iterable_dist + cfg_.parallel_extra_margin;
        side_total_ticks_++;
        if (us_[US_LEFT] < thr) side_l_wall_ticks_++;
        if (us_[US_RIGHT] < thr) side_r_wall_ticks_++;
        if (state_ == MapperState::MOVE_FORWARD) {
          recordSideSamples(odom_m);
        }
    }

    DriveCmd cmd;
    switch (state_) {
    case MapperState::IDLE:
      cmd = stepIdle();
      break;
    case MapperState::MOVE_FORWARD:
      cmd = stepMoveForward(odom_m);
      break;
    case MapperState::CHECK_CORNER:
      cmd = stepCheckCorner();
      break;
    case MapperState::MOVE_DOWN:
      cmd = stepMoveDown(odom_m);
      break;
    case MapperState::FIND_SPACE:
      cmd = stepFindSpace(odom_m);
      break;
    case MapperState::EXPLORE_UNKNOWN:
      cmd = stepExplore(odom_m);
      break;
    case MapperState::CORNER_ALIGN:
      cmd = stepCornerAlign();
      break;
    case MapperState::NEXT_ROW:
      cmd = stepNextRow();
      break;
    case MapperState::RE_ENTRY_RECOVERY:
      cmd = stepReEntryRecovery(odom_m);
      break;
    case MapperState::PAUSED:
      cmd = DriveCmd{0.0, 0.0};
      break;
    default: /* STOPPED: halt */
      cmd = DriveCmd{0.0, 0.0};
      break;
    }
    last_cmd_ = cmd;
    return cmd;
  }

private:
  bool checkPauseRequest(MapperState next_state) {
    if (pause_requested_) {
      pause_requested_ = false;
      resume_state_ = next_state;
      state_ = MapperState::PAUSED;
      logEvent("[MAP] Safe breakpoint reached: entering PAUSED (resume_state=%d)", (int)resume_state_);
      return true;
    }
    return false;
  }

  /* ── IDLE: capture the grid-defining heading, then begin the first sweep ──── */
  DriveCmd stepIdle() {
    if (!initial_yaw_captured_) {
      //For Sim only
      /* snap to the nearest world axis if within 5deg (kills spawn-settle jitter) */
      // const double q = ULTRA_HALF_PI;
      // const double nearest = std::round(current_yaw_ / q) * q;
      // initial_yaw_ = (std::fabs(norm(current_yaw_ - nearest)) < (5.0 * ULTRA_PI / 180.0))
      //                    ? nearest
      //                    : current_yaw_;
      initial_yaw_ = current_yaw_;
      initial_yaw_captured_ = true;
    }
    if (!active_)
      return DriveCmd{0.0, 0.0};

    /* anchor the lattice ONCE: grid +X = initial heading, origin cell = current cell, at
     * the current (spawn) pose. Boot corner-align refines pose_start_ analytically below;
     * if it's disabled or finds no walls, the spawn pose stands. */
    if (!lattice_anchored_) {
      lat_.initial_yaw = initial_yaw_;
      lat_.pose_start_x = pose_.pose_x;
      lat_.pose_start_y = pose_.pose_y;
      lat_.origin_x = curr_x_;
      lat_.origin_y = curr_y_;
      grid_.set(curr_x_, curr_y_, CELL_FREE); /* start cell is free */
      last_commit_x_ = pose_.pose_x;
      last_commit_y_ = pose_.pose_y;
      last_commit_valid_ = true;
      lattice_anchored_ = true;
    }

    /* Boot calibration: measure the start-corner walls and pin the lattice to the real
     * room BEFORE any sweep (bounds gyro/odom drift on hardware). Runs once. */
    if (cfg_.corner_align_enable && !corner_align_done_) {
      corner_phase_ = 0;
      state_ = MapperState::CORNER_ALIGN;
      return DriveCmd{0.0, 0.0};
    }

    /* Begin the first sweep. Faithful port of ROS ultra_mapper.hpp IDLE step_is_cw_ logic:
     * detect which side has a wall (distance < iterable_dist) and step AWAY from it.
     * Sample L/R over 5 ticks (extending once to 10 ticks if both sides appear open, so
     * stationary 1.00m timeouts cannot invert sweep_vertical_dir), and prefer valid finite
     * echoes (< 0.95m) over 1.00m timeouts when computing the side median. */
    if (idle_us_sample_count_ < 10) {
      idle_us_samples_l_[idle_us_sample_count_] = us_[US_LEFT];
      idle_us_samples_r_[idle_us_sample_count_] = us_[US_RIGHT];
      idle_us_sample_count_++;
      if (idle_us_sample_count_ < 5) {
        return DriveCmd{0.0, 0.0};
      }
    }
    const double left_med = ultraMedianValidRange(idle_us_samples_l_, idle_us_sample_count_);
    const double right_med = ultraMedianValidRange(idle_us_samples_r_, idle_us_sample_count_);
    if (idle_us_sample_count_ < 10 && left_med >= cfg_.iterable_dist && right_med >= cfg_.iterable_dist) {
      return DriveCmd{0.0, 0.0};
    }
    idle_us_sample_count_ = 0;
    obs_confirm_ = 0;
    obs_confirm_front_ = 0;
    obs_confirm_right_diag_ = 0;
    obs_confirm_left_diag_ = 0;

    direction_ = DIR_RIGHT; /* first sweep always starts grid +X (initial heading) */
    {
      const bool right_wall = right_med < cfg_.iterable_dist;
      const bool left_wall  = left_med  < cfg_.iterable_dist;
      if (right_wall && !left_wall) {
        sweep_vertical_dir_ = 1;   /* wall on right -> step LEFT (CCW of forward, grid +Y) */
        logEvent("IDLE: right wall detected (R=%.2fm < %.2fm), stepping LEFT (sweep_vertical_dir=+1)",
                 right_med, cfg_.iterable_dist);
      } else if (left_wall && !right_wall) {
        sweep_vertical_dir_ = -1;  /* wall on left  -> step RIGHT (CW of forward, grid -Y) */
        logEvent("IDLE: left wall detected (L=%.2fm < %.2fm), stepping RIGHT (sweep_vertical_dir=-1)",
                 left_med, cfg_.iterable_dist);
      } else {
        /* Both blocked or neither blocked: fall back to more-open side */
        sweep_vertical_dir_ = (left_med >= right_med) ? 1 : -1;
        logEvent("IDLE: no clear wall side (L=%.2fm R=%.2fm thr=%.2fm), falling back to more-open side (sweep_vertical_dir=%d)",
                 left_med, right_med, cfg_.iterable_dist, sweep_vertical_dir_);
      }
    }
    target_yaw_ = sweepYaw();
    heading_locked_ = false;
    state_ = MapperState::MOVE_FORWARD;
    return DriveCmd{0.0, 0.0};
  }

  /* ── MOVE_FORWARD: heading-lock, drive straight, pose-anchored block commit ── */
  DriveCmd stepMoveForward(double odom_m) {
    if (heading_locked_) {
      bool front_blocked = us_[US_FRONT] <= cfg_.min_safe_dist;
      /* Increase diagonal hard limit to 1.0x (was 0.5x). Pointed corners / slanted
       * walls bounce ultrasonic echoes away, so the sensor often sees it late. 
       * Requiring it to get within 7.5cm meant the bumper hit first. */
      double diag_hard_limit = cfg_.min_safe_dist_front * 1.25;
      double corner_safe_dist = 0.25;
      bool front_in_reach = us_[US_FRONT] <= cfg_.corner_front_block_max_m;
      
      bool right_corner = front_in_reach &&
                          us_[US_FRONT_RIGHT] <= corner_safe_dist &&
                          us_[US_FRONT] > us_[US_FRONT_RIGHT] &&
                          us_[US_RIGHT] >= us_[US_FRONT_RIGHT] * 2.0;
      bool left_corner = front_in_reach &&
                         us_[US_FRONT_LEFT] <= corner_safe_dist &&
                         us_[US_FRONT] > us_[US_FRONT_LEFT] &&
                         us_[US_LEFT] >= us_[US_FRONT_LEFT] * 2.0;
      bool right_diag_emerg = us_[US_FRONT_RIGHT] <= diag_hard_limit &&
                              us_[US_RIGHT] >= us_[US_FRONT_RIGHT] * 2.0;
      bool left_diag_emerg = us_[US_FRONT_LEFT] <= diag_hard_limit &&
                             us_[US_LEFT] >= us_[US_FRONT_LEFT] * 2.0;
      /* ── Inward (concave) corner: diagonal is close AND closer than front AND
       * closer than the perpendicular side sensor.
       *
       * The 45° geometry means a wall running *parallel* to the car always reads
       * FARTHER on the diagonal sensor than on the perpendicular side sensor
       * (d_diag = d_side / cos45° ≈ 1.41 × d_side), so FR < R is FALSE for a
       * plain parallel wall regardless of how near or far that wall is.  At a
       * concave (inward) corner the wall segment cuts across the diagonal path,
       * making FR genuinely closer than R, which satisfies FR < R.
       *
       * The existing guards (right_corner / right_diag_emerg) all require
       * R >= FR * 2 (side wide open).  This case fires for any side reading –
       * open sides (U-shaped room mouth), narrow corridors, or anything in
       * between – as long as the diagonal is truly closer than the side. */
      bool right_inward_corner = us_[US_FRONT_RIGHT] <= cfg_.min_safe_dist_front &&
                                 us_[US_FRONT_RIGHT] <  us_[US_FRONT] * 0.75 &&
                                 us_[US_FRONT_RIGHT] <  us_[US_RIGHT];
      bool left_inward_corner  = us_[US_FRONT_LEFT]  <= cfg_.min_safe_dist_front &&
                                 us_[US_FRONT_LEFT]  <  us_[US_FRONT] * 0.75 &&
                                 us_[US_FRONT_LEFT]  <  us_[US_LEFT];
      bool right_diag_blocked = right_corner || right_diag_emerg || right_inward_corner;
      bool left_diag_blocked  = left_corner  || left_diag_emerg  || left_inward_corner;
      bool diag_blocked = right_diag_blocked || left_diag_blocked;

      obs_confirm_front_      = front_blocked      ? (obs_confirm_front_ + 1)      : 0;
      obs_confirm_right_diag_ = right_diag_blocked ? (obs_confirm_right_diag_ + 1) : 0;
      obs_confirm_left_diag_  = left_diag_blocked  ? (obs_confirm_left_diag_ + 1)  : 0;

      const int req_ticks = (int)cfg_.obstacle_confirm_ticks;
      const bool confirmed_front = (obs_confirm_front_ >= req_ticks);
      const bool confirmed_diag  = (obs_confirm_right_diag_ >= req_ticks) ||
                                   (obs_confirm_left_diag_ >= req_ticks);

      if (front_blocked || diag_blocked) {
          if (!confirmed_front && !confirmed_diag)
            return DriveCmd{0.0, 0.0};
          obs_confirm_ = 0;
          obs_confirm_front_ = 0;
          obs_confirm_right_diag_ = 0;
          obs_confirm_left_diag_ = 0;
          
          if (diag_blocked) {
            logEvent("MOVE_FORWARD: diag blocked (rc=%d lc=%d rde=%d lde=%d ric=%d lic=%d) [FR=%.2f R=%.2f FL=%.2f L=%.2f F=%.2f]",
                     right_corner, left_corner, right_diag_emerg, left_diag_emerg,
                     right_inward_corner, left_inward_corner,
                     us_[US_FRONT_RIGHT], us_[US_RIGHT], us_[US_FRONT_LEFT], us_[US_LEFT], us_[US_FRONT]);
          } else {
            logEvent("MOVE_FORWARD: front blocked (%.2fm <= %.2fm)", us_[US_FRONT], cfg_.min_safe_dist);
          }

          if (tryCommitRoundoff(false, odom_m)) {
            if (re_entry_)
              recovery_blocks_++;
          }

          int wx, wy;
          cellAhead(wx, wy);
          grid_.set(wx, wy, CELL_WALL);

          if (mark_row_start_pending_) {
            if (kSideEvalBlocking && side_total_ticks_ < kMinSideEvalTicks) {
              return DriveCmd{0.0, 0.0};
            }
            markParallelWallsAt(curr_x_, curr_y_);
            mark_row_start_pending_ = false;
          }

          if (!re_entry_) {
            const int sx = row_start_x_ + ((direction_ == DIR_RIGHT) ? -1 : 1);
            if (grid_.inBounds(sx, curr_y_) && grid_.get(sx, curr_y_) == CELL_UNKNOWN)
              grid_.set(sx, curr_y_, CELL_WALL);
          }
        /* If this row was a re-entry (drove into an alcove that continued the previous row's
         * direction), back out of it via RE_ENTRY_RECOVERY; otherwise step down normally. */
        if (re_entry_) {
          recovery_phase_ = 0;
          logEvent("MOVE_FORWARD: stopping for wall, switching to RE_ENTRY_RECOVERY");
          if (checkPauseRequest(MapperState::RE_ENTRY_RECOVERY))
            return DriveCmd{0.0, 0.0};
          state_ = MapperState::RE_ENTRY_RECOVERY;
        } else {
          logEvent("MOVE_FORWARD: stopping for wall, switching to CHECK_CORNER");
          if (checkPauseRequest(MapperState::CHECK_CORNER))
            return DriveCmd{0.0, 0.0};
          scan_wait_ = 0;
          side_clear_count_ = 0;
          state_ = MapperState::CHECK_CORNER;
        }
        heading_locked_ = false;
        return DriveCmd{0.0, 0.0};
      } else {
        obs_confirm_ = 0;
        obs_confirm_front_ = 0;
        obs_confirm_right_diag_ = 0;
        obs_confirm_left_diag_ = 0;
      }
    }
    const int cx0 = curr_x_;
    DriveCmd cmd = driveAndCommit(false, odom_m);
    if (curr_x_ != cx0 && re_entry_)
      recovery_blocks_++; /* count the re-entry row's blocks (to back-track in recovery) */
    return cmd;
  }

  /* ── CHECK_CORNER: is there room to step down? side sensor vs iterable_dist ── */
  DriveCmd stepCheckCorner() {
    const double side = us_[stepDownSensor()];
    const double hysteresis = 0.05; /* 5cm deadband to filter sensor noise */
    if (side < (cfg_.iterable_dist - hysteresis)) {
      obs_confirm_++;
    } else if (side > (cfg_.iterable_dist + hysteresis)) {
      side_clear_count_++;
    }

    scan_wait_++;
    if (scan_wait_ < (int)cfg_.wait_scan_ticks) {
      return DriveCmd{0.0, 0.0};
    }

    /* Require clear confirmation (at least 2 more blocked votes than clear votes when
     * sampling over >=4 ticks) to switch to FIND_SPACE. If uncertain, proceed to MOVE_DOWN
     * because MOVE_DOWN has an active front collision sensor guard that safely aborts into
     * FIND_SPACE if an obstacle is actually present, avoiding costly false backtracks. */
    const int margin = (cfg_.wait_scan_ticks >= 4) ? 2 : 1;
    bool blocked = (obs_confirm_ >= side_clear_count_ + margin);
    
    logEvent("CHECK_CORNER: scan done over %d ticks (obs=%d clear=%d side=%.2fm blocked=%d)",
             scan_wait_, obs_confirm_, side_clear_count_, side, (int)blocked);

    obs_confirm_ = 0;
    side_clear_count_ = 0;
    scan_wait_ = 0;

    if (blocked) {
      logEvent("CHECK_CORNER: side blocked -> switching to FIND_SPACE");
      direction_ = (direction_ == DIR_RIGHT) ? DIR_LEFT : DIR_RIGHT;
      target_yaw_ = sweepYaw();
      side_clear_count_ = 0;
      previous_iter_find_space_ = false;
      heading_locked_ = false;
      resetFindSpaceTrackers(true);
      find_space_used_ = true;
      if (checkPauseRequest(MapperState::FIND_SPACE))
        return DriveCmd{0.0, 0.0};
      state_ = MapperState::FIND_SPACE;
      return DriveCmd{0.0, 0.0};
    }
    logEvent("CHECK_CORNER: side open (majority over %d ticks) -> switching to MOVE_DOWN", cfg_.wait_scan_ticks);
    previous_iter_find_space_ = false;
    target_yaw_ = stepDownYaw();
    heading_locked_ = false;
    if (checkPauseRequest(MapperState::MOVE_DOWN))
      return DriveCmd{0.0, 0.0};
    state_ = MapperState::MOVE_DOWN;
    return DriveCmd{0.0, 0.0};
  }

  /* ── MOVE_DOWN: turn to the step-down heading, advance one cell in +Y, reverse ── */
  DriveCmd stepMoveDown(double odom_m) {
    if (heading_locked_) {
      bool front_blocked = us_[US_FRONT] <= cfg_.min_safe_dist;
      if (front_blocked) {
        if (++obs_confirm_ < (int)cfg_.obstacle_confirm_ticks)
          return DriveCmd{0.0, 0.0};
        obs_confirm_ = 0;
        
        logEvent("MOVE_DOWN: front blocked (%.2fm <= %.2fm)", us_[US_FRONT], cfg_.min_safe_dist);

        const bool committed_short = tryCommitRoundoff(true, odom_m);

        /* Robot is facing stepDownYaw() (+sweep_vertical_dir_ in grid Y), NOT sweep direction_! */
        const int wx = curr_x_;
        const int wy = curr_y_ + sweep_vertical_dir_;
        if (grid_.inBounds(wx, wy))
          grid_.set(wx, wy, CELL_WALL);

        if (committed_short && down_committed_) {
          logEvent("MOVE_DOWN: step-down block committed via commit_roundoff, switching to NEXT_ROW");
          down_committed_ = false;
          prev_direction_ = direction_;
          scan_wait_ = 0;
          next_row_phase_ = 0;
          if (checkPauseRequest(MapperState::NEXT_ROW))
            return DriveCmd{0.0, 0.0};
          state_ = MapperState::NEXT_ROW;
          return DriveCmd{0.0, 0.0};
        }
        
        if (previous_iter_find_space_) {
          /* False opening during FIND_SPACE -> MOVE_DOWN -> FIND_SPACE: preserve
           * the prior FIND_SPACE heading so we advance past the false opening rather
           * than reversing back toward the already-searched dead-end wall. */
          fs_failed_x_valid_ = true;
          fs_last_failed_x_ = curr_x_;
          logEvent("MOVE_DOWN: blocked after FIND_SPACE false opening -> resuming FIND_SPACE (dir=%s)",
                   (direction_ == DIR_RIGHT) ? "RIGHT" : "LEFT");
        } else {
          fs_failed_x_valid_ = false;
          logEvent("MOVE_DOWN: blocked, switching to FIND_SPACE");
          direction_ = (direction_ == DIR_RIGHT) ? DIR_LEFT : DIR_RIGHT;
        }
        target_yaw_ = sweepYaw();
        scan_wait_ = 0;
        side_clear_count_ = 0;
        previous_iter_find_space_ = false;
        heading_locked_ = false;
        resetFindSpaceTrackers(false);
        find_space_used_ = true;
        state_ = MapperState::FIND_SPACE;
        return DriveCmd{0.0, 0.0};
      } else {
        obs_confirm_ = 0;
        obs_confirm_front_ = 0;
        obs_confirm_right_diag_ = 0;
        obs_confirm_left_diag_ = 0;
      }
    }
    DriveCmd cmd = driveAndCommit(true, odom_m);
    if (heading_locked_ && last_turn_stalled_) {
      /* Turn to stepDownYaw() stalled severely (> 10 deg error) against a corner wall.
       * Do NOT launch forward into the wall; back-track via FIND_SPACE instead. */
      last_turn_stalled_ = false;
      obs_confirm_ = 0;
      obs_confirm_front_ = 0;
      obs_confirm_right_diag_ = 0;
      obs_confirm_left_diag_ = 0;
      if (previous_iter_find_space_) {
        fs_failed_x_valid_ = true;
        fs_last_failed_x_ = curr_x_;
        logEvent("MOVE_DOWN: turn stalled near corner after FIND_SPACE -> resuming FIND_SPACE (dir=%s)",
                 (direction_ == DIR_RIGHT) ? "RIGHT" : "LEFT");
      } else {
        fs_failed_x_valid_ = false;
        logEvent("MOVE_DOWN: turn stalled near corner -> switching to FIND_SPACE");
        direction_ = (direction_ == DIR_RIGHT) ? DIR_LEFT : DIR_RIGHT;
      }
      target_yaw_ = sweepYaw();
      scan_wait_ = 0;
      side_clear_count_ = 0;
      previous_iter_find_space_ = false;
      heading_locked_ = false;
      resetFindSpaceTrackers(false);
      find_space_used_ = true;
      state_ = MapperState::FIND_SPACE;
      return DriveCmd{0.0, 0.0};
    }
    if (down_committed_) { /* one step-down cell done -> decide the next row in NEXT_ROW */
      logEvent("MOVE_DOWN: step-down block committed, switching to NEXT_ROW");
      down_committed_ = false;
      prev_direction_ = direction_; /* the row just finished */
      scan_wait_ = 0;
      next_row_phase_ = 0;
      if (checkPauseRequest(MapperState::NEXT_ROW))
        return DriveCmd{0.0, 0.0};
      state_ = MapperState::NEXT_ROW;
      return DriveCmd{0.0, 0.0};
    }
    return cmd;
  }

  /* ── NEXT_ROW: decide re-entry vs flip for the next sweep row ──
   * Faithful to ultra_mapper.hpp NEXT_ROW (collapsed onto the core's pose-anchored model:
   * the turn/scan/commit of the sim's later phases are handled by MOVE_FORWARD's
   * driveAndCommit, so only the SAMPLE+DECIDE is here). Robot is facing the step-down
   * heading; the side sensor toward the just-finished row's direction reveals a re-entry
   * path (alcove continuing that direction). A gap > iterable_dist + hysteresis => re-enter
   * (resume previous direction); else flip (normal serpentine). */
  DriveCmd stepNextRow() {
    int check_dir = prev_direction_;
    if (previous_iter_find_space_) {
      check_dir = flipDir(prev_direction_);
    }

    const double dist_check = us_[sideTowardPrevDir(check_dir)];
    if (dist_check > cfg_.iterable_dist + cfg_.reentry_hysteresis) {
      side_clear_count_++;
    } else {
      obs_confirm_++;
    }

    scan_wait_++;
    if (scan_wait_ < (int)cfg_.wait_scan_ticks) {
      return DriveCmd{0.0, 0.0};
    }

    bool re_enter = side_clear_count_ > obs_confirm_;
    
    logEvent("NEXT_ROW: scan done over %d ticks (re_enter=%d clear=%d obs=%d dist=%.2fm)",
             scan_wait_, (int)re_enter, side_clear_count_, obs_confirm_, dist_check);

    scan_wait_ = 0;
    side_clear_count_ = 0;
    obs_confirm_ = 0;

    if (previous_iter_find_space_)
      prev_direction_ = flipDir(prev_direction_);
    previous_iter_find_space_ = false;

    if (re_enter) {
      logEvent("NEXT_ROW: resuming prev direction (re-entry) [majority over %d ticks]", cfg_.wait_scan_ticks);
      direction_ = prev_direction_; /* re-entry: resume the previous direction */
      re_entry_ = true;
      re_entry_ever_ = true;
    } else {
      logEvent("NEXT_ROW: flipping direction (serpentine) [majority over %d ticks]", cfg_.wait_scan_ticks);

      const int dx = (prev_direction_ == DIR_RIGHT) ? 1 : -1;
      const int wx = curr_x_ + dx;
      if (grid_.inBounds(wx, curr_y_) && grid_.get(wx, curr_y_) == CELL_UNKNOWN) {
        grid_.set(wx, curr_y_, CELL_WALL);
        logEvent("NEXT_ROW: marked boundary gap at (%d,%d)", wx, curr_y_);
      }

      direction_ = flipDir(prev_direction_); /* normal serpentine flip */
      re_entry_ = false;
    }
    target_yaw_ = sweepYaw();
    heading_locked_ = false;
    state_ = MapperState::MOVE_FORWARD;
    return DriveCmd{0.0, 0.0};
  }

  /* ── RE_ENTRY_RECOVERY: back out of a mapped alcove to rejoin the main sweep ────
   * Faithful to ultra_mapper.hpp RE_ENTRY_RECOVERY: flip to the recovery (next main-sweep)
   * direction, then drive recovery_blocks_ blocks back across the alcove. An obstacle on the
   * recovery path hands off to EXPLORE_UNKNOWN (or finalize). When the count reaches 0 the
   * robot resumes a normal MOVE_FORWARD row in the recovery direction. */
  DriveCmd stepReEntryRecovery(double odom_m) {
    switch (recovery_phase_) {
    case 0:
      re_entry_ = false;
      recovery_ever_ = true;
      direction_ = flipDir(prev_direction_); /* recovery = next main-sweep direction */
      target_yaw_ = sweepYaw();
      scan_wait_ = 0;
      heading_locked_ = false;
      recovery_stall_ticks_ = 0;
      recovery_stall_odom_ = odom_m;
      recovery_phase_ = 1;
      return DriveCmd{0.0, 0.0};
    case 1: {
      double ang;
      if (imuTurn(target_yaw_, ang)) {
        scan_wait_ = 0;
        recovery_phase_ = 2;
        return DriveCmd{0.0, 0.0};
      }
      return DriveCmd{0.0, ang};
    }
    case 2:
      if (++scan_wait_ >= (int)cfg_.wait_scan_ticks) {
        pose_.resetEncoderBlock(odom_m);
        heading_locked_ = false;
        recovery_stall_ticks_ = 0;
        recovery_stall_odom_ = odom_m;
        recovery_phase_ = 3;
      }
      return DriveCmd{0.0, 0.0};
    default: { /* case 3: drive recovery_blocks_ blocks back, then resume the sweep */
      if (recovery_blocks_ > 0) {
        if (us_[US_FRONT] > cfg_.min_safe_dist) {
          obs_confirm_ = 0;
          const int cx0 = curr_x_;
          DriveCmd cmd = driveAndCommit(false, odom_m);
          if (curr_x_ != cx0)
            recovery_blocks_--;
          if (heading_locked_ && cmd.lin > 1e-4) {
            if (std::fabs(odom_m - recovery_stall_odom_) < 0.01) {
              if (++recovery_stall_ticks_ >= 100) {
                logEvent("RE_ENTRY_RECOVERY: motor/encoder stall detected (odom=%.3fm) -> halting", odom_m);
                recovery_phase_ = 0;
                recovery_stall_ticks_ = 0;
                if (cfg_.explore_unknown_enabled && (ex_bound_ || ex_external_mode_))
                  startExploreUnknown();
                else
                  finalize();
                return DriveCmd{0.0, 0.0};
              }
            } else {
              recovery_stall_odom_ = odom_m;
              recovery_stall_ticks_ = 0;
            }
          } else {
            recovery_stall_odom_ = odom_m;
            recovery_stall_ticks_ = 0;
          }
          return cmd;
        }
        recovery_stall_ticks_ = 0;
        if (++obs_confirm_ < (int)cfg_.obstacle_confirm_ticks)
          return DriveCmd{0.0, 0.0};
        obs_confirm_ = 0;
        if (tryCommitRoundoff(false, odom_m)) {
          if (recovery_blocks_ > 0)
            recovery_blocks_--;
          if (recovery_blocks_ == 0) {
            heading_locked_ = false;
            pose_.resetEncoderBlock(odom_m);
            row_start_x_ = curr_x_;
            recovery_phase_ = 0;
            scan_wait_ = 0;
            state_ = MapperState::MOVE_FORWARD;
            return DriveCmd{0.0, 0.0};
          }
        }
        /* obstacle on the recovery path -> physically explore the rest (or stop) */
        recovery_phase_ = 0;
        if (cfg_.explore_unknown_enabled && (ex_bound_ || ex_external_mode_))
          startExploreUnknown();
        else
          finalize();
        return DriveCmd{0.0, 0.0};
      }
      /* recovery complete -> resume a normal forward row in the recovery direction */
      heading_locked_ = false;
      pose_.resetEncoderBlock(odom_m);
      row_start_x_ = curr_x_;
      recovery_phase_ = 0;
      scan_wait_ = 0;
      state_ = MapperState::MOVE_FORWARD;
      return DriveCmd{0.0, 0.0};
    }
    }
  }

  /* ── FIND_SPACE: backtrack the row to find a step-down opening ──────────────
   * Entered from CHECK_CORNER when the step-down side is blocked. Drives back along the
   * (already-reversed) sweep heading; when a side gap toward the step-down direction is
   * confirmed AND the car has physically overshot past the corner wall by
   * cfg_.find_space_overshoot_m (encoder-distance based, not tick-counted), AND the
   * step-down diagonal sensor is clear, turns down into it (-> MOVE_DOWN).
   *
   * FIX (corner collision): replaced the old tick-counter confirm that left the car
   * stationary (time != distance) with an encoder-distance overshoot. The car now keeps
   * driving past the corner gap opening until the left encoder reports that it has
   * advanced at least find_space_overshoot_m metres beyond the first clear side read.
   * This guarantees the rear bumper corner clears the wall before the 90 degree pivot.
   *
   * If the far wall is hit first, no opening exists -> finalize (the sim would go to
   * EXPLORE_UNKNOWN, which is deferred). */
  void resetFindSpaceTrackers(bool clear_failed = false) {
    fs_clear_odom_start_ = -1.0;
    fs_open_ticks_ = 0;
    fs_blocked_ticks_ = 0;
    fs_far_scanning_ = false;
    fs_turn_logged_ = false;
    fs_log_ticks_ = 0;
    if (clear_failed) {
      fs_failed_x_valid_ = false;
      fs_last_failed_x_ = 0;
    }
  }

  void enterMoveDownFromFindSpace() {
    resetFindSpaceTrackers(false);
    scan_wait_ = 0;
    side_clear_count_ = 0;
    previous_iter_find_space_ = true;
    target_yaw_ = stepDownYaw();
    heading_locked_ = false;
    if (!checkPauseRequest(MapperState::MOVE_DOWN))
      state_ = MapperState::MOVE_DOWN;
  }

  void finishFindSpaceNoGap() {
    if (cfg_.explore_unknown_enabled && (ex_bound_ || ex_external_mode_)) {
      logEvent("FIND_SPACE: far-wall hit cell=(%d,%d) F=%.2fm, no gap found -> EXPLORE_UNKNOWN"
               " [explore=%d bound=%d ext=%d]",
               curr_x_, curr_y_, us_[US_FRONT],
               (int)cfg_.explore_unknown_enabled, (int)ex_bound_, (int)ex_external_mode_);
      startExploreUnknown();
    } else {
      logEvent("FIND_SPACE: far-wall hit cell=(%d,%d) F=%.2fm, no gap found -> STOPPED"
               " [explore=%d bound=%d ext=%d]",
               curr_x_, curr_y_, us_[US_FRONT],
               (int)cfg_.explore_unknown_enabled, (int)ex_bound_, (int)ex_external_mode_);
      finalize();
    }
  }

  DriveCmd stepFindSpace(double odom_m) {
    /* (1) Turn to backtrack heading first. */
    if (!heading_locked_) {
      if (!fs_turn_logged_) {
        fs_turn_logged_ = true;
        logEvent("FIND_SPACE: turning to backtrack yaw=%.1fdeg",
                 target_yaw_ * 180.0 / ULTRA_PI);
      }
      return driveAndCommit(false, odom_m);
    }
    fs_turn_logged_ = false;

    /* (2a) Stationary corner scan after reaching the far wall (if we didn't just fail here). */
    if (fs_far_scanning_) {
      const double side = us_[stepDownSensor()];
      const double far_open_thr = (double)cfg_.iterable_dist + 0.05;
      const int scan_ticks = (cfg_.wait_scan_ticks > 8) ? (int)cfg_.wait_scan_ticks : 8;
      if (side > far_open_thr)
        ++side_clear_count_;
      if (++scan_wait_ < scan_ticks)
        return DriveCmd{0.0, 0.0};

      const int open_ticks = side_clear_count_;
      fs_far_scanning_ = false;
      scan_wait_ = 0;
      side_clear_count_ = 0;
      if (open_ticks >= (scan_ticks * 3) / 4 && side > far_open_thr) {
        logEvent("FIND_SPACE: far-wall corner open cell=(%d,%d) side=%.2fm (%d/%d) -> MOVE_DOWN",
                 curr_x_, curr_y_, side, open_ticks, scan_ticks);
        enterMoveDownFromFindSpace();
      } else {
        finishFindSpaceNoGap();
      }
      return DriveCmd{0.0, 0.0};
    }

    /* (2) Far wall confirmation -> stationary corner scan or stop. */
    if (us_[US_FRONT] <= cfg_.min_safe_dist) {
      if (++obs_confirm_ < (int)cfg_.obstacle_confirm_ticks) {
        if (obs_confirm_ == 1)
          logEvent("FIND_SPACE: far-wall F=%.2fm confirming...", us_[US_FRONT]);
        return DriveCmd{0.0, 0.0};
      }
      obs_confirm_ = 0;
      const bool already_failed_far = fs_failed_x_valid_;
      resetFindSpaceTrackers(false);
      tryCommitRoundoff(false, odom_m);
      int wx, wy;
      cellAhead(wx, wy);
      if (grid_.get(wx, wy) == CELL_UNKNOWN)
        grid_.set(wx, wy, CELL_WALL);
      if (already_failed_far) {
        finishFindSpaceNoGap();
        return DriveCmd{0.0, 0.0};
      }
      fs_far_scanning_ = true;
      scan_wait_ = 0;
      side_clear_count_ = 0;
      return DriveCmd{0.0, 0.0};
    }
    if (obs_confirm_ > 0)
      obs_confirm_--;

    /* (3) Drive forward along backtrack heading. */
    DriveCmd cmd = driveAndCommit(false, odom_m);
    if (obs_confirm_ > 0)
      return cmd;

    if (fs_failed_x_valid_ && curr_x_ != fs_last_failed_x_)
      fs_failed_x_valid_ = false;

    /* (4) Debounced side-opening + overshoot tracker. */
    const double side = us_[stepDownSensor()];
    const double diag_dist = us_[stepDownDiagSensor()];
    const double min_diag = ((double)cfg_.min_safe_dist_side > 0.20) ? (double)cfg_.min_safe_dist_side : 0.20;
    const double gap_thresh = (fs_clear_odom_start_ >= 0.0)
                                  ? (cfg_.iterable_dist_find_space - 0.15)
                                  : cfg_.iterable_dist_find_space;

    if (side > gap_thresh) {
      if (fs_failed_x_valid_) {
        resetFindSpaceTrackers(false);
        return cmd;
      }
      if (fs_clear_odom_start_ < 0.0) {
        fs_clear_odom_start_ = odom_m;
        fs_open_ticks_ = 0;
        fs_log_ticks_ = 0;
      }
      fs_blocked_ticks_ = 0;
      if (++fs_open_ticks_ == 5) {
        logEvent("FIND_SPACE: gap opened cell=(%d,%d) side=%.2fm odom=%.3fm (thr=%.2fm)",
                 curr_x_, curr_y_, side, fs_clear_odom_start_, gap_thresh);
      }

      const double dist_past = odom_m - fs_clear_odom_start_;
      if (fs_open_ticks_ >= 5 && (fs_log_ticks_++ % 10) == 0) {
        logEvent("FIND_SPACE: overshoot cell=(%d,%d) side=%.2fm dist=%.3fm/%.3fm diag=%.2fm",
                 curr_x_, curr_y_, side, dist_past, (double)cfg_.find_space_overshoot_m, diag_dist);
      }

      const bool min_time_ok = (cfg_.find_space_overshoot_m <= 0.0f) || (fs_open_ticks_ >= 12);
      if (dist_past >= (double)cfg_.find_space_overshoot_m && min_time_ok && diag_dist >= min_diag) {
        logEvent("FIND_SPACE: gap confirmed cell=(%d,%d) side=%.2fm dist=%.3fm diag=%.2fm -> MOVE_DOWN",
                 curr_x_, curr_y_, side, dist_past, diag_dist);
        enterMoveDownFromFindSpace();
        return DriveCmd{0.0, 0.0};
      }
    } else if (fs_clear_odom_start_ >= 0.0) {
      if (++fs_blocked_ticks_ >= 5) {
        logEvent("FIND_SPACE: side gap lost (blocked %dticks) cell=(%d,%d) side=%.2fm, reset",
                 fs_blocked_ticks_, curr_x_, curr_y_, side);
        resetFindSpaceTrackers(false);
      } else if (fs_blocked_ticks_ == 1) {
        logEvent("FIND_SPACE: side dip cell=(%d,%d) side=%.2fm, debouncing",
                 curr_x_, curr_y_, side);
      }
    }
    return cmd;
  }

  /* ── Adaptive Move-Down ───────────────────────────────────────────────────────
   * Calculates the along-heading distance to the ideal centerline of the target
   * lattice row (curr_y_ + sweep_vertical_dir_). Absorbs 180°/90° skid-steer turn
   * slip into the travel target, centering mapper on the row just like Nav does. */
  double computeAdaptiveMoveDownTarget() {
    if (!pose_.encValid()) return cfg_.oneblock_dist_m;

    const int target_grid_y = curr_y_ + sweep_vertical_dir_;
    double ideal_x, ideal_y;
    lat_.cellToIdealPose(curr_x_, target_grid_y, ideal_x, ideal_y);

    const double dx = ideal_x - pose_.pose_x;
    const double dy = ideal_y - pose_.pose_y;
    double dist = dx * cos(target_yaw_) + dy * sin(target_yaw_);

    /* Clamp to [0.0, 1.5 * oneblock_dist_m]: if already past ideal_y, don't force extra travel. */
    const double max_dist = 1.5 * cfg_.oneblock_dist_m;
    if (dist < 0.0) dist = 0.0;
    if (dist > max_dist) dist = max_dist;

    logEvent("[ADAPTIVE] MOVE_DOWN target=%.3fm (row=%d, curr_y=%.3fm, ideal_y=%.3fm)",
             dist, target_grid_y, pose_.pose_y, ideal_y);
    return dist;
  }

  /* Shared: heading-lock then open-loop straight drive with one pose-anchored block
   * commit. `down` selects the MOVE_DOWN (one cell, then stop) vs MOVE_FORWARD semantics. */
  DriveCmd driveAndCommit(bool down, double odom_m) {
    if (!heading_locked_) {
      double ang;
      if (imuTurn(target_yaw_, ang)) {
        heading_locked_ = true;
        heading_lock_odom_ = odom_m;
        pose_.resetEncoderBlock(odom_m);
        if (gate_.pose_anchored_blocks) {
          double ix, iy;
          lat_.cellToIdealPose(curr_x_, curr_y_, ix, iy);
          const double clamp = cfg_.lattice_phase_clamp_m > 0.0f ? (double)cfg_.lattice_phase_clamp_m : 0.0;
          if (clamp > 0.0) {
            const double ex = pose_.pose_x - ix;
            const double ey = pose_.pose_y - iy;
            const double cx = ex > clamp ? clamp : (ex < -clamp ? -clamp : ex);
            const double cy = ey > clamp ? clamp : (ey < -clamp ? -clamp : ey);
            last_commit_x_ = ix + cx;
            last_commit_y_ = iy + cy;
          } else {
            last_commit_x_ = ix;
            last_commit_y_ = iy;
          }
        } else {
          last_commit_x_ = pose_.pose_x;
          last_commit_y_ = pose_.pose_y;
        }
        last_commit_valid_ = true;
        resetSideSamples();
        side_total_ticks_ = 0;
        side_l_wall_ticks_ = 0;
        side_r_wall_ticks_ = 0;
        mark_row_start_pending_ = false;
        if (down) {
          gate_.enc_block_target = computeAdaptiveMoveDownTarget();
        } else {
          gate_.enc_block_target = cfg_.oneblock_dist_m;
          if (!mid_row_realign_) {
            row_start_x_ = curr_x_;  /* row begins here (for the START-wall mark) */
            mark_row_start_pending_ = true; /* defer until first straight-drive block confirms side walls */
          }
        }
        mid_row_realign_ = false;
      } else {
        return DriveCmd{0.0, ang};
      }
    }
    
    double fwd_ang = 0.0;
    /* Apply continuous PI steering while driving forward to cancel persistent heading error.
     * Preserve heading_integral_ across rows/turns because mechanical motor asymmetry (left-pull)
     * is a property of the chassis, independent of compass direction; only reset in start().
     * Anti-windup allows the I-term to supply up to 75% of max_steer so strong asymmetry is
     * cancelled completely without saturating at a ~1-2 deg steady-state lag. */
    const double err = norm(target_yaw_ - current_yaw_);
    const double max_steer = cfg_.turn_max_vel * 0.8;
    const double ki = (cfg_.heading_ki > 0.0f) ? (double)cfg_.heading_ki : 0.0;
    const double int_limit = (ki > 1e-4) ? ((max_steer * 0.75) / ki) : 0.0;
    heading_integral_ += err * 0.05;
    if (heading_integral_ >  int_limit) heading_integral_ =  int_limit;
    if (heading_integral_ < -int_limit) heading_integral_ = -int_limit;
    fwd_ang = cfg_.turn_kp * err + ki * heading_integral_;
    if (fwd_ang > max_steer) fwd_ang = max_steer;
    if (fwd_ang < -max_steer) fwd_ang = -max_steer;
    
    DriveCmd cmd{cfg_.speed_mps, fwd_ang};
    if (gate_.blockDone(down, last_commit_valid_, pose_.encValid(), pose_.pose_x,
                        pose_.pose_y, last_commit_x_, last_commit_y_, target_yaw_,
                        pose_.encDist())) {
      if (kSideEvalBlocking && side_total_ticks_ < kMinSideEvalTicks) {
        return DriveCmd{0.0, 0.0};
      }
      commitCell(down, odom_m);
      /* End-of-block realignment: only trigger a full imuTurn stop if heading
       * drift is severe (>= realign_yaw_threshold_deg). For small errors the
       * in-motion PID above is sufficient and avoids lateral scrub from stopping. */
      double yaw_err = std::fabs(norm(current_yaw_ - target_yaw_));
      if (yaw_err > (cfg_.realign_yaw_threshold_deg * ULTRA_PI / 180.0)) {
        heading_locked_ = false;
        mid_row_realign_ = true;
      }
      if (checkPauseRequest(state_)) {
        return DriveCmd{0.0, 0.0};
      }
    }
    return cmd;
  }

  /* True when current pose is within cfg_.commit_roundoff (fraction of oneblock) of
   * target cell (nx, ny)'s ideal center along heading_yaw, eliminating ±phase-clamp
   * carryover bias. Falls back to scalar progress when pose anchoring is disabled. */
  bool withinCommitRoundoff(int nx, int ny, double heading_yaw, double req, double prog,
                            bool pose_anchored) const {
    if (cfg_.commit_roundoff <= 0.0f || cfg_.commit_roundoff >= 1.0f)
      return false;
    const double wobble = (cfg_.commit_wobble_m > 0.0f) ? (double)cfg_.commit_wobble_m : 0.0;
    if (pose_anchored && pose_.encValid()) {
      double tx = 0.0, ty = 0.0;
      lat_.cellToIdealPose(nx, ny, tx, ty);
      const double rem = (tx - pose_.pose_x) * std::cos(heading_yaw) +
                         (ty - pose_.pose_y) * std::sin(heading_yaw);
      double tol = cfg_.oneblock_dist_m * (double)cfg_.commit_roundoff + wobble;
      if (tol >= cfg_.oneblock_dist_m * 0.9) tol = cfg_.oneblock_dist_m * 0.9;
      return rem <= tol;
    }
    const double tol = req * (double)cfg_.commit_roundoff + wobble;
    return (req > 1e-4) && (prog >= req - tol);
  }

  /* If stopped short of a full block commit (e.g. obstacle stop), commit the cell when
   * within cfg_.commit_roundoff of the next cell's lattice center. Shared across
   * MOVE_FORWARD, MOVE_DOWN, FIND_SPACE, and RE_ENTRY_RECOVERY. */
  bool tryCommitRoundoff(bool down, double odom_m) {
    const int nx = down ? curr_x_ : (curr_x_ + ((direction_ == DIR_RIGHT) ? 1 : -1));
    const int ny = down ? (curr_y_ + sweep_vertical_dir_) : curr_y_;
    const double req = down ? gate_.enc_block_target : cfg_.oneblock_dist_m;
    const double prog = gate_.progress(down, last_commit_valid_, pose_.encValid(),
                                       pose_.pose_x, pose_.pose_y,
                                       last_commit_x_, last_commit_y_,
                                       target_yaw_, pose_.encDist());
    if (withinCommitRoundoff(nx, ny, target_yaw_, req, prog, gate_.pose_anchored_blocks)) {
      commitCell(down, odom_m);
      return true;
    }
    return false;
  }

  /* Commit one cell from the absolute pose lattice. Driven axis = the true pose displacement
   * (with a >=1 advance guard); perpendicular axis = monitored lock_perp_axis (faithful to
   * commitCellFromPose + the drift suite): locked to the prior cell while a confirmed side wall
   * agrees within budget, else the snap-corrected pose truth (so REAL cross-track drift enters
   * the map instead of being hidden). Wall-snap runs first (records the perp error + slip). */
  void commitCell(bool down, double odom_m) {
    const int oldx = curr_x_, oldy = curr_y_;

    /* post-turn skid window for the slip estimator: a heading change since the last commit
     * (a real turn) resets it so the first post-turn commit is skipped (turn skid != slip). */
    if (std::fabs(norm(target_yaw_ - mapper_last_commit_yaw_)) > 0.2)
      mapper_blocks_since_turn_ = 0;
    mapper_last_commit_yaw_ = target_yaw_;

    int pcx = oldx, pcy = oldy;
    lat_.poseToCell(pose_.pose_x, pose_.pose_y, pcx, pcy);
    if (down) {
      bool adv = (sweep_vertical_dir_ > 0) ? (pcy > oldy) : (pcy < oldy);
      if (!adv)
        pcy = oldy + sweep_vertical_dir_;
      down_committed_ = true;
    } else {
      const int sx = (direction_ == DIR_RIGHT) ? 1 : -1;
      bool adv = (sx > 0) ? (pcx > oldx) : (pcx < oldx);
      if (!adv)
        pcx = oldx + sx;
    }
    curr_x_ = pcx;
    curr_y_ = pcy; /* perp tentatively = pose cell (lock decided after wall-snap) */

    /* Run-time wall-snap FIRST: corrects lat_.pose_start_ against KNOWN walls and records the
     * perpendicular believed-vs-wall error (mapper_last_perp_e_) for the monitored lock. */
    mapper_last_perp_wall_seen_ = false;
    tryWallSnap();
    resetFrontSamples();

    /* Monitored lock_perp_axis: re-read the perp cell with the snap-corrected lattice, then
     * keep the prior cell (lock) only while a confirmed side wall agrees within budget. */
    {
      int qx = oldx, qy = oldy;
      lat_.poseToCell(pose_.pose_x, pose_.pose_y, qx, qy);
      const int oldperp = down ? oldx : oldy;
      const int posecell_perp = down ? qx : qy;
      int perp;
      if (!cfg_.lock_perp_axis)
        perp = posecell_perp;
      else if (cfg_.lock_perp_monitor_enable && mapper_last_perp_wall_seen_)
        perp = (std::fabs(mapper_last_perp_e_) <= cfg_.lock_perp_budget_m) ? oldperp
                                                                          : posecell_perp;
      else
        perp = oldperp; /* no confirmed wall -> lock (open-space residual stays visible) */
      if (down)
        curr_x_ = perp;
      else
        curr_y_ = perp;
    }

    /* fill skipped cells FREE along the driven axis (clear false parallel-wall marks along driven sweep path) */
    fillFreeSegment(oldx, oldy, curr_x_, curr_y_, down, !down);
    grid_.set(curr_x_, curr_y_, CELL_FREE);
    if (!down) {
      if (mark_row_start_pending_) {
        markParallelWallsAt(oldx, curr_y_);
        if (!re_entry_) {
          const int sx = row_start_x_ + ((direction_ == DIR_RIGHT) ? -1 : 1);
          if (grid_.inBounds(sx, curr_y_) && grid_.get(sx, curr_y_) == CELL_UNKNOWN)
            grid_.set(sx, curr_y_, CELL_WALL);
        }
        mark_row_start_pending_ = false;
      }
      if (curr_x_ != oldx) {
        const int step_x = (curr_x_ > oldx) ? 1 : -1;
        for (int ix = oldx + step_x; ix != curr_x_; ix += step_x) {
          markParallelWallsAt(ix, curr_y_);
        }
      }
      markParallelWallsAt(curr_x_, curr_y_); /* mark this cell's perpendicular (±Y) walls */
    }

    int blocks = (oldx > curr_x_ ? oldx - curr_x_ : curr_x_ - oldx) + 
                 (oldy > curr_y_ ? oldy - curr_y_ : curr_y_ - oldy);
    if (blocks > 0) {
      logEvent("COMMITTED %d blocks -> now at cell=(%d,%d)", blocks, curr_x_, curr_y_);
    }

    mapper_blocks_since_turn_++;

    pose_.resetEncoderBlock(odom_m);
    side_total_ticks_ = 0;
    side_l_wall_ticks_ = 0;
    side_r_wall_ticks_ = 0;
    /* Note: side_samples_*_ kept as a rolling multi-block window during straight sweeps;
     * reset on turns (driveAndCommit) or after WALL_SNAP_HARD applies a yaw correction. */
    if (gate_.pose_anchored_blocks) {
      double ix, iy;
      lat_.cellToIdealPose(curr_x_, curr_y_, ix, iy);
      /* Phase-clamp (Mode B+): snap last_commit toward the lattice ideal but limit
       * how much the phase error is forwarded to the next block's starting progress.
       * phase_err > 0 means pose is AHEAD of ix (free progress gift to next block).
       * phase_err < 0 means pose is BEHIND ix (penalty debt to next block).
       * Both are clamped to ±lattice_phase_clamp_m so min block travel is never
       * less than (oneblock - clamp). With clamp=0 this is pure Mode B (full snap). */
      const double clamp = cfg_.lattice_phase_clamp_m > 0.0f ? (double)cfg_.lattice_phase_clamp_m : 0.0;
      if (clamp > 0.0) {
        const double ex = pose_.pose_x - ix;
        const double ey = pose_.pose_y - iy;
        const double cx = ex > clamp ? clamp : (ex < -clamp ? -clamp : ex);
        const double cy = ey > clamp ? clamp : (ey < -clamp ? -clamp : ey);
        last_commit_x_ = ix + cx;
        last_commit_y_ = iy + cy;
      } else {
        last_commit_x_ = ix;
        last_commit_y_ = iy;
      }
    } else {
      last_commit_x_ = pose_.pose_x;
      last_commit_y_ = pose_.pose_y;
    }
  }

  /* Mark the cells perpendicular to the sweep (grid y±1) as WALL when the side sensors
   * read within iterable_dist+parallel_extra_margin. Faithful to markParallelWalls():
   * the physical-to-grid map is fixed (grid +Y = initial_yaw+90deg = LEFT when facing the
   * initial heading), so it depends on direction_ but not the sweep parity. Never
   * overwrites an existing FREE/WALL. */
  void markParallelWalls() {
    markParallelWallsAt(curr_x_, curr_y_);
  }

  void markParallelWallsAt(int x, int y) {
    int ticks_yplus1, ticks_yminus1;
    if (direction_ == DIR_RIGHT) {
      ticks_yplus1 = side_l_wall_ticks_;
      ticks_yminus1 = side_r_wall_ticks_;
    } else {
      ticks_yplus1 = side_r_wall_ticks_;
      ticks_yminus1 = side_l_wall_ticks_;
    }
    
    // Require >=75% of the block's ticks (at least 6 ticks, e.g. 9 of 12 ticks at 0.5m/s)
    // so brief side sensor dips cannot mark phantom walls across into an open adjacent row.
    const int scaled = (side_total_ticks_ * 3) / 4;
    const int min_wall_ticks = (side_total_ticks_ > 0) ? ((scaled > 6) ? scaled : 6) : 9;
    if (ticks_yplus1 >= min_wall_ticks && grid_.get(x, y + 1) == CELL_UNKNOWN)
      grid_.set(x, y + 1, CELL_WALL);
    if (ticks_yminus1 >= min_wall_ticks && grid_.get(x, y - 1) == CELL_UNKNOWN)
      grid_.set(x, y - 1, CELL_WALL);
  }

  /* Stop sequence: seal open boundary cells, then halt. (saveMapToFile's stray-wall prune
   * is a separate cleanup, deferred — the clean port produces no isolated specks.) */
  void finalize() {
    closeOpenWalls();
    fillOuterCorners();
    state_ = MapperState::STOPPED;
  }

  /* Fills the diagonal outer corners of rectangular walls for aesthetic map rendering */
  void fillOuterCorners() {
    for (int y = 0; y < (int)grid_.height(); ++y) {
      for (int x = 0; x < (int)grid_.width(); ++x) {
        if (grid_.get(x, y) != CELL_UNKNOWN) continue;
        bool has_top = (grid_.get(x, y-1) == CELL_WALL);
        bool has_bot = (grid_.get(x, y+1) == CELL_WALL);
        bool has_left = (grid_.get(x-1, y) == CELL_WALL);
        bool has_right = (grid_.get(x+1, y) == CELL_WALL);
        if ((has_top || has_bot) && (has_left || has_right)) {
          grid_.set(x, y, CELL_WALL);
        }
      }
    }
  }

  /* Seal UNKNOWN cells that border FREE space as WALL, to fixpoint. Faithful to
   * closeOpenWalls(): only UNKNOWN-adjacent-to-FREE (4-neighbour) is sealed, so diagonal
   * outer corners (neighbours are WALL, not FREE) correctly stay UNKNOWN — matching the sim. */
  void closeOpenWalls() {
    static const int dxs[4] = {1, -1, 0, 0};
    static const int dys[4] = {0, 0, 1, -1};
    bool changed = true;
    while (changed) {
      changed = false;
      for (int y = 0; y < (int)grid_.height(); ++y)
        for (int x = 0; x < (int)grid_.width(); ++x) {
          if (grid_.get(x, y) != CELL_UNKNOWN)
            continue;
          for (int d = 0; d < 4; ++d)
            if (grid_.get(x + dxs[d], y + dys[d]) == CELL_FREE) {
              grid_.set(x, y, CELL_WALL);
              changed = true;
              break;
            }
        }
    }
  }

  /* ════════════════════════════════════════════════════════════════════════════
   * EXPLORE_UNKNOWN — post-sweep physical frontier exploration.
   * Faithful zero-heap port of ultra_mapper.hpp's EXPLORE_UNKNOWN (phases P0/P1/P11/
   * P12/P2/P3) + findNearestFrontierCell (BFS) + dijkstraPath4Dir (4-dir turn-weighted)
   * + markExploreNeighbours + markUnreachableUnknowns. The pathfinder uses pre-allocated
   * caller scratch (float dist, uint8 parent-dir, fixed binary heap) per docs/15 row 96 /
   * docs/09 §6.2-6.3 — never heap-allocates per solve.
   * DEFERRED (matching the FIND_SPACE precedent — clean case faithful, tuning later):
   *   - P2 overshoot reverse-or-discard on a mid-block wall hit
   *   - P2 intermediate-waypoint safety-corner replan (diag_emerg / left|right_corner)
   *   These are no-ops in exact sim; they harden against drift/odom slip on real HW.
   * ──────────────────────────────────────────────────────────────────────────── */

  void startExploreUnknown() {
    logEvent("EXPLORE_UNKNOWN: starting from cell=(%d,%d)%s",
             curr_x_, curr_y_, ex_external_mode_ ? " [external]" : "");
    explore_used_ = true;
    explore_phase_ = 0;
    explore_path_index_ = 0;
    explore_path_len_ = 0;
    explore_obs_confirm_ = 0;
    explore_rev_dist_ = 0.0;
    explore_rev_ref_x_ = 0.0;
    explore_rev_ref_y_ = 0.0;
    scan_wait_ = 0;
    heading_locked_ = false;
    ex_need_plan_ = false;
    ex_ext_done_ = false;
    if (ex_bound_ && ex_targeted_) {
      const int N = (int)grid_.width() * (int)grid_.height();
      for (int i = 0; i < N; ++i)
        ex_targeted_[i] = 0;
    }
    pose_.resetEncoderBlock(last_odom_m_);
    state_ = MapperState::EXPLORE_UNKNOWN;
  }

  void explorePathXY(int i, int &x, int &y) const {
    if (ex_external_mode_ && ex_ext_xy_) {
      x = (int)ex_ext_xy_[2 * i];
      y = (int)ex_ext_xy_[2 * i + 1];
    } else {
      const int w = (int)grid_.width();
      const int idx = ex_path_[i];
      x = idx % w;
      y = idx / w;
    }
  }

  /* grid +Y world-heading (depends on sweep parity), used by markExploreNeighbours and the
   * P1 yaw resolver. Mirrors the sim's grid_pos_y_yaw. */
  double gridPosYYaw() const {
    return (sweep_vertical_dir_ > 0) ? stepDownYaw() : norm(stepDownYaw() + ULTRA_PI);
  }

  int exploreStartDir(double yaw) const {
    const double ai = norm(yaw - initial_yaw_);
    const double ad = norm(yaw - gridPosYYaw());
    const double fx = std::cos(ai), fy = std::cos(ad);
    if (fx > 0.7) return 0;       /* +X */
    if (fx < -0.7) return 1;      /* -X */
    if (fy < -0.7) return 2;      /* -Y (DY[2] = -1) */
    if (fy > 0.7) return 3;       /* +Y (DY[3] = +1) */
    return -1;
  }

  /* nearest reachable UNKNOWN frontier (turn-weighted Dijkstra over FREE cells); returns
   * linear index or -1. Skips cells already targeted this session (ex_targeted_). Using the
   * same 1 + turnCost metric as dijkstraPath prevents row/col zig-zagging in corridors. */
  int findNearestFrontier() {
    const int w = grid_.width(), h = grid_.height(), N = w * h;
    const int sidx = curr_y_ * w + curr_x_;
    for (int i = 0; i < N * 4; ++i)
      ex_dist_[i] = 1e30f;
    ex_heap_n_ = 0;
    const int DX[4] = {1, -1, 0, 0}, DY[4] = {0, 0, -1, 1};
    const int pen = cfg_.explore_turn_penalty ? cfg_.explore_turn_penalty : 3;
    const int start_dir = exploreStartDir(current_yaw_);
    for (int d = 0; d < 4; ++d) {
      const float c = (float)turnCost(start_dir, d, pen);
      ex_dist_[sidx * 4 + d] = c;
      heapPush(c, sidx * 4 + d);
    }
    float pc;
    int32_t pid;
    while (heapPop(pc, pid)) {
      const int cd = pid & 3, ci = pid >> 2;
      if (pc > ex_dist_[pid])
        continue;
      const int cx = ci % w, cy = ci / w;
      if (grid_.get(cx, cy) == CELL_UNKNOWN) {
        if (!(ex_targeted_[ci] & 1))
          return ci;
        continue;
      }
      for (int nd = 0; nd < 4; ++nd) {
        const int nx = cx + DX[nd], ny = cy + DY[nd];
        if (nx < 0 || nx >= w || ny < 0 || ny >= h)
          continue;
        const int ni = ny * w + nx;
        const uint8_t v = grid_.get(nx, ny);
        if (v == CELL_WALL)
          continue;
        if (v == CELL_UNKNOWN && (ex_targeted_[ni] & 1))
          continue;
        const float nc = pc + 1.0f + (float)turnCost(cd, nd, pen);
        const int npid = ni * 4 + nd;
        if (nc < ex_dist_[npid]) {
          ex_dist_[npid] = nc;
          heapPush(nc, npid);
        }
      }
    }
    return -1;
  }

  /* min-heap helpers over (ex_heap_cost_, ex_heap_id_); size in ex_heap_n_ */
  void heapPush(float c, int32_t id) {
    if (ex_heap_n_ >= ex_cap_)
      return; /* overflow guard — solve will fail -> path empty -> mark WALL + retry */
    int i = ex_heap_n_++;
    ex_heap_cost_[i] = c;
    ex_heap_id_[i] = id;
    while (i > 0) {
      int par = (i - 1) / 2;
      if (ex_heap_cost_[par] <= ex_heap_cost_[i])
        break;
      std::swap(ex_heap_cost_[par], ex_heap_cost_[i]);
      std::swap(ex_heap_id_[par], ex_heap_id_[i]);
      i = par;
    }
  }
  bool heapPop(float &c, int32_t &id) {
    if (ex_heap_n_ == 0)
      return false;
    c = ex_heap_cost_[0];
    id = ex_heap_id_[0];
    ex_heap_n_--;
    ex_heap_cost_[0] = ex_heap_cost_[ex_heap_n_];
    ex_heap_id_[0] = ex_heap_id_[ex_heap_n_];
    int i = 0;
    for (;;) {
      int l = 2 * i + 1, r = 2 * i + 2, m = i;
      if (l < ex_heap_n_ && ex_heap_cost_[l] < ex_heap_cost_[m])
        m = l;
      if (r < ex_heap_n_ && ex_heap_cost_[r] < ex_heap_cost_[m])
        m = r;
      if (m == i)
        break;
      std::swap(ex_heap_cost_[m], ex_heap_cost_[i]);
      std::swap(ex_heap_id_[m], ex_heap_id_[i]);
      i = m;
    }
    return true;
  }

  static int turnCost(int from, int to, int pen) {
    if (from < 0 || from == to)
      return 0;
    const bool opp = (from ^ 1) == to; /* 0<->1, 2<->3 are opposites */
    return opp ? 2 * pen : pen;
  }

  /* 4-dir turn-weighted Dijkstra from curr to goal idx over FREE+UNKNOWN(goal-only) cells.
   * Fills ex_path_[0..explore_path_len_) with linear indices (start..goal). Returns false if
   * unreachable. Faithful to dijkstraPath4Dir; float costs (docs/15) vs the sim's int. */
  bool dijkstraPath(int goal_idx) {
    const int w = grid_.width(), h = grid_.height(), N = w * h;
    const int sidx = curr_y_ * w + curr_x_;
    explore_path_len_ = 0;
    if (sidx == goal_idx) {
      ex_path_[explore_path_len_++] = sidx;
      return true;
    }
    for (int i = 0; i < N * 4; ++i) {
      ex_dist_[i] = 1e30f;
      ex_pdir_[i] = 255;
    }
    ex_heap_n_ = 0;
    const int DX[4] = {1, -1, 0, 0}, DY[4] = {0, 0, -1, 1};
    const int pen = cfg_.explore_turn_penalty ? cfg_.explore_turn_penalty : 3;
    /* start direction index from explore_target_yaw_ (E/W/+Y/-Y), or -1 if unknown */
    const int start_dir = exploreStartDir(explore_target_yaw_);
    for (int d = 0; d < 4; ++d) {
      const float c = (float)turnCost(start_dir, d, pen);
      ex_dist_[sidx * 4 + d] = c;
      heapPush(c, sidx * 4 + d);
    }
    int found_dir = -1;
    float pc;
    int32_t pid;
    while (heapPop(pc, pid)) {
      const int cd = pid & 3, ci = pid >> 2;
      if (pc > ex_dist_[pid])
        continue; /* stale */
      if (ci == goal_idx) {
        found_dir = cd;
        break;
      }
      const int cx = ci % w, cy = ci / w;
      for (int nd = 0; nd < 4; ++nd) {
        const int nx = cx + DX[nd], ny = cy + DY[nd];
        if (nx < 0 || nx >= w || ny < 0 || ny >= h)
          continue;
        const int ni = ny * w + nx;
        const bool is_goal = (ni == goal_idx);
        const uint8_t v = grid_.get(nx, ny);
        if (v == CELL_WALL)
          continue;
        if (v == CELL_UNKNOWN && !is_goal)
          continue;
        const float nc = pc + 1.0f + (float)turnCost(cd, nd, pen);
        if (nc < ex_dist_[ni * 4 + nd]) {
          ex_dist_[ni * 4 + nd] = nc;
          ex_pdir_[ni * 4 + nd] = (uint8_t)cd;
          heapPush(nc, ni * 4 + nd);
        }
      }
    }
    if (found_dir < 0)
      return false;
    /* reconstruct goal..start into the tail of ex_path_, then it's already reversed when
     * we walk predecessors; collect then flip. */
    const int DXr[4] = {1, -1, 0, 0}, DYr[4] = {0, 0, -1, 1};
    int tmp_n = 0;
    int idx = goal_idx, d = found_dir;
    for (;;) {
      ex_path_[N - 1 - tmp_n] = idx; /* fill from the top of the buffer */
      tmp_n++;
      const uint8_t pd = ex_pdir_[idx * 4 + d];
      if (pd == 255)
        break;
      const int cx = idx % w, cy = idx / w;
      idx = (cy - DYr[d]) * w + (cx - DXr[d]);
      d = pd;
    }
    /* move the (start..goal) run to the front */
    for (int i = 0; i < tmp_n; ++i)
      ex_path_[i] = ex_path_[N - tmp_n + i];
    explore_path_len_ = tmp_n;
    return true;
  }

  /* Wall-only threshold shared by markExploreNeighbours and explore pre-turn checks.
   * Aligns with min_safe_dist + half-block geometry (0.45m at default 0.30m block/safe):
   * marks immediate adjacent walls without falsifying open 1-cell lanes beside a wall
   * (~0.58m side / ~0.50m front), never marks FREE remotely, and stays well inside <= 1m HW range. */
  double exploreWallThr() const {
    return (double)cfg_.min_safe_dist + (double)cfg_.oneblock_dist_m * 0.5;
  }

  double exploreSteer() const {
    double fwd_ang = cfg_.turn_kp * norm(explore_target_yaw_ - current_yaw_);
    const double max_steer = cfg_.turn_max_vel * 0.5;
    if (fwd_ang > max_steer) fwd_ang = max_steer;
    if (fwd_ang < -max_steer) fwd_ang = -max_steer;
    return fwd_ang;
  }

  /* Mark adjacent 4-connected UNKNOWN cells as WALL when F/L/R confirm a blocking wall.
   * Non-wall neighbors stay UNKNOWN so the robot drives into them to confirm FREE; the
   * blind rear neighbor is never touched. */
  void markExploreNeighbours() {
    const double yaw = explore_target_yaw_;
    const double ai = norm(yaw - initial_yaw_);
    const double ad = norm(yaw - gridPosYYaw());
    auto rnd = [](double v) -> int { return v > 0.5 ? 1 : (v < -0.5 ? -1 : 0); };
    const int fx = rnd(std::cos(ai)), fy = rnd(std::cos(ad));
    const int lx = rnd(-std::sin(ai)), ly = rnd(-std::sin(ad));
    if (std::abs(fx) + std::abs(fy) != 1)
      return; /* heading not cardinal */
    const int rx = -lx, ry = -ly;
    const double wall_thr = exploreWallThr();
    const double clear_thr = wall_thr + (double)cfg_.oneblock_dist_m;
    auto markWall = [&](int nx, int ny, double dist) {
      if (!grid_.inBounds(nx, ny))
        return;
      const uint8_t cur = grid_.get(nx, ny);
      if (cur == CELL_UNKNOWN) {
        if (dist < wall_thr)
          grid_.set(nx, ny, CELL_WALL);
      } else if (cfg_.explore_overwrite_walls && cur == CELL_WALL && dist >= clear_thr) {
        if (ex_bound_ && ex_targeted_) {
          const int ni = ny * (int)grid_.width() + nx;
          if (!(ex_targeted_[ni] & 2)) {
            ex_targeted_[ni] |= 2;
            grid_.set(nx, ny, CELL_UNKNOWN);
            logEvent("EXPLORE_UNKNOWN: reopened WALL (%d,%d) -> UNKNOWN (dist=%.2fm >= %.2fm)",
                     nx, ny, dist, clear_thr);
          }
        }
      }
    };
    markWall(curr_x_ + fx, curr_y_ + fy, us_[US_FRONT]);
    markWall(curr_x_ + lx, curr_y_ + ly, us_[US_LEFT]);
    markWall(curr_x_ + rx, curr_y_ + ry, us_[US_RIGHT]);
  }

  /* seal every UNKNOWN cell adjacent to FREE as WALL (faithful markUnreachableUnknowns) */
  void markUnreachableUnknowns() {
    const int w = grid_.width(), h = grid_.height();
    const int dx4[4] = {1, -1, 0, 0}, dy4[4] = {0, 0, -1, 1};
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w; ++x) {
        if (grid_.get(x, y) != CELL_UNKNOWN)
          continue;
        for (int d = 0; d < 4; ++d) {
          const int nx = x + dx4[d], ny = y + dy4[d];
          if (nx < 0 || nx >= w || ny < 0 || ny >= h)
            continue;
          if (grid_.get(nx, ny) == CELL_FREE) {
            grid_.set(x, y, CELL_WALL);
            break;
          }
        }
      }
  }

  /* shortest "west" (grid -X) yaw: ±π+initial_yaw_, whichever is the smaller rotation now */
  double shortestWestYaw() const {
    const double w1 = norm(ULTRA_PI + initial_yaw_), w2 = norm(-ULTRA_PI + initial_yaw_);
    return (std::fabs(norm(w1 - current_yaw_)) <= std::fabs(norm(w2 - current_yaw_))) ? w1 : w2;
  }

  /* required yaw to step from curr to grid-delta (dx,dy) (4-dir; faithful P1 resolver) */
  double yawForDelta(int dx, int dy) const {
    if (dx == 1)
      return initial_yaw_;
    if (dx == -1)
      return shortestWestYaw();
    if (dy == sweep_vertical_dir_)
      return stepDownYaw();
    /* step-up = opposite of step_down; pick the ±π sign with the shorter rotation */
    const double op1 = norm(stepDownYaw() + ULTRA_PI), op2 = norm(stepDownYaw() - ULTRA_PI);
    return (std::fabs(norm(op1 - current_yaw_)) <= std::fabs(norm(op2 - current_yaw_))) ? op1
                                                                                       : op2;
  }

  /* EXPLORE_UNKNOWN phase machine (see header comment for fidelity scope). */
  DriveCmd stepExplore(double odom_m) {
    const int w = grid_.width();

    if (explore_phase_ == 0) {
      if (ex_external_mode_) {
        if (ex_ext_done_) {
          logEvent("EXPLORE_UNKNOWN: no reachable frontier (external) -> STOPPED");
          finalize();
          return DriveCmd{0.0, 0.0};
        }
        if (explore_path_len_ > 1) {
          ex_need_plan_ = false;
          explore_path_index_ = 1;
          explore_phase_ = 1;
        } else {
          ex_need_plan_ = true;
          return DriveCmd{0.0, 0.0};
        }
      } else {
        const int frontier = findNearestFrontier();
        if (frontier < 0) {
          logEvent("EXPLORE_UNKNOWN: no reachable frontier found -> STOPPED (map sealed)");
          markUnreachableUnknowns();
          finalize();
          return DriveCmd{0.0, 0.0};
        }
        if (!dijkstraPath(frontier)) {
          logEvent("EXPLORE_UNKNOWN: frontier (%d,%d) unreachable (Dijkstra failed) -> marking WALL",
                   frontier % w, frontier / w);
          grid_.set(frontier % w, frontier / w, CELL_WALL); /* blocked -> wall + retry */
          return DriveCmd{0.0, 0.0};
        }
        logEvent("EXPLORE_UNKNOWN: frontier=(%d,%d) path_len=%d from cell=(%d,%d)",
                 frontier % w, frontier / w, explore_path_len_, curr_x_, curr_y_);
        ex_targeted_[frontier] |= 1;
        explore_path_index_ = 1; /* index 0 is current cell */
        explore_phase_ = 1;
      }
      /* fall through */
    }

    if (explore_phase_ == 1) {
      if (explore_path_index_ >= explore_path_len_) {
        explore_phase_ = 3; /* arrived -> post-arrive scan */
        scan_wait_ = 0;
        return DriveCmd{0.0, 0.0};
      }
      int nx = 0, ny = 0;
      explorePathXY(explore_path_index_, nx, ny);

      /* Pre-turn sensor check: if the next cell is UNKNOWN and already aligned with our
       * current front/left/right sensor, verify there is enough space to enter it before
       * wasting a 90/180 deg turn. */
      if (grid_.get(nx, ny) == CELL_UNKNOWN) {
        const double ai = norm(current_yaw_ - initial_yaw_);
        const double ad = norm(current_yaw_ - gridPosYYaw());
        auto rnd = [](double v) -> int { return v > 0.7 ? 1 : (v < -0.7 ? -1 : 0); };
        const int fx = rnd(std::cos(ai)), fy = rnd(std::cos(ad));
        const int lx = rnd(-std::sin(ai)), ly = rnd(-std::sin(ad));
        if (std::abs(fx) + std::abs(fy) == 1) {
          const int dx = nx - curr_x_, dy = ny - curr_y_;
          double sdist = -1.0;
          if (dx == fx && dy == fy) sdist = us_[US_FRONT];
          else if (dx == lx && dy == ly) sdist = us_[US_LEFT];
          else if (dx == -lx && dy == -ly) sdist = us_[US_RIGHT];
          const double reach_thr = exploreWallThr();
          if (sdist >= 0.0 && sdist < reach_thr) {
            if (++explore_obs_confirm_ < (int)cfg_.obstacle_confirm_ticks)
              return DriveCmd{0.0, 0.0};
            explore_obs_confirm_ = 0;
            grid_.set(nx, ny, CELL_WALL);
            logEvent("EXPLORE_UNKNOWN: pre-turn blocked (%d,%d) dist=%.2fm < %.2fm "
                     "[cell=(%d,%d) yaw=%.1fdeg F=%.2f L=%.2f R=%.2f pose=(%.3f,%.3f)] -> marking WALL",
                     nx, ny, sdist, reach_thr, curr_x_, curr_y_,
                     current_yaw_ * 180.0 / ULTRA_PI,
                     us_[US_FRONT], us_[US_LEFT], us_[US_RIGHT],
                     pose_.pose_x, pose_.pose_y);
            explore_path_len_ = 0;
            explore_phase_ = 0;
            return DriveCmd{0.0, 0.0};
          }
        }
      }
      explore_obs_confirm_ = 0;

      explore_target_yaw_ = yawForDelta(nx - curr_x_, ny - curr_y_);
      explore_phase_ = 11;
      /* fall through */
    }

    if (explore_phase_ == 11) {
      double ang;
      if (!imuTurn(explore_target_yaw_, ang))
        return DriveCmd{0.0, ang};
      const bool is_final = (explore_path_index_ == explore_path_len_ - 1);
      explore_obs_confirm_ = 0;
      pose_.resetEncoderBlock(odom_m); /* discard the IMU-stability coast */
      heading_locked_ = false;
      if (is_final) {
        scan_wait_ = 0;
        explore_phase_ = 12;
      } else {
        explore_phase_ = 2;
      }
      return DriveCmd{0.0, 0.0};
    }

    if (explore_phase_ == 12) {
      if (++scan_wait_ < (int)cfg_.wait_scan_ticks)
        return DriveCmd{0.0, 0.0};
      pose_.resetEncoderBlock(odom_m);
      heading_locked_ = false;
      explore_phase_ = 2;
      /* fall through */
    }

    if (explore_phase_ == 2) {
      const bool is_final = (explore_path_index_ == explore_path_len_ - 1);
      int tx_cell = 0, ty_cell = 0;
      explorePathXY(explore_path_index_, tx_cell, ty_cell);

      /* phase-2 first-tick gate: cleanest encoder reference right before drive begins */
      if (!heading_locked_) {
        pose_.resetEncoderBlock(odom_m);
        heading_locked_ = true;
      }

      double rem = 0.0;
      bool blk_done = false;
      if (cfg_.explore_pose_anchored) {
        double tx, tyc;
        lat_.cellToIdealPose(tx_cell, ty_cell, tx, tyc);
        rem = (tx - pose_.pose_x) * std::cos(explore_target_yaw_) +
              (tyc - pose_.pose_y) * std::sin(explore_target_yaw_);
        const double enc_safety = cfg_.oneblock_dist_m * cfg_.pose_gate_enc_safety;
        blk_done = (rem <= cfg_.forward_brake_margin_m) ||
                   (pose_.encValid() && pose_.encDist() >= enc_safety);
      } else {
        double stop = cfg_.oneblock_dist_m - cfg_.forward_brake_margin_m;
        if (stop < 0.0)
          stop = 0.0;
        const double enc = pose_.encValid() ? pose_.encDist() : 0.0;
        rem = cfg_.oneblock_dist_m - enc;
        blk_done = pose_.encValid() && enc >= stop;
      }

      if (blk_done) {
        explore_obs_confirm_ = 0;
      } else {
        const bool front_blocked = us_[US_FRONT] <= cfg_.min_safe_dist;
        bool blocked = front_blocked;
        if (is_final) {
          const double diag_hard = cfg_.min_safe_dist_front * 1.0;
          const bool diag_blocked = us_[US_FRONT_LEFT] <= cfg_.min_safe_dist_front ||
                                    us_[US_FRONT_RIGHT] <= cfg_.min_safe_dist_front ||
                                    us_[US_FRONT_LEFT] <= diag_hard ||
                                    us_[US_FRONT_RIGHT] <= diag_hard;
          blocked = front_blocked || diag_blocked;
        }
        if (blocked) {
          if (++explore_obs_confirm_ < (int)cfg_.obstacle_confirm_ticks)
            return DriveCmd{0.0, 0.0};
          explore_obs_confirm_ = 0;

          const double enc = pose_.encValid() ? pose_.encDist() : 0.0;
          const bool within_roundoff =
              withinCommitRoundoff(tx_cell, ty_cell, explore_target_yaw_, cfg_.oneblock_dist_m, enc,
                                   cfg_.explore_pose_anchored);
          const bool wall_adj_free = !is_final && front_blocked &&
                                     grid_.get(tx_cell, ty_cell) == CELL_FREE &&
                                     rem <= cfg_.oneblock_dist_m * 0.5;
          if (within_roundoff || wall_adj_free) {
            curr_x_ = tx_cell;
            curr_y_ = ty_cell;
            if (grid_.get(curr_x_, curr_y_) != CELL_WALL)
              grid_.set(curr_x_, curr_y_, CELL_FREE);
            logEvent("EXPLORE_UNKNOWN: %s (%d,%d) committed [%d/%d] rem=%.3fm F=%.2fm",
                     within_roundoff ? "roundoff waypoint" : "wall-adjacent waypoint",
                     curr_x_, curr_y_, explore_path_index_, explore_path_len_ - 1, rem, us_[US_FRONT]);
            pose_.resetEncoderBlock(odom_m);
            heading_locked_ = false;
            explore_path_index_++;
            explore_phase_ = 1;
            return DriveCmd{0.0, 0.0};
          }

          grid_.set(tx_cell, ty_cell, CELL_WALL); /* confirmed wall -> mark + reverse to curr + replan */
          if (!is_final && ex_bound_ && ex_targeted_) {
            /* Allow the frontier to be re-targeted via another route if one exists. */
            ex_targeted_[ex_path_[explore_path_len_ - 1]] &= ~1u;
          }
          double ix = 0.0, iy = 0.0;
          lat_.cellToIdealPose(curr_x_, curr_y_, ix, iy);
          const double fwd_disp = cfg_.explore_pose_anchored
              ? ((pose_.pose_x - ix) * std::cos(explore_target_yaw_) +
                 (pose_.pose_y - iy) * std::sin(explore_target_yaw_))
              : (pose_.encValid() ? pose_.encDist() : 0.0);
          const double min_rev = (cfg_.reverse_brake_margin_m > 0.02f)
                                     ? (double)cfg_.reverse_brake_margin_m
                                     : 0.02;
          pose_.resetEncoderBlock(odom_m);
          heading_locked_ = false;
          if (fwd_disp > min_rev) {
            explore_rev_dist_ = fwd_disp;
            explore_rev_ref_x_ = pose_.pose_x;
            explore_rev_ref_y_ = pose_.pose_y;
            scan_wait_ = 0;
            explore_phase_ = 21;
            logEvent("EXPLORE_UNKNOWN: blocked at (%d,%d) after %.3fm -> reversing to (%d,%d)",
                     tx_cell, ty_cell, fwd_disp, curr_x_, curr_y_);
          } else {
            explore_phase_ = 0;
            explore_path_len_ = 0;
            logEvent("EXPLORE_UNKNOWN: blocked at (%d,%d) (disp=%.3fm) -> marking WALL",
                     tx_cell, ty_cell, fwd_disp);
          }
          return DriveCmd{0.0, 0.0};
        } else {
          explore_obs_confirm_ = 0;
        }
        /* TODO(HW): intermediate-waypoint safety-corner replan (diag_emerg/left|right_corner). */
        return DriveCmd{cfg_.speed_mps, exploreSteer()};
      }

      /* commit the waypoint cell */
      curr_x_ = tx_cell;
      curr_y_ = ty_cell;
      (void)w;
      if (grid_.get(curr_x_, curr_y_) != CELL_WALL) {
        grid_.set(curr_x_, curr_y_, CELL_FREE);
      }
      if (ex_external_mode_) {
        markExploreNeighbours();
      }
      logEvent("EXPLORE_UNKNOWN: waypoint (%d,%d) committed [%d/%d] F=%.2f L=%.2f R=%.2f pose=(%.3f,%.3f)",
               curr_x_, curr_y_, explore_path_index_, explore_path_len_ - 1,
               us_[US_FRONT], us_[US_LEFT], us_[US_RIGHT], pose_.pose_x, pose_.pose_y);
      pose_.resetEncoderBlock(odom_m);
      heading_locked_ = false;
      explore_path_index_++;
      explore_phase_ = 1; /* re-align (or, if past the end, P1 routes to P3) */
      return DriveCmd{0.0, 0.0};
    }

    if (explore_phase_ == 21) {
      double ix = 0.0, iy = 0.0;
      lat_.cellToIdealPose(curr_x_, curr_y_, ix, iy);
      const double rem_fwd = (pose_.pose_x - ix) * std::cos(explore_target_yaw_) +
                             (pose_.pose_y - iy) * std::sin(explore_target_yaw_);
      const double rev_moved = -((pose_.pose_x - explore_rev_ref_x_) * std::cos(explore_target_yaw_) +
                                 (pose_.pose_y - explore_rev_ref_y_) * std::sin(explore_target_yaw_));
      const double enc_rev = pose_.encValid() ? (-pose_.encDist()) : 0.0;
      const double rev_safety = explore_rev_dist_ * 1.25 + 0.05;
      const bool rev_done = cfg_.explore_pose_anchored
                                ? (rem_fwd <= cfg_.reverse_brake_margin_m ||
                                   rev_moved >= (explore_rev_dist_ - cfg_.reverse_brake_margin_m) ||
                                   enc_rev >= rev_safety)
                                : (enc_rev >= (explore_rev_dist_ - cfg_.reverse_brake_margin_m));
      if (!rev_done) {
        return DriveCmd{-cfg_.speed_mps, exploreSteer()};
      }
      scan_wait_ = 0;
      explore_phase_ = 22;
      return DriveCmd{0.0, 0.0};
    }

    if (explore_phase_ == 22) {
      if (++scan_wait_ < (int)cfg_.wait_scan_ticks)
        return DriveCmd{0.0, 0.0};
      pose_.resetEncoderBlock(odom_m);
      heading_locked_ = false;
      explore_path_len_ = 0;
      explore_phase_ = 0;
      return DriveCmd{0.0, 0.0};
    }

    if (explore_phase_ == 3) {
      if (++scan_wait_ < (int)cfg_.wait_scan_ticks)
        return DriveCmd{0.0, 0.0};
      markExploreNeighbours();
      explore_path_len_ = 0;
      explore_phase_ = 0;
      return DriveCmd{0.0, 0.0};
    }
    return DriveCmd{0.0, 0.0};
  }

  /* ════════════════════════════════════════════════════════════════════════════
   * CORNER-ALIGN (boot) + WALL-SNAP (run-time) — wall-referenced lattice.
   * Faithful port of ultra_mapper.hpp runMapperCornerAlign / computeMapperCornerOrigin /
   * predictMapperWallFace / tryMapperWallSnap. The room is a Manhattan world, so the
   * ultrasonic walls are the ABSOLUTE heading/position reference that bounds gyro+odom
   * dead-reckoning drift on hardware (docs/11, docs/13). corner-align measures the start
   * corner once and sets the metric origin analytically (no physical seating); wall-snap
   * nudges the lattice origin at each block commit to re-reference a KNOWN wall.
   * DEFERRED (drift-suite layer, per request scope): the SLIP estimator + slip feed-forward
   * + monitored-lock recording inside the sim's tryMapperWallSnap. Snap correction is ported.
   * ──────────────────────────────────────────────────────────────────────────── */

  static constexpr int MCARD_DX[4] = {1, 0, -1, 0};
  static constexpr int MCARD_DY[4] = {0, 1, 0, -1};
  double mcardYaw(int c) const {
    static const double off[4] = {0.0, ULTRA_HALF_PI, ULTRA_PI, -ULTRA_HALF_PI};
    return norm(initial_yaw_ + off[c]);
  }

  /* Boot calibration phase machine (mirrors runMapperCornerAlign). Returns the drive cmd. */
  DriveCmd stepCornerAlign() {
    switch (corner_phase_) {
    case 0:
      corner_return_yaw_ = initial_yaw_;
      corner_meas_n_ = 0;
      corner_card_idx_ = 0;
      corner_phase_ = 1;
      return DriveCmd{0.0, 0.0};
    case 1: {
      if (corner_card_idx_ >= 4) {
        corner_phase_ = 3;
        return DriveCmd{0.0, 0.0};
      }
      double ang;
      if (imuTurn(mcardYaw(corner_card_idx_), ang)) {
        corner_settle_count_ = 0;
        corner_sample_count_ = 0;
        corner_phase_ = 2;
        return DriveCmd{0.0, 0.0};
      }
      return DriveCmd{0.0, ang};
    }
    case 2: {
      if (corner_sample_count_ < MAX_CORNER_SAMPLES) {
        corner_front_samples_[corner_sample_count_++] = us_[US_FRONT];
      }
      corner_settle_count_++;
      if (corner_settle_count_ >= (int)cfg_.corner_align_settle_ticks) {
        const double fd = ultraMedianValidRange(corner_front_samples_, corner_sample_count_);
        if (fd < cfg_.corner_detect_m && corner_meas_n_ < 4) {
          corner_meas_[corner_meas_n_].card = corner_card_idx_;
          corner_meas_[corner_meas_n_].fd = fd;
          corner_meas_[corner_meas_n_].px = pose_.pose_x;
          corner_meas_[corner_meas_n_].py = pose_.pose_y;
          corner_meas_n_++;
          logEvent("CORNER_ALIGN: wall card=%d fd=%.3fm (median of %d)",
                   corner_card_idx_, fd, corner_sample_count_);
        }
        corner_card_idx_++;
        corner_phase_ = 1;
      }
      return DriveCmd{0.0, 0.0};
    }
    case 3: {
      double ang;
      if (imuTurn(corner_return_yaw_, ang)) {
        corner_phase_ = 4;
        return DriveCmd{0.0, 0.0};
      }
      return DriveCmd{0.0, ang};
    }
    default: { /* case 4: compute origin, anchor first gate, return to IDLE */
      computeCornerOrigin();
      if (cfg_.pose_anchored_blocks) {
        double ix, iy;
        lat_.cellToIdealPose(lat_.origin_x, lat_.origin_y, ix, iy);
        last_commit_x_ = ix;
        last_commit_y_ = iy;
        last_commit_valid_ = true;
      }
      corner_align_done_ = true;
      target_yaw_ = initial_yaw_;
      state_ = MapperState::IDLE;
      return DriveCmd{0.0, 0.0};
    }
    }
  }

  /* Analytic wall-referenced origin -> lat_.pose_start_ (mirrors computeMapperCornerOrigin).
   * For a wall in cardinal c at believed pose (px,py): the cell-centre projection on u_c is
   * (px,py)·u_c + (mount + fd - conv). Two ~perpendicular walls give the full 2-D centre;
   * one wall fixes its axis (perp axis falls back to the current pose). None -> keep spawn. */
  void computeCornerOrigin() {
    if (corner_meas_n_ == 0)
      return;
    const double mount = cfg_.corner_align_front_mount_m;
    const double conv = cfg_.corner_align_wall_conv_m;
    auto uOf = [&](int c, double &ux, double &uy) {
      const double y = mcardYaw(c);
      ux = std::cos(y);
      uy = std::sin(y);
    };
    double uax, uay;
    uOf(corner_meas_[0].card, uax, uay);
    const double sa =
        (corner_meas_[0].px * uax + corner_meas_[0].py * uay) + (mount + corner_meas_[0].fd - conv);
    int bi = -1;
    for (int i = 1; i < corner_meas_n_; ++i) {
      double ubx, uby;
      uOf(corner_meas_[i].card, ubx, uby);
      if (std::fabs(uax * ubx + uay * uby) < 0.2) {
        bi = i;
        break;
      }
    }
    double cx, cy;
    if (bi >= 0) {
      double ubx, uby;
      uOf(corner_meas_[bi].card, ubx, uby);
      const double sb =
          (corner_meas_[bi].px * ubx + corner_meas_[bi].py * uby) + (mount + corner_meas_[bi].fd - conv);
      cx = sa * uax + sb * ubx;
      cy = sa * uay + sb * uby;
    } else {
      const double upx = -uay, upy = uax; /* perpendicular axis */
      const double sp = pose_.pose_x * upx + pose_.pose_y * upy;
      cx = sa * uax + sp * upx;
      cy = sa * uay + sp * upy;
    }
    lat_.pose_start_x = cx;
    lat_.pose_start_y = cy;
    logEvent("CORNER_ALIGN: computed origin pose_start=(%.3f, %.3f) from %d measurements (bi=%d)", cx, cy, corner_meas_n_, bi);
  }

  /* Near KNOWN wall-face distance (m) from cell (fx,fy) along cardinal c, scanning the grid.
   * Returns false on UNKNOWN/out-of-bounds before a committed WALL (never chase a guess). */
  bool predictWallFace(int fx, int fy, int c, int max_cells, double &pred, int &wx, int &wy) {
    int cx = fx, cy = fy;
    for (int k = 1; k <= max_cells; ++k) {
      cx += MCARD_DX[c];
      cy += MCARD_DY[c];
      if (!grid_.inBounds(cx, cy))
        return false;
      const uint8_t v = grid_.get(cx, cy);
      if (v == CELL_WALL) {
        wx = cx;
        wy = cy;
        pred = (k - 1) * cfg_.oneblock_dist_m + cfg_.corner_align_wall_conv_m;
        return true;
      }
      if (v != CELL_FREE)
        return false; /* UNKNOWN frontier -> uncertain */
    }
    return false;
  }

  /* Run-time wall-snap at a block commit (mirrors tryMapperWallSnap minus the slip layer).
   * Cross-track from the nearer side wall; along-track from the front wall (opt-in). Nudges
   * lat_.pose_start_ toward the KNOWN wall by clamp(K·e). No-op without injected/real drift. */
  void tryWallSnap() {
    if (!cfg_.wall_snap_enable && !cfg_.wall_snap_hard_mode)
      return;
    int d_drive = -1;
    for (int c = 0; c < 4; ++c)
      if (std::fabs(norm(mcardYaw(c) - target_yaw_)) < 0.2) {
        d_drive = c;
        break;
      }
    if (d_drive < 0)
      return; /* diagonal/odd heading */

    const int max_cells = (int)(cfg_.wall_snap_max_m / cfg_.oneblock_dist_m) + 1;
    const int c_left = (d_drive + 1) % 4, c_right = (d_drive + 3) % 4;
    /* Exclude ULTRA_RANGE_OPEN_M (1.00m) open-space timeouts even if wall_snap_max_m == 1.0m. */
    const double open_cap = (double)ULTRA_RANGE_OPEN_M - 0.05;
    const double eff_max_m = ((double)cfg_.wall_snap_max_m < open_cap) ? (double)cfg_.wall_snap_max_m : open_cap;
    const double block_lookback = cfg_.oneblock_dist_m * 1.35;
    double med_l = 0.0, med_r = 0.0, med_f = 0.0;
    const bool lok = ultraStableWallSample(side_samples_l_, side_samples_l_count_, last_odom_m_, block_lookback, med_l) &&
                     med_l >= cfg_.wall_snap_min_m && med_l <= eff_max_m;
    const bool rok = ultraStableWallSample(side_samples_r_, side_samples_r_count_, last_odom_m_, block_lookback, med_r) &&
                     med_r >= cfg_.wall_snap_min_m && med_r <= eff_max_m;
    const bool fok = cfg_.wall_snap_front &&
                     ultraStableWallSample(front_samples_, front_samples_count_, last_odom_m_, block_lookback, med_f) &&
                     med_f >= cfg_.wall_snap_min_m && med_f <= eff_max_m;

    if (cfg_.wall_snap_enable) {
      double cx, cy;
      lat_.cellToIdealPose(curr_x_, curr_y_, cx, cy);
      mapper_slip_cross_fired_ = false;

      /* cross_sign: +1 = robot-LEFT side wall, -1 = robot-RIGHT, 0 = along-track (front). */
      auto attempt = [&](int c, double r, double mount, int cross_sign) {
        if (r < cfg_.wall_snap_min_m || r > eff_max_m)
          return;
        double pred;
        int wx, wy;
        if (!predictWallFace(curr_x_, curr_y_, c, max_cells, pred, wx, wy))
          return;
        const double ux = std::cos(mcardYaw(c)), uy = std::sin(mcardYaw(c));
        const double measured = (pose_.pose_x * ux + pose_.pose_y * uy) + mount + r;
        const double predicted = (cx * ux + cy * uy) + pred;
        const double e = measured - predicted;
        if (std::fabs(e) > cfg_.wall_snap_gate_m) {
          logEvent("[WALL_SNAP] card=%d r=%.3fm e=%.4fm > gate=%.4fm rejected", c, r, e, cfg_.wall_snap_gate_m);
          return; /* spurious echo / inconsistent */
        }
        /* Ignore <=1.5cm quantization jitter so HC-SR04 1cm noise doesn't nudge the lattice. */
        constexpr double kWallSnapDeadbandM = 0.015;
        double corr = 0.0;
        if (std::fabs(e) >= kWallSnapDeadbandM) {
          corr = cfg_.wall_snap_k * e;
          const double mx = cfg_.wall_snap_max_corr_cells * cfg_.oneblock_dist_m;
          if (corr > mx)
            corr = mx;
          else if (corr < -mx)
            corr = -mx;
          lat_.pose_start_x += corr * ux;
          lat_.pose_start_y += corr * uy;
          logEvent("[WALL_SNAP] card=%d r=%.3fm e=%.4fm corr=%.4fm cross=%+d",
                   c, r, e, corr, cross_sign);
        }
        if (cross_sign != 0) {
          /* an ACCEPTED, |e|<=gate side wall is a reliable perpendicular ruler: feed the
           * monitored lock + the systematic-slip estimator (per-block, body-left). */
          mapper_last_perp_wall_seen_ = true;
          mapper_last_perp_e_ = e;
          mapper_slip_cross_fired_ = true;
          const double rate = (cross_sign * corr) / cfg_.oneblock_dist_m;
          if (mapper_blocks_since_turn_ >= (int)cfg_.slip_skip_after_turn &&
              std::fabs(rate) <= cfg_.slip_max_per_m) {
            if (mapper_slip_samples_ == 0)
              mapper_slip_bodyleft_per_m_ = rate;
            else
              mapper_slip_bodyleft_per_m_ =
                  (1.0 - cfg_.slip_ewma_alpha) * mapper_slip_bodyleft_per_m_ +
                  cfg_.slip_ewma_alpha * rate;
            mapper_slip_samples_++;
            logEvent("[SLIP_EST] rate=%.5f/m ewma=%.5f/m samples=%d",
                     rate, mapper_slip_bodyleft_per_m_, mapper_slip_samples_);
          }
        }
      };

      if (lok && (!rok || med_l <= med_r))
        attempt(c_left, med_l, cfg_.wall_snap_side_mount_m, +1);
      else if (rok)
        attempt(c_right, med_r, cfg_.wall_snap_side_mount_m, -1);

      if (fok)
        attempt(d_drive, med_f, cfg_.corner_align_front_mount_m, 0);

      /* open-space feed-forward: no cross-track snap this commit -> replay the learned
       * systematic slip so dead-reckoning can't run free between walls. */
      if (!mapper_slip_cross_fired_)
        applySlipFeedforward(d_drive);
    }

    /* Hard Mode: Ultrasonic corridor heading squaring from multi-sample side sensor slope */
    if (cfg_.wall_snap_hard_mode) {
      applyHardHeadingSquaring(d_drive, max_cells, c_left, c_right, lok, rok);
    }
  }

  /* Hard mode: Ultrasonic corridor heading squaring from multi-sample side sensor slope.
   * Operates on EITHER or BOTH side walls across a rolling multi-block window (including
   * Row 1 before any prior wall cells exist). Excludes 1.00m open-space timeouts, rejects
   * single-ping EMI/doorway outliers via median + linear-fit RMS checks, and resets the
   * sample window after applying a correction so pre-correction tilt is never double-counted.
   *
   * Slope sign convention (driving +x):
   *   Left wall:  slope<0 means car approaching -> tilting toward left wall -> +yaw error (CCW)
   *               slope>0 means car receding    -> tilting away from left   -> -yaw error (CW)
   *   Right wall: slope<0 means car approaching -> tilting toward right wall -> -yaw error (CW)
   *               slope>0 means car receding    -> tilting away from right  -> +yaw error (CCW)
   * Unified: tilt_L = -atan(slope_L),  tilt_R = +atan(slope_R).  Both detect both directions. */
  void applyHardHeadingSquaring(int d_drive, int max_cells, int c_left, int c_right, bool lok, bool rok) {
    (void)d_drive;
    (void)max_cells;
    (void)c_left;
    (void)c_right;
    (void)lok;
    (void)rok;
    if (!cfg_.wall_snap_hard_mode || state_ != MapperState::MOVE_FORWARD)
      return;

    /* Compute tilt from each available side across its rolling sample buffer. */
    double tilt_sum = 0.0;
    int tilt_count = 0;
    bool left_valid = false, right_valid = false;

    auto fitSlope = [&](const UltraSideSample* samples, int n) -> double {
      /* Returns sentinel (>=900) on failure. Require >= 6 samples spanning >= 0.50m
       * (~2 blocks) so 1cm HC-SR04 quantization on block 1 never triggers fake tilt. */
      if (n < 6) return 999.0;
      if ((last_odom_m_ - samples[n - 1].odom) > 0.25) return 999.0;

      /* Median-based outlier rejection: keeps smooth tilted walls (up to ~8 deg over 0.9m)
       * while dropping isolated EMI dips and edge spikes instead of aborting the whole block. */
      double sorted[ULTRA_WALL_MAX_SAMPLES];
      for (int i = 0; i < n; ++i) sorted[i] = samples[i].dist;
      for (int i = 1; i < n; ++i) {
        const double key = sorted[i];
        int j = i - 1;
        while (j >= 0 && sorted[j] > key) { sorted[j + 1] = sorted[j]; j--; }
        sorted[j + 1] = key;
      }
      const double med = (n & 1) ? sorted[n / 2] : 0.5 * (sorted[n / 2 - 1] + sorted[n / 2]);

      UltraSideSample inliers[ULTRA_WALL_MAX_SAMPLES];
      int ni = 0;
      for (int i = 0; i < n; ++i) {
        if (std::fabs(samples[i].dist - med) <= 0.075) {
          inliers[ni++] = samples[i];
        }
      }
      if (ni < 6) return 999.0;

      /* Use the trailing contiguous segment among inliers (breaks on real step/doorway >0.08m). */
      int start_idx = 0;
      for (int i = ni - 1; i >= 1; --i) {
        if (std::fabs(inliers[i].dist - inliers[i - 1].dist) > 0.08) {
          start_idx = i;
          break;
        }
      }
      const int m = ni - start_idx;
      if (m < 6) return 999.0;
      const double span = inliers[ni - 1].odom - inliers[start_idx].odom;
      if (span < 0.50) return 999.0;

      double sum_x = 0.0, sum_d = 0.0;
      for (int i = start_idx; i < ni; ++i) { sum_x += inliers[i].odom; sum_d += inliers[i].dist; }
      const double mx = sum_x / m, md = sum_d / m;
      double s_xx = 0.0, s_xd = 0.0;
      for (int i = start_idx; i < ni; ++i) {
        const double dx = inliers[i].odom - mx;
        s_xx += dx * dx;
        s_xd += dx * (inliers[i].dist - md);
      }
      if (s_xx < 1e-4) return 999.0;
      const double slope = s_xd / s_xx;

      /* Residual RMS gate: reject jagged/non-planar clutter (> 2.5 cm RMS). */
      double sse = 0.0;
      for (int i = start_idx; i < ni; ++i) {
        const double err_d = inliers[i].dist - (md + slope * (inliers[i].odom - mx));
        sse += err_d * err_d;
      }
      if (std::sqrt(sse / m) > 0.025) return 999.0;
      return slope;
    };

    {
      const double slope = fitSlope(side_samples_l_, side_samples_l_count_);
      if (slope < 900.0) {
        left_valid = true;
        tilt_sum += -std::atan(slope);  /* left wall: approaching = CCW tilt = +yaw */
        tilt_count++;
      }
    }
    {
      const double slope = fitSlope(side_samples_r_, side_samples_r_count_);
      if (slope < 900.0) {
        right_valid = true;
        tilt_sum += std::atan(slope);   /* right wall: approaching = CW tilt = -yaw */
        tilt_count++;
      }
    }

    if (tilt_count == 0)
      return;

    const double meas_tilt = tilt_sum / tilt_count;

    /* Deadband (< 1.5 deg): ignore minor HC-SR04 quantization noise over 0.50m (atan(1cm/50cm)=1.15deg). */
    constexpr double kHardMinTiltRad = 1.5 * ULTRA_PI / 180.0;
    if (std::fabs(meas_tilt) < kHardMinTiltRad)
      return;

    if (std::fabs(meas_tilt) > cfg_.wall_snap_hard_max_gate_rad) {
      logEvent("[WALL_SNAP_HARD] tilt=%.2fdeg > gate=%.2fdeg rejected (walls=%s%s)",
               meas_tilt * 180.0 / ULTRA_PI, cfg_.wall_snap_hard_max_gate_rad * 180.0 / ULTRA_PI,
               left_valid ? "L" : "", right_valid ? "R" : "");
      return;
    }

    double corr = cfg_.wall_snap_hard_k * meas_tilt;
    if (corr > cfg_.wall_snap_hard_max_corr_rad)
      corr = cfg_.wall_snap_hard_max_corr_rad;
    else if (corr < -cfg_.wall_snap_hard_max_corr_rad)
      corr = -cfg_.wall_snap_hard_max_corr_rad;

    yaw_corr_offset_ = norm(yaw_corr_offset_ + corr);
    current_yaw_ = norm(current_yaw_ + corr);
    if (std::fabs(corr) > 1e-4) {
      /* Start a fresh window after rotating heading so pre-correction tilt is not double-counted. */
      resetSideSamples();
    }
    logEvent("[WALL_SNAP_HARD] walls=%s%s n_walls=%d tilt=%.2fdeg corr=%.2fdeg offset=%.2fdeg",
             left_valid ? "L" : "", right_valid ? "R" : "", tilt_count,
             meas_tilt * 180.0 / ULTRA_PI, corr * 180.0 / ULTRA_PI,
             yaw_corr_offset_ * 180.0 / ULTRA_PI);
  }

  /* TODO: Front sensor dual-echo heading squaring (FL vs FR at perpendicular wall stops).
   * Deferred per user request — side-sensor slope integration is primary. */

  /* Replay the learned body-left slip as a pose_start_ nudge on a commit with no side wall.
   * "wall-snap from memory." No-op until the estimator has converged. */
  void applySlipFeedforward(int d_drive) {
    if (!cfg_.slip_ff_enable || mapper_slip_samples_ < (int)cfg_.slip_min_samples)
      return;
    const int c_left = (d_drive + 1) % 4;
    const double ux = std::cos(mcardYaw(c_left)), uy = std::sin(mcardYaw(c_left));
    double corr = cfg_.slip_ff_k * mapper_slip_bodyleft_per_m_ * cfg_.oneblock_dist_m;
    const double mx = cfg_.wall_snap_max_corr_cells * cfg_.oneblock_dist_m;
    if (corr > mx)   corr = mx;
    else if (corr < -mx) corr = -mx;
    if (std::fabs(corr) < 1e-6)
      return;
    lat_.pose_start_x += corr * ux;
    lat_.pose_start_y += corr * uy;
    logEvent("[SLIP_FF] corr=%.5fm ewma=%.5f/m samples=%d", corr, mapper_slip_bodyleft_per_m_, mapper_slip_samples_);
  }


  /* Mark cells FREE along the driven axis between (ox,oy) and (nx,ny).
   * Closes gaps on multi-cell commits; when clear_walls=true (MOVE_FORWARD), overwrites
   * any stale side-predicted CELL_WALL in skipped cells that the car physically drove through. */
  void fillFreeSegment(int ox, int oy, int nx, int ny, bool down, bool clear_walls = false) {
    if (down) {
      const int step = (ny >= oy) ? 1 : -1;
      for (int y = oy; y != ny; y += step)
        if (clear_walls || grid_.get(nx, y) != CELL_WALL)
          grid_.set(nx, y, CELL_FREE);
    } else {
      const int step = (nx >= ox) ? 1 : -1;
      for (int x = ox; x != nx; x += step)
        if (clear_walls || grid_.get(x, ny) != CELL_WALL)
          grid_.set(x, ny, CELL_FREE);
    }
  }

  /* grid cell one block ahead along the current sweep heading (direction-aware) */
  void cellAhead(int &ax, int &ay) const {
    ax = curr_x_ + ((direction_ == DIR_RIGHT) ? 1 : -1);
    ay = curr_y_;
  }

  /* heading for the current sweep direction / the step-down move */
  double sweepYaw() const {
    return norm(initial_yaw_ + ((direction_ == DIR_RIGHT) ? 0.0 : ULTRA_PI));
  }
  double stepDownYaw() const {
    return norm(initial_yaw_ + sweep_vertical_dir_ * ULTRA_HALF_PI);
  }
  static int flipDir(int d) { return (d == DIR_RIGHT) ? DIR_LEFT : DIR_RIGHT; }

  /* While FACING the step-down heading (i.e. at a row transition, just after MOVE_DOWN), the
   * side sensor that looks along the previous sweep row's travel direction. Used by NEXT_ROW
   * to detect a re-entry path (open space continuing in the just-finished row's direction). */
  ultra_sensor_id_t sideTowardPrevDir(int prevdir) const {
    return ((prevdir == DIR_RIGHT) == (sweep_vertical_dir_ > 0)) ? US_RIGHT : US_LEFT;
  }

  /* which side sensor looks toward the step-down direction for the current sweep */
  ultra_sensor_id_t stepDownSensor() const {
    const bool left = (direction_ == DIR_RIGHT) == (sweep_vertical_dir_ > 0);
    return left ? US_LEFT : US_RIGHT;
  }
  /* the front diagonal on the step-down side (for the FIND_SPACE opening pre-validation) */
  ultra_sensor_id_t stepDownDiagSensor() const {
    return (stepDownSensor() == US_LEFT) ? US_FRONT_LEFT : US_FRONT_RIGHT;
  }

  /* 3-zone proportional turn toward `target`. Sets `ang`; returns true once held within
   * yaw_tolerance for turn_stable_ticks. (Faithful to the sim's performImuTurn shape.)
   *
   * Resilience policy (g_gyro_abort_turn):
   *   Previously this returned true (turn "done") on any yaw anomaly, which caused
   *   CORNER_ALIGN to advance to the settle phase before actually reaching the target.
   *   Now: on abort, we clear the flag, reset the stable count, and RESUME the turn.
   *   The error term is recomputed from the current (possibly corrected) yaw so the
   *   car always drives toward the real target.  A per-turn abort counter caps this
   *   at IMUTURN_MAX_ABORTS to prevent a genuine sensor failure from spinning forever. */
  static constexpr int IMUTURN_MAX_ABORTS = 6;
  bool imuTurn(double target, double &ang) {
#if ULTRA_ENABLE_WIFI
    /* g_gyro_abort_turn is defined in firmware_main.cpp (firmware-only).
     * In the host-sim build this block is compiled out. */
    extern bool g_gyro_abort_turn;
    if (g_gyro_abort_turn) {
      g_gyro_abort_turn = false;
      turn_stable_count_ = 0;
      turn_abort_count_++;

      if (turn_abort_count_ > IMUTURN_MAX_ABORTS) {
        /* Exceeded the safety cap: genuine sensor failure or runaway.
         * Force-exit to let the FSM recover gracefully rather than spinning forever. */
        turn_abort_count_ = 0;
        ang = 0.0;
        extern void webLog(const char*, const char*, const char*);
        webLog("warn", "FSM", "[IMUTURN_RUNAWAY] Too many aborts on one turn — forcing exit to prevent spin.");
        return true;
      }

      /* Resume: fall through to the normal error computation below.
       * The car will immediately start driving toward target from wherever it currently is. */
      {
        extern void webLog(const char*, const char*, const char*);
        char msg[80];
        snprintf(msg, sizeof(msg),
                 "[IMUTURN_RESUME] yaw abort #%d — resuming turn toward target", turn_abort_count_);
        webLog("warn", "FSM", msg);
      }
    }
#endif /* ULTRA_ENABLE_WIFI */
    /* Auto-reset abort count and turn tracking when a new turn begins (different target). */
    if (std::fabs(norm(target - last_imu_target_)) > 0.01) {
      last_imu_target_ = target;
      turn_abort_count_ = 0;
      turn_stable_count_ = 0;
      turn_overshot_ = false;
      const double init_err = norm(target - current_yaw_);
      turn_initial_dir_ = (init_err > 0) ? 1 : -1;
      turn_last_cmd_ = 0.0;
      turn_ticks_ = 0;
      turn_stall_ticks_ = 0;
      turn_prev_yaw_ = current_yaw_;
      last_turn_stalled_ = false;
    }
    if (turn_ticks_ == 0) {
      turn_prev_yaw_ = current_yaw_;
      last_turn_stalled_ = false;
    }
    turn_ticks_++;
    const double err = norm(target - current_yaw_);
    if (std::fabs(err) < cfg_.yaw_tolerance) {
      ang = 0.0;
      turn_last_cmd_ = 0.0;
      turn_stall_ticks_ = 0;
#if ULTRA_ENABLE_WIFI
      extern float g_last_gyro_rate;
      if (std::fabs(g_last_gyro_rate) < 0.05f) {
        ++turn_stable_count_;
      } else {
        turn_stable_count_ = 0;
      }
#else
      ++turn_stable_count_;
#endif
      if (turn_stable_count_ >= (int)cfg_.turn_stable_ticks) {
        turn_stable_count_ = 0;
        turn_abort_count_ = 0;  /* clear abort count on successful completion */
        turn_overshot_ = false;
        turn_initial_dir_ = 0;
        turn_ticks_ = 0;
        turn_stall_ticks_ = 0;
        return true;
      }
      return false;
    }
    turn_stable_count_ = 0;

    /* Stall / timeout escape: if physically pinned against a wall in creep zone
     * (e.g. -93.1 deg vs -90.0 deg with F=0.05m), release after 40 stalled ticks (2s)
     * within <=10 deg, 100 stalled ticks (5s) at any angle, or 2000 total ticks (100s)
     * safety ceiling (long enough for 180 deg slow-creep turns at 0.05 rad/s). */
    const double dyaw = std::fabs(norm(current_yaw_ - turn_prev_yaw_));
    turn_prev_yaw_ = current_yaw_;
    if (dyaw < 0.002) {
      ++turn_stall_ticks_;
    } else {
      turn_stall_ticks_ = 0;
    }
    if ((turn_stall_ticks_ >= 40 && std::fabs(err) <= 0.175) ||
        turn_stall_ticks_ >= 100 ||
        turn_ticks_ >= 2000) {
      logEvent(turn_ticks_ >= 2000
                   ? "[IMUTURN_TIMEOUT] err=%.2fdeg ticks=%d -> releasing turn"
                   : "[IMUTURN_STALL] err=%.2fdeg stall_ticks=%d -> releasing turn",
               err * 180.0 / ULTRA_PI,
               turn_ticks_ >= 2000 ? turn_ticks_ : turn_stall_ticks_);
      last_turn_stalled_ = (std::fabs(err) > 0.175); /* > ~10 deg remaining -> severe stall */
      ang = 0.0;
      turn_last_cmd_ = 0.0;
      turn_stable_count_ = 0;
      turn_abort_count_ = 0;
      turn_overshot_ = false;
      turn_initial_dir_ = 0;
      turn_ticks_ = 0;
      turn_stall_ticks_ = 0;
      return true;
    }
    const double s = (err > 0) ? 1.0 : -1.0;

    /* Detect overshoot: error sign opposes initial turn direction */
    if (turn_initial_dir_ != 0 && ((turn_initial_dir_ > 0 && err < 0) || (turn_initial_dir_ < 0 && err > 0))) {
      turn_overshot_ = true;
    }

    /* Dynamic brake on direction reversal:
     * When reversing direction mid-turn (e.g. transitioning into overshoot recovery),
     * pause for 1 tick with ang=0 to let mechanical momentum and H-bridge back-EMF dissipate. */
    if (turn_last_cmd_ != 0.0 && ((turn_last_cmd_ > 0 && s < 0) || (turn_last_cmd_ < 0 && s > 0))) {
      ang = 0.0;
      turn_last_cmd_ = 0.0;
      return false;
    }

    /* Overshoot recovery provision:
     * If the robot overshoots target (e.g. by 10 degrees or up to ~20 deg / 0.35 rad),
     * recover back towards target using slow creep speed rather than aggressive high speed.
     * This reliably eliminates back-and-forth oscillations across the target angle. */
    const double overshoot_recovery_zone = (cfg_.turn_creep_zone > 0.35f) ? (double)cfg_.turn_creep_zone : 0.35;
    const bool in_creep = (std::fabs(err) <= cfg_.turn_creep_zone) || 
                          (turn_overshot_ && std::fabs(err) <= overshoot_recovery_zone);

    if (!cfg_.use_proportional_turn) {
      ang = s * cfg_.turn_creep_vel;
    } else if (in_creep) {
      /* Creep zone / Overshoot recovery: slow, precise speed to settle reliably with no oscillation */
      ang = s * cfg_.turn_creep_vel;
    } else {
      /* Fast zone: proportional speed clamped to turn_max_vel */
      double a = cfg_.turn_kp * err;
      if (a > cfg_.turn_max_vel)
        a = cfg_.turn_max_vel;
      if (a < -cfg_.turn_max_vel)
        a = -cfg_.turn_max_vel;
      ang = a;
    }
    turn_last_cmd_ = ang;
    return false;
  }

  static double norm(double a) {
    while (a > ULTRA_PI)
      a -= 2.0 * ULTRA_PI;
    while (a <= -ULTRA_PI)
      a += 2.0 * ULTRA_PI;
    return a;
  }

  /* config + modules */
  ultra_config_t cfg_{};
  UltraGrid grid_;
  UltraPoseIntegrator pose_;
  UltraLattice lat_;
  UltraBlockGate gate_;

  /* FSM state */
  void (*log_cb_)(const char* msg) = nullptr;

  void logEvent(const char* format, ...) const {
    if (!log_cb_) return;
    char buf[256];
    va_list args;
    va_start(args, format);
    vsnprintf(buf, sizeof(buf), format, args);
    va_end(args);
    log_cb_(buf);
  }

  MapperState state_ = MapperState::IDLE;
  bool pause_requested_ = false;
  MapperState resume_state_ = MapperState::IDLE;
  bool active_ = false;
  bool initial_yaw_captured_ = false;
  bool heading_locked_ = false;
  bool mid_row_realign_ = false;
  bool last_commit_valid_ = false;
  double initial_yaw_ = 0.0;
  double target_yaw_ = 0.0;
  double current_yaw_ = 0.0;
  double heading_integral_ = 0.0;  /* I-term accumulator for forward heading PI controller */
  double last_commit_x_ = 0.0;
  double last_commit_y_ = 0.0;
  static constexpr bool kSideEvalBlocking = true; /* true = wait for kMinSideEvalTicks before block commit/exit */
  static constexpr int kMinSideEvalTicks = 8;
  int side_total_ticks_ = 0;
  int side_l_wall_ticks_ = 0;
  int side_r_wall_ticks_ = 0;
  bool mark_row_start_pending_ = false;
  int curr_x_ = 0;
  int curr_y_ = 0;
  int turn_stable_count_ = 0;
  int turn_abort_count_  = 0;  /* # of g_gyro_abort_turn events on the current imuTurn call */
  double last_imu_target_ = 0.0; /* last target passed to imuTurn — detects new-turn transitions */
  int turn_initial_dir_ = 0;   /* +1 for CCW, -1 for CW at start of turn */
  bool turn_overshot_ = false; /* true once heading crosses target (overshoot detected) */
  double turn_last_cmd_ = 0.0; /* last angular command issued (for reversal damping) */
  int turn_ticks_ = 0;         /* ticks spent in current imuTurn */
  int turn_stall_ticks_ = 0;   /* consecutive ticks with <0.002 rad yaw change */
  double turn_prev_yaw_ = 0.0; /* previous tick's yaw for turn stall detection */
  bool last_turn_stalled_ = false; /* true when imuTurn released due to severe stall (>10deg) */
  int direction_ = DIR_RIGHT;     /* sweep direction along grid X */
  int sweep_vertical_dir_ = 1;    /* step-down direction along grid Y (+1/-1) */
  bool down_committed_ = false;   /* set by commitCell when a MOVE_DOWN cell lands */
  int row_start_x_ = 0;           /* grid X where the current forward row began */
  int side_clear_count_ = 0;      /* Shared stationary side-open tick counter */
  double fs_clear_odom_start_ = -1.0; /* FIND_SPACE: odom (m) when gap opened; -1 = not tracking */
  int fs_open_ticks_ = 0;         /* FIND_SPACE: open ticks accumulated for current gap */
  int fs_blocked_ticks_ = 0;      /* FIND_SPACE: consecutive blocked ticks debouncing a dip */
  bool fs_far_scanning_ = false;  /* FIND_SPACE: stationary corner scan at far wall */
  bool fs_failed_x_valid_ = false;/* FIND_SPACE: skip re-opening on the exact cell MOVE_DOWN just failed */
  int fs_last_failed_x_ = 0;
  bool fs_turn_logged_ = false;   /* FIND_SPACE: emit backtrack-turn log once per turn */
  uint8_t fs_log_ticks_ = 0;      /* FIND_SPACE: rate-limiter for periodic progress logs */
  bool previous_iter_find_space_ = false; /* last step-down came from FIND_SPACE */
  bool find_space_used_ = false;  /* FIND_SPACE was entered at least once (diagnostics) */
  bool explore_used_ = false;     /* EXPLORE_UNKNOWN was entered at least once (diagnostics) */
  int obs_confirm_ = 0;           /* Obstacle confirmation counter */
  int obs_confirm_front_ = 0;     /* Independent front-channel confirmation */
  int obs_confirm_right_diag_ = 0;/* Independent right-diag confirmation */
  int obs_confirm_left_diag_ = 0; /* Independent left-diag confirmation */
  int recovery_stall_ticks_ = 0;  /* RE_ENTRY_RECOVERY: ticks commanding drive with zero odom */
  double recovery_stall_odom_ = 0.0;
  double us_[US_COUNT] = {0, 0, 0, 0, 0};
  double last_odom_m_ = 0.0;      /* most recent signed odom (for mid-state encoder resets) */
  DriveCmd last_cmd_;

  /* ── EXPLORE_UNKNOWN state + caller scratch (bindExploreScratch) ──────────────── */
  bool ex_bound_ = false;
  bool ex_external_mode_ = false;
  bool ex_need_plan_ = false;
  bool ex_ext_done_ = false;
  int32_t *ex_ext_xy_ = nullptr;  /* caller buffer for external (x,y) pairs */
  int ex_ext_cap_ = 0;
  int explore_phase_ = 0;         /* 0 BFS, 1 plan-turn, 11 turning, 12 scan-wait, 2 drive, 3 scan */
  int explore_path_index_ = 0;
  int explore_path_len_ = 0;
  int explore_obs_confirm_ = 0;
  double explore_rev_dist_ = 0.0;
  double explore_rev_ref_x_ = 0.0;
  double explore_rev_ref_y_ = 0.0;
  int scan_wait_ = 0;
  double explore_target_yaw_ = 0.0;
  float *ex_dist_ = nullptr;      /* [N*4]  Dijkstra cost-to-reach (state = cell*4+dir) */
  float *ex_heap_cost_ = nullptr; /* [CAP]  binary-heap keys */
  int32_t *ex_heap_id_ = nullptr; /* [CAP]  binary-heap state ids */
  int32_t *ex_bfs_q_ = nullptr;   /* [N]    frontier-BFS queue (linear cell indices) */
  int32_t *ex_path_ = nullptr;    /* [N]    reconstructed waypoint path (linear indices) */
  uint8_t *ex_pdir_ = nullptr;    /* [N*4]  Dijkstra parent direction (255 = start) */
  uint8_t *ex_bfs_seen_ = nullptr;/* [N]    frontier-BFS visited flags */
  uint8_t *ex_targeted_ = nullptr;/* [N]    frontier cells already targeted this session */
  int32_t ex_cap_ = 0;            /* heap capacity (= N*4) */
  int32_t ex_heap_n_ = 0;         /* live heap size */

  /* ── CORNER_ALIGN (boot) + WALL_SNAP (run-time) state ────────────────────────── */
  bool lattice_anchored_ = false; /* one-time lattice origin anchor done */
  bool corner_align_done_ = false;
  double idle_us_samples_l_[10] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  double idle_us_samples_r_[10] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  int idle_us_sample_count_ = 0;
  int corner_phase_ = 0;
  int corner_card_idx_ = 0;       /* which of the 4 cardinals is being probed */
  int corner_settle_count_ = 0;
  static constexpr int MAX_CORNER_SAMPLES = 16;
  double corner_front_samples_[MAX_CORNER_SAMPLES] = {};
  int corner_sample_count_ = 0;
  double corner_return_yaw_ = 0.0;
  struct CornerMeas {
    int card;
    double fd, px, py;
  };
  CornerMeas corner_meas_[4];     /* up to 4 detected corner walls */
  int corner_meas_n_ = 0;

  /* ── NEXT_ROW re-entry detection + RE_ENTRY_RECOVERY ─────────────────────────── */
  int prev_direction_ = DIR_RIGHT; /* direction of the row just finished */
  bool re_entry_ = false;          /* current forward row is a re-entry (alcove) row */
  int recovery_blocks_ = 0;        /* re-entry blocks to back-track during recovery */
  int recovery_phase_ = 0;
  int next_row_phase_ = 0;
  bool re_entry_ever_ = false;    /* diagnostics: a re-entry row was taken */
  bool recovery_ever_ = false;    /* diagnostics: RE_ENTRY_RECOVERY ran */

  /* ── Drift suite: monitored lock_perp_axis + systematic-slip estimator/feed-forward ── */
  double mapper_last_commit_yaw_ = 0.0;       /* drive heading of the last commit */
  int mapper_blocks_since_turn_ = 99;         /* post-turn skid window (skip 1st commit) */
  bool mapper_last_perp_wall_seen_ = false;   /* a confirmed side wall this commit */
  double mapper_last_perp_e_ = 0.0;           /* believed-vs-wall perpendicular error (m) */
  bool mapper_slip_cross_fired_ = false;      /* a cross-track snap fired this commit */
  double mapper_slip_bodyleft_per_m_ = 0.0;   /* EWMA body-left slip estimate (per metre) */
  int mapper_slip_samples_ = 0;               /* accepted per-block slip samples */

  /* ── Hard Mode Heading Squaring: Side-sensor slope integration ───────────── */
  double yaw_corr_offset_ = 0.0;              /* cumulative heading squaring trim (rad) */
  double heading_lock_odom_ = -999.0;         /* odom (m) when heading_locked_ became true */
  UltraSideSample side_samples_l_[ULTRA_WALL_MAX_SAMPLES];
  UltraSideSample side_samples_r_[ULTRA_WALL_MAX_SAMPLES];
  UltraSideSample front_samples_[ULTRA_WALL_MAX_SAMPLES];
  int side_samples_l_count_ = 0;
  int side_samples_r_count_ = 0;
  int front_samples_count_ = 0;
  double last_sample_odom_l_ = -999.0;
  double last_sample_odom_r_ = -999.0;
  double last_sample_odom_f_ = -999.0;

  void resetFrontSamples() {
    front_samples_count_ = 0;
    last_sample_odom_f_ = -999.0;
  }

  void resetSideSamples() {
    side_samples_l_count_ = 0;
    side_samples_r_count_ = 0;
    last_sample_odom_l_ = -999.0;
    last_sample_odom_r_ = -999.0;
    resetFrontSamples();
  }

  void recordSideSamples(double odom_m) {
    /* Skip the first 0.10m after heading lock so motor launch twist does not seed fake tilt. */
    if (heading_lock_odom_ > -900.0 && (odom_m - heading_lock_odom_) < 0.10)
      return;
    /* Exclude ULTRA_RANGE_OPEN_M (1.00m) timeouts so open-space reads never feed snap/slope. */
    const double open_cap = (double)ULTRA_RANGE_OPEN_M - 0.05;
    const double max_dist = ((double)cfg_.wall_snap_max_m < open_cap) ? (double)cfg_.wall_snap_max_m : open_cap;
    auto recordOne = [&](double dist, UltraSideSample *buf, int &count, double &last_odom,
                         double window_m) {
      if (dist < cfg_.wall_snap_min_m || dist > max_dist)
        return;
      const double dodom = odom_m - last_odom;
      const bool changed = (count == 0) || (std::fabs(dist - buf[count - 1].dist) > 1e-4);
      if (count > 0 && !(dodom >= 0.02 && (changed || dodom >= 0.04)))
        return;
      if (count >= ULTRA_WALL_MAX_SAMPLES) {
        for (int i = 1; i < ULTRA_WALL_MAX_SAMPLES; ++i)
          buf[i - 1] = buf[i];
        count = ULTRA_WALL_MAX_SAMPLES - 1;
      }
      buf[count++] = {odom_m, dist};
      last_odom = odom_m;
      int keep_from = 0;
      while (keep_from < count && (odom_m - buf[keep_from].odom) > window_m)
        keep_from++;
      if (keep_from > 0) {
        for (int i = keep_from; i < count; ++i)
          buf[i - keep_from] = buf[i];
        count -= keep_from;
      }
    };
    recordOne(us_[US_LEFT], side_samples_l_, side_samples_l_count_, last_sample_odom_l_, 0.90);
    recordOne(us_[US_RIGHT], side_samples_r_, side_samples_r_count_, last_sample_odom_r_, 0.90);
    if (cfg_.wall_snap_front) {
      recordOne(us_[US_FRONT], front_samples_, front_samples_count_, last_sample_odom_f_, 0.40);
    }
  }
};

#endif /* ULTRA_MAPPER_CORE_H */
