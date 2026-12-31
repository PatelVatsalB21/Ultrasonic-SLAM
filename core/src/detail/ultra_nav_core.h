/* ultra_nav_core.h — the navigation state machine core (C++ internal), ported from
 * ultra_nav.hpp (docs/03, docs/18). Pure compute: consumes the 5 reduced sensor
 * distances + fused yaw + signed odom each tick and returns a drive command. No ROS,
 * no STL, no Arduino, and ZERO heap after begin (grid + Dijkstra/scan scratch over
 * caller buffers). Mirrors the UltraMapperCore extraction pattern.
 *
 * Map is INPUT here (the mapper's output): loadMapAscii() fills the grid; the user then
 * setPosition() (start cell + map yaw) -> setTarget() (point-to-point) or startFullScan()
 * (lawn-mower coverage). The FSM plans (8-dir turn-aware Dijkstra), turns, drives block
 * by block on the absolute pose lattice, and avoids surprise obstacles.
 *
 * Frame (differs from the mapper's UltraLattice — hence cellToOdom is inline here):
 *   grid +X = map_zero_yaw_            (East / column+)
 *   grid +Y = map_zero_yaw_ - 90deg    (South / row+, image-row-down)
 * The lattice is pinned by an anchor (a known cell <-> its odom pose), set by corner-align
 * or at position-set. The drift suite (corner-align, wall-snap, slip feed-forward, per-turn
 * skid comp, cross-track re-aim) is ported as the docs/13 baseline; drift_inject_* is not.
 *
 * DELIBERATE DEVIATION (mapper-precedent): the sim's enc_dist_ is a 2-D Euclidean distance
 * with resetEncBlock(false) overshoot-carry; here a scalar block-encoder (odom - nav_enc_ref_)
 * is snap-reset each block. In the shipped pose-anchored mode the block gate is poseRemainingTo
 * (absolute), so enc_dist is only the runaway safety bound + reverse/obstacle math — identical
 * for straight motion, without the COAST_BLOCK overtravel the pose gate already fixed.
 */
#ifndef ULTRA_NAV_CORE_H
#define ULTRA_NAV_CORE_H

#include "ultra_config.h"
#include "ultra_grid.h"
#include "ultra_pose.h"
#include "ultra_sensor.h"
#include "ultra_types.h"
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <utility>

#ifndef ULTRA_PI
#define ULTRA_PI 3.14159265358979323846
#define ULTRA_HALF_PI 1.57079632679489661923
#endif

#ifndef ULTRA_DRIVECMD_DEFINED
#define ULTRA_DRIVECMD_DEFINED
struct DriveCmd {
  double lin = 0.0;
  double ang = 0.0;
};
#endif

/* 8-directional movement: 0=E 1=NE 2=N 3=NW 4=W 5=SW 6=S 7=SE (matches NAV_DX/DY). */
static const int NAV8_DX[8] = {1, 1, 0, -1, -1, -1, 0, 1};
static const int NAV8_DY[8] = {0, -1, -1, -1, 0, 1, 1, 1};
/* Yaw per direction in the grid frame (added to map_zero_yaw_). Aligned with UltraLattice:
 * grid +Y (dy=+1, d=6) is map_zero_yaw_+90deg, and grid -Y (dy=-1, d=2) is -90deg. */
static const double NAV8_DIR_YAW[8] = {
    0.0,        -ULTRA_HALF_PI / 2.0,       -ULTRA_HALF_PI,  -3.0 * ULTRA_HALF_PI / 2.0,
    ULTRA_PI,    3.0 * ULTRA_HALF_PI / 2.0,  ULTRA_HALF_PI,   ULTRA_HALF_PI / 2.0};

enum class NavState {
  AWAITING_POSITION,
  CORNER_ALIGN,
  IDLE,
  PLANNING,
  TURNING,
  MOVING,
  OBSTACLE_DETECTED,
  REPLANNING,
  ARRIVED,
  FULL_SCAN_PLANNING,
  RETURNING_TO_BASE,
  STOPPED,
  PAUSED
};

class UltraNavCore {
public:
  /* Bind config + grid buffer (map_size x map_size max arena). The working map dims are set
   * by loadMapAscii(); until then the grid is a blank map_size square. */
  bool begin(const ultra_config_t &cfg, uint8_t *grid_buf, size_t grid_buflen) {
    cfg_ = cfg;
    map_size_ = cfg.map_size ? cfg.map_size : 64;
    grid_buf_ = grid_buf;
    grid_buflen_ = grid_buflen;
    if (!grid_.init(map_size_, map_size_, grid_buf, grid_buflen))
      return false;
    state_ = NavState::IDLE;
    hybrid_mode_ = false;
    hy_win_valid_ = false;
    hy_need_plan_ = false;
    hy_path_xy_ = nullptr;
    hy_path_cap_ = 0;
    hy_upd_head_ = hy_upd_tail_ = 0;
    yaw_corr_offset_ = 0.0;
    pause_requested_ = false;
    resume_state_ = NavState::IDLE;
    resetSideSamples();
    return true;
  }

  /* Hybrid Nav: car holds only a (2*win_r+1)^2 local sliding window + external path buffer.
   * Global map & Dijkstra / full-scan planning live in the browser/server. */
  bool beginHybrid(const ultra_config_t &cfg, uint16_t global_w, uint16_t global_h,
                   uint16_t win_r, uint8_t *win_buf, size_t win_buflen,
                   int32_t *ext_path_xy, int ext_path_cap) {
    if (!win_buf || !ext_path_xy || ext_path_cap < 2 || win_r == 0 || global_w == 0 || global_h == 0)
      return false;
    const uint16_t wsize = (uint16_t)(2 * win_r + 1);
    cfg_ = cfg;
    map_size_ = wsize;
    grid_buf_ = win_buf;
    grid_buflen_ = win_buflen;
    if (!grid_.init(wsize, wsize, win_buf, win_buflen))
      return false;
    hybrid_mode_ = true;
    global_w_ = global_w;
    global_h_ = global_h;
    win_r_ = win_r;
    win_size_ = wsize;
    win_cx_ = 0;
    win_cy_ = 0;
    win_x0_ = 0;
    win_y0_ = 0;
    hy_win_valid_ = false;
    hy_need_plan_ = false;
    hy_scan_done_ = false;
    hy_blocked_ = false;
    hy_path_xy_ = ext_path_xy;
    hy_path_cap_ = ext_path_cap;
    hy_upd_head_ = hy_upd_tail_ = 0;
    map_loaded_ = true;
    position_set_ = false;
    nav_anchor_set_ = false;
    active_ = false;
    nav_event_ = 0;
    path_len_ = 0;
    path_index_ = 0;
    yaw_corr_offset_ = 0.0;
    pause_requested_ = false;
    resume_state_ = NavState::AWAITING_POSITION;
    state_ = NavState::AWAITING_POSITION;
    resetSideSamples();
    return true;
  }

  bool isHybrid() const { return hybrid_mode_; }
  int globalW() const { return hybrid_mode_ ? (int)global_w_ : mw(); }
  int globalH() const { return hybrid_mode_ ? (int)global_h_ : mh(); }

  /* True when hybrid nav needs a fresh (2*win_r+1)^2 local window centered on (cx, cy). */
  bool needsHybridWindow(int &out_cx, int &out_cy, int &out_r) const {
    if (!hybrid_mode_ || !position_set_)
      return false;
    const int margin = (win_r_ > 2) ? (int)(win_r_ / 2) : 1;
    if (!hy_win_valid_ ||
        std::abs(car_x_ - win_cx_) > margin ||
        std::abs(car_y_ - win_cy_) > margin) {
      out_cx = car_x_;
      out_cy = car_y_;
      out_r = (int)win_r_;
      return true;
    }
    return false;
  }

  void setHybridWindow(int cx, int cy, int r, const uint8_t *cells) {
    if (!hybrid_mode_ || !cells || r != (int)win_r_)
      return;
    win_cx_ = cx;
    win_cy_ = cy;
    win_x0_ = cx - r;
    win_y0_ = cy - r;
    const int side = 2 * r + 1;
    for (int ly = 0; ly < side; ++ly)
      for (int lx = 0; lx < side; ++lx)
        grid_.set(lx, ly, cells[ly * side + lx]);
    hy_win_valid_ = true;
  }

  bool hybridNeedsPlan(int &out_mode, int &out_cx, int &out_cy, int &out_tx, int &out_ty) const {
    if (!hybrid_mode_ || !hy_need_plan_)
      return false;
    out_mode = nav_mode_;
    out_cx = car_x_;
    out_cy = car_y_;
    out_tx = target_x_;
    out_ty = target_y_;
    return true;
  }

  bool setHybridPath(const int32_t *xy_pairs, int count, int tx, int ty) {
    if (!hybrid_mode_ || !hy_path_xy_ || !xy_pairs || count < 2)
      return false;
    const int n = (count <= hy_path_cap_) ? count : hy_path_cap_;
    for (int i = 0; i < n * 2; ++i)
      hy_path_xy_[i] = xy_pairs[i];
    path_len_ = n;
    path_index_ = 1;
    target_x_ = tx;
    target_y_ = ty;
    hy_need_plan_ = false;
    hy_blocked_ = false;
    hy_scan_done_ = false;
    turn_complete_ = false;
    turn_stable_count_ = 0;
    scan_wait_ = 0;
    enc_reset_done_ = false;
    state_ = NavState::TURNING;
    return true;
  }

  void setHybridScanDone() {
    if (!hybrid_mode_) return;
    hy_need_plan_ = false;
    hy_scan_done_ = true;
    path_len_ = 0;
    nav_event_ = 1;
    state_ = NavState::IDLE;
    nav_mode_ = NAV_IDLE;
    active_ = false;
  }

  void setHybridBlocked() {
    if (!hybrid_mode_) return;
    hy_need_plan_ = false;
    hy_blocked_ = true;
    path_len_ = 0;
    nav_event_ = 2;
    state_ = NavState::IDLE;
    nav_mode_ = NAV_IDLE;
    active_ = false;
  }

  bool takeHybridCellUpdate(int &out_x, int &out_y, uint8_t &out_val) {
    if (hy_upd_head_ == hy_upd_tail_)
      return false;
    const HyUpd &u = hy_upds_[hy_upd_tail_ % HY_UPD_CAP];
    out_x = u.x;
    out_y = u.y;
    out_val = u.v;
    hy_upd_tail_++;
    return true;
  }

  /* Cooperative pause / breakpoint interface */
  void requestPause() {
    pause_requested_ = true;
    if (state_ == NavState::IDLE || state_ == NavState::ARRIVED ||
        state_ == NavState::AWAITING_POSITION || state_ == NavState::STOPPED) {
      resume_state_ = state_;
      state_ = NavState::PAUSED;
      pause_requested_ = false;
      logEvent("[NAV] Immediate pause in stationary state %d", (int)resume_state_);
    }
  }
  bool isPaused() const { return state_ == NavState::PAUSED; }
  bool isPauseRequested() const { return pause_requested_; }
  double mapYaw() const { return norm(current_yaw_ - map_zero_yaw_); }
  void cancelPauseRequest() { pause_requested_ = false; }
  void resume() {
    pause_requested_ = false;
    if (state_ == NavState::PAUSED) {
      logEvent("[NAV] Resuming from PAUSED -> %d", (int)resume_state_);
      state_ = resume_state_;
    }
  }

  void setLogCallback(void (*cb)(const char*)) { log_cb_ = cb; }
  void logEvent(const char* format, ...) const {
    if (!log_cb_) return;
    char buf[256];
    va_list args;
    va_start(args, format);
    vsnprintf(buf, sizeof(buf), format, args);
    va_end(args);
    log_cb_(buf);
  }

  /* Bytes of caller scratch for Dijkstra + full-scan over a map_size×map_size arena
   * (worst case; a loaded map is usually far smaller). N=ms², CAP=N*8. 4-byte-first layout:
   * dist[f,N*8] | heap_cost[f,CAP] | path[i32,N] | scan_wp[i32,N] | heap_id[i32,CAP] |
   * pdir[u8,N*8] | visited[u8,N]. */
  static constexpr size_t navScratchBytes(uint16_t map_size) {
    const size_t N = (size_t)map_size * map_size;
    const size_t CAP = N * 8;
    return N * 8 * sizeof(float)  /* dist    */ + CAP * sizeof(float)   /* heap_cost */ +
           N * sizeof(int32_t)    /* path    */ + N * sizeof(int32_t)   /* scan_wp   */ +
           CAP * sizeof(int32_t)  /* heap_id */ + N * 8 /* pdir */ + N /* visited */;
  }

  bool bindNavScratch(uint8_t *buf, size_t len) {
    if (!buf || len < navScratchBytes(map_size_))
      return false;
    const size_t N = (size_t)map_size_ * map_size_;
    const size_t CAP = N * 8;
    uint8_t *p = buf;
    auto take = [&](size_t bytes) { uint8_t *r = p; p += bytes; return r; };
    nd_dist_ = reinterpret_cast<float *>(take(N * 8 * sizeof(float)));
    nd_heap_cost_ = reinterpret_cast<float *>(take(CAP * sizeof(float)));
    nd_path_ = reinterpret_cast<int32_t *>(take(N * sizeof(int32_t)));
    nd_scan_wp_ = reinterpret_cast<int32_t *>(take(N * sizeof(int32_t)));
    nd_heap_id_ = reinterpret_cast<int32_t *>(take(CAP * sizeof(int32_t)));
    nd_pdir_ = take(N * 8);
    nd_visited_ = take(N);
    nd_cap_ = (int32_t)CAP;
    scratch_bound_ = true;
    return true;
  }

  void setConfig(const ultra_config_t &cfg) { cfg_ = cfg; }
  const ultra_config_t &config() const { return cfg_; }

  /* Parse a `?`/`.`/`#` map (rows separated by '\n'; whitespace/tokens both accepted) into
   * the grid. Cols/rows are inferred (must be <= map_size). Resets nav to AWAITING_POSITION.
   * Returns false if the map is empty or exceeds map_size. */
  bool loadMapAscii(const char *text) {
    if (!text)
      return false;
    /* first pass: dims */
    int cols = 0, rows = 0, cur = 0;
    for (const char *s = text; *s; ++s) {
      if (*s == '\n') {
        if (cur > 0) {
          if (cur > cols) cols = cur;
          rows++;
        }
        cur = 0;
      } else if (*s == '?' || *s == '.' || *s == '#') {
        cur++;
      }
    }
    if (cur > 0) { if (cur > cols) cols = cur; rows++; }
    if (cols <= 0 || rows <= 0 || cols > (int)map_size_ || rows > (int)map_size_)
      return false;
    /* re-init grid to the map dims over the same buffer; fill */
    if (!grid_.init((uint16_t)cols, (uint16_t)rows, grid_buf_, grid_buflen_))
      return false;
    int x = 0, y = 0;
    for (const char *s = text; *s && y < rows; ++s) {
      if (*s == '\n') { if (x > 0) { y++; x = 0; } continue; }
      uint8_t v;
      if (*s == '.') v = CELL_FREE;
      else if (*s == '#') v = CELL_WALL;
      else if (*s == '?') v = CELL_UNKNOWN;
      else continue;
      if (x < cols) grid_.set(x, y, v);
      x++;
    }
    map_loaded_ = true;
    position_set_ = false;
    nav_anchor_set_ = false;
    active_ = false;
    state_ = NavState::AWAITING_POSITION;
    return true;
  }

  /* Adopt an already-built occupancy grid (e.g. the mapper's just-finished map) as the nav
   * map. Trims to the bounding box of known (FREE/WALL) cells so nav works in compact coords
   * (mirrors the sim's trimMap). Returns false if the source has no known cells or won't fit.
   * Resets nav to AWAITING_POSITION. */
  bool loadFromGrid(const UltraGrid &src) {
    const int sw = src.width(), sh = src.height();
    int minx = sw, maxx = -1, miny = sh, maxy = -1;
    for (int y = 0; y < sh; ++y)
      for (int x = 0; x < sw; ++x)
        if (src.get(x, y) != CELL_UNKNOWN) {
          if (x < minx) minx = x;
          if (x > maxx) maxx = x;
          if (y < miny) miny = y;
          if (y > maxy) maxy = y;
        }
    if (maxx < 0)
      return false; /* nothing mapped */
    const int cols = maxx - minx + 1, rows = maxy - miny + 1;
    if (cols > (int)map_size_ || rows > (int)map_size_)
      return false;
    if (!grid_.init((uint16_t)cols, (uint16_t)rows, grid_buf_, grid_buflen_))
      return false;
    for (int y = 0; y < rows; ++y)
      for (int x = 0; x < cols; ++x)
        grid_.set(x, y, src.get(x + minx, y + miny));
    map_loaded_ = true;
    position_set_ = false;
    nav_anchor_set_ = false;
    active_ = false;
    nav_event_ = 0;
    state_ = NavState::AWAITING_POSITION;
    return true;
  }

  /* One-shot nav outcome for the UI (0 none, 1 arrived, 2 blocked/no-path). Cleared on read. */
  int takeEvent() {
    const int e = nav_event_;
    nav_event_ = 0;
    return e;
  }

  /* Set the car's start cell + the map's zero-yaw reference (map_yaw = the car's current
   * heading expressed in the map frame). Kicks off corner-align if enabled, else anchors at
   * the current pose. Must be called after loadMapAscii(). */
  bool setPosition(int px, int py, double map_yaw) {
    if (!map_loaded_ || !inBounds(px, py))
      return false;
    car_x_ = px;
    car_y_ = py;
    position_set_ = true;
    hy_win_valid_ = false;
    hy_need_plan_ = false;
    yaw_corr_offset_ = 0.0;
    nav_heading_integral_ = 0.0;
    resetSideSamples();
    map_zero_yaw_ = norm(current_yaw_ - map_yaw);
    if (cfg_.corner_align_enable && enc_valid_) {
      corner_cell_x_ = px;
      corner_cell_y_ = py;
      corner_phase_ = 0;
      active_ = true;
      state_ = NavState::CORNER_ALIGN;
    } else {
      if (cfg_.pose_anchored_blocks && enc_valid_) {
        anchor_cell_x_ = px;
        anchor_cell_y_ = py;
        anchor_odom_x_ = pose_.pose_x;
        anchor_odom_y_ = pose_.pose_y;
        nav_anchor_set_ = true;
      }
      state_ = NavState::IDLE;
    }
    return true;
  }

  /* Is (tx,ty) a legal point-to-point target right now? (in-bounds FREE, position set). */
  bool targetValid(int tx, int ty) const {
    if (!position_set_ || !inBounds(tx, ty))
      return false;
    if (hybrid_mode_)
      return !inWindowBounds(tx, ty) || cellGet(tx, ty) == CELL_FREE;
    return grid_.get(tx, ty) == CELL_FREE;
  }

  bool setTarget(int tx, int ty) {
    if (state_ == NavState::CORNER_ALIGN || !position_set_ || !inBounds(tx, ty))
      return false;
    if (hybrid_mode_) {
      if (inWindowBounds(tx, ty) && cellGet(tx, ty) != CELL_FREE)
        return false;
      target_x_ = tx;
      target_y_ = ty;
      nav_mode_ = NAV_P2P;
      active_ = true;
      path_len_ = 0;
      path_index_ = 0;
      hy_need_plan_ = true;
      hy_blocked_ = false;
      state_ = NavState::PLANNING;
      return true;
    }
    if (grid_.get(tx, ty) != CELL_FREE)
      return false;
    target_x_ = tx;
    target_y_ = ty;
    nav_mode_ = NAV_P2P;
    active_ = true;
    state_ = NavState::PLANNING;
    return true;
  }

  bool startFullScan() {
    if (state_ == NavState::CORNER_ALIGN || !position_set_)
      return false;
    nav_mode_ = NAV_FULL_SCAN;
    active_ = true;
    if (hybrid_mode_) {
      target_x_ = -1;
      target_y_ = -1;
      path_len_ = 0;
      path_index_ = 0;
      hy_need_plan_ = true;
      hy_scan_done_ = false;
      hy_blocked_ = false;
      state_ = NavState::FULL_SCAN_PLANNING;
      return true;
    }
    scan_start_row_ = car_y_;
    clearVisited();
    if (inBounds(car_x_, car_y_))
      setVisited(car_x_, car_y_);
    generateScanWaypoints();
    scan_wp_index_ = 0;
    while (scan_wp_index_ < scan_wp_n_ && isVisitedIdx(nd_scan_wp_[scan_wp_index_]))
      scan_wp_index_++;
    state_ = NavState::FULL_SCAN_PLANNING;
    return true;
  }

  void stop() {
    active_ = false;
    nav_mode_ = NAV_STOPPED;
    state_ = NavState::STOPPED;
    path_len_ = 0; /* drop the route overlay when navigation is halted */
  }

  /* accessors for the adapter / status */
  NavState state() const { return state_; }
  int cx() const { return car_x_; }
  int cy() const { return car_y_; }
  bool positionSet() const { return position_set_; }
  bool active() const { return active_; }
  int pathLen() const { return path_len_; }
  const UltraGrid &grid() const { return grid_; }
  bool arrived() const { return state_ == NavState::ARRIVED; }
  bool replanning() const { return state_ == NavState::REPLANNING; }

  /* introspection for the host harness (not used on device) */
  bool planForTest(int sx, int sy, int gx, int gy) {
    nav_mode_ = NAV_P2P;
    return dijkstraPath(sx, sy, gx, gy);
  }
  bool pathAt(int i, int &x, int &y) const {
    if (i < 0 || i >= path_len_) return false;
    x = px(i);
    y = py(i);
    return true;
  }

  /* One tick. us[] = reduced distances per ultra_sensor_id_t; yaw = fused heading (rad);
   * odom = signed forward metres. Returns the drive command. */
  DriveCmd step(const double us[US_COUNT], double yaw_rad, double odom_m) {
    current_yaw_ = norm(yaw_rad + yaw_corr_offset_);
    last_odom_m_ = odom_m;
    pose_.update(odom_m, current_yaw_);
    if (!enc_valid_ && pose_.encValid()) {
      enc_valid_ = true;
      nav_enc_ref_ = odom_m;
    }
    for (int i = 0; i < US_COUNT; ++i)
      us_[i] = us[i];

    if (!active_)
      return DriveCmd{0.0, 0.0};

    /* Reverse intercept (sim onTimer): drive straight back a measured distance, then resume. */
    if (reverse_active_)
      return stepReverse();

    if (state_ == NavState::MOVING && heading_locked_) {
      recordSideSamples(odom_m);
    }

    return stateMachineStep();
  }

private:
  enum NavMode { NAV_IDLE = 0, NAV_P2P, NAV_FULL_SCAN, NAV_STOPPED };

  /* ── sensor aliases (readability, matches the sim member names) ─────────────── */
  double front() const { return us_[US_FRONT]; }
  double frontLeft() const { return us_[US_FRONT_LEFT]; }
  double frontRight() const { return us_[US_FRONT_RIGHT]; }
  double leftD() const { return us_[US_LEFT]; }
  double rightD() const { return us_[US_RIGHT]; }

  double oneblockStraight() const { return cfg_.oneblock_dist_m; }
  double oneblockDiagonal() const { return cfg_.oneblock_dist_m * 1.41421356237; }

  /* ── grid helpers ───────────────────────────────────────────────────────────── */
  int mw() const { return (int)grid_.width(); }
  int mh() const { return (int)grid_.height(); }
  bool inBounds(int x, int y) const {
    return hybrid_mode_ ? (x >= 0 && x < (int)global_w_ && y >= 0 && y < (int)global_h_)
                        : (x >= 0 && x < mw() && y >= 0 && y < mh());
  }
  bool inWindowBounds(int gx, int gy) const {
    if (!hybrid_mode_) return inBounds(gx, gy);
    if (!hy_win_valid_) return false;
    const int lx = gx - win_x0_, ly = gy - win_y0_;
    return lx >= 0 && lx < (int)win_size_ && ly >= 0 && ly < (int)win_size_;
  }
  uint8_t cellGet(int gx, int gy) const {
    if (!hybrid_mode_) return grid_.get(gx, gy);
    if (!inBounds(gx, gy)) return CELL_WALL;
    if (!hy_win_valid_) return CELL_UNKNOWN;
    const int lx = gx - win_x0_, ly = gy - win_y0_;
    if (lx < 0 || lx >= (int)win_size_ || ly < 0 || ly >= (int)win_size_)
      return CELL_UNKNOWN;
    return grid_.get(lx, ly);
  }
  void cellSet(int gx, int gy, uint8_t v) {
    if (!hybrid_mode_) { grid_.set(gx, gy, v); return; }
    if (!hy_win_valid_) return;
    const int lx = gx - win_x0_, ly = gy - win_y0_;
    if (lx >= 0 && lx < (int)win_size_ && ly >= 0 && ly < (int)win_size_)
      grid_.set(lx, ly, v);
  }
  void pushHybridCellUpdate(int gx, int gy, uint8_t v) {
    if ((hy_upd_head_ - hy_upd_tail_) < HY_UPD_CAP) {
      hy_upds_[hy_upd_head_ % HY_UPD_CAP] = {gx, gy, v};
      hy_upd_head_++;
    }
  }

  /* ── full-scan visited byte-map (1 byte/cell over scratch) ──────────────────── */
  void clearVisited() {
    const int N = mw() * mh();
    for (int i = 0; i < N; ++i)
      nd_visited_[i] = 0;
  }
  void setVisited(int x, int y) { nd_visited_[y * mw() + x] = 1; }
  bool isVisited(int x, int y) const { return nd_visited_[y * mw() + x] != 0; }
  bool isVisitedIdx(int idx) const { return nd_visited_[idx] != 0; }

  /* ── angle math ─────────────────────────────────────────────────────────────── */
  static double norm(double a) {
    while (a > ULTRA_PI) a -= 2.0 * ULTRA_PI;
    while (a <= -ULTRA_PI) a += 2.0 * ULTRA_PI;
    return a;
  }

  int computeDirectionIndex(int fx, int fy, int tx, int ty) const {
    int dx = tx - fx, dy = ty - fy;
    dx = (dx > 0) ? 1 : (dx < 0 ? -1 : 0);
    dy = (dy > 0) ? 1 : (dy < 0 ? -1 : 0);
    for (int d = 0; d < 8; ++d)
      if (NAV8_DX[d] == dx && NAV8_DY[d] == dy)
        return d;
    return 0;
  }
  double computeHeading(int fx, int fy, int tx, int ty) const {
    return norm(map_zero_yaw_ + NAV8_DIR_YAW[computeDirectionIndex(fx, fy, tx, ty)]);
  }
  static bool isDiagonalMove(int fx, int fy, int tx, int ty) {
    return std::abs(tx - fx) == 1 && std::abs(ty - fy) == 1;
  }

  /* grid cell -> ideal odom pose (aligned with UltraLattice: grid +Y = map_zero_yaw_+90). */
  void cellToOdom(int cx, int cy, double &ox, double &oy) const {
    const double dgx = (cx - anchor_cell_x_) * oneblockStraight();
    const double dgy = (cy - anchor_cell_y_) * oneblockStraight();
    const double xax = map_zero_yaw_;
    const double yax = map_zero_yaw_ + ULTRA_HALF_PI;
    ox = anchor_odom_x_ + dgx * std::cos(xax) + dgy * std::cos(yax);
    oy = anchor_odom_y_ + dgx * std::sin(xax) + dgy * std::sin(yax);
  }
  double poseRemainingTo(int cx, int cy, double heading) const {
    double tx, ty;
    cellToOdom(cx, cy, tx, ty);
    return (tx - pose_.pose_x) * std::cos(heading) + (ty - pose_.pose_y) * std::sin(heading);
  }

  /* ── scalar block-encoder (see header deviation note) ───────────────────────── */
  double encDist() const { return enc_valid_ ? (last_odom_m_ - nav_enc_ref_) : 0.0; }
  void resetEncBlock(bool snap) {
    if (snap) {
      nav_enc_ref_ = last_odom_m_;
    } else {
      const double d = last_odom_m_ - nav_enc_ref_;
      const double target = is_diagonal_ ? oneblockDiagonal() : oneblockStraight();
      if (d >= target && d > 0.0)
        nav_enc_ref_ += target; /* carry overshoot into the next block */
      else
        nav_enc_ref_ = last_odom_m_;
    }
  }

  /* 3-zone proportional + creep turn with stability confirm (sim performImuTurn). Sets `ang`;
   * returns true once held within yaw_tolerance for turn_stable_ticks. Idempotent once done. */
  bool performImuTurn(double target, double &ang, bool driving_straight = false, bool use_integral = true) {
    if (driving_straight) {
      /* Continuous PI steering while driving straight so persistent chassis pull is cancelled.
       * Integrator persists across forward segments (reset on setPosition) and saturates at 75% of max_steer.
       * Reverse moves pass use_integral=false so reverse pull doesn't corrupt the forward trim. */
      const double err = norm(target - current_yaw_);
      const double max_steer = cfg_.turn_max_vel * 0.8; /* cap steering authority (mapper parity: 0.8) */
      if (use_integral) {
        const double ki = (cfg_.heading_ki > 0.0f) ? (double)cfg_.heading_ki : 0.0;
        const double int_limit = (ki > 1e-4) ? ((max_steer * 0.75) / ki) : 0.0;
        nav_heading_integral_ += err * 0.05;
        if (nav_heading_integral_ >  int_limit) nav_heading_integral_ =  int_limit;
        if (nav_heading_integral_ < -int_limit) nav_heading_integral_ = -int_limit;
        ang = cfg_.turn_kp * err + ki * nav_heading_integral_;
      } else {
        ang = cfg_.turn_kp * err;
      }
      if (ang > max_steer) ang = max_steer;
      if (ang < -max_steer) ang = -max_steer;
      return true;
    }

    if (turn_complete_) { ang = 0.0; return true; }

    /* Detect new turn */
    if (std::fabs(norm(target - last_nav_turn_target_)) > 0.01) {
      last_nav_turn_target_ = target;
      turn_stable_count_ = 0;
      nav_turn_overshot_ = false;
      const double init_err = norm(target - current_yaw_);
      nav_turn_initial_dir_ = (init_err > 0) ? 1 : -1;
      nav_turn_last_cmd_ = 0.0;
    }

    const double err = norm(target - current_yaw_);
    if (std::fabs(err) < cfg_.yaw_tolerance) {
      ang = 0.0;
      nav_turn_last_cmd_ = 0.0;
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
        turn_complete_ = true;
        nav_turn_overshot_ = false;
        nav_turn_initial_dir_ = 0;
        return true;
      }
      return false;
    }
    turn_stable_count_ = 0;
    const double sign = (err > 0) ? 1.0 : -1.0;

    /* Detect overshoot: error sign opposes initial turn direction */
    if (nav_turn_initial_dir_ != 0 && ((nav_turn_initial_dir_ > 0 && err < 0) || (nav_turn_initial_dir_ < 0 && err > 0))) {
      nav_turn_overshot_ = true;
    }

    /* Dynamic brake on direction reversal */
    if (nav_turn_last_cmd_ != 0.0 && ((nav_turn_last_cmd_ > 0 && sign < 0) || (nav_turn_last_cmd_ < 0 && sign > 0))) {
      ang = 0.0;
      nav_turn_last_cmd_ = 0.0;
      return false;
    }

    /* Overshoot recovery provision:
     * If robot overshoots target (e.g. by 10 degrees or up to ~20 deg / 0.35 rad),
     * recover back towards target using slow creep speed rather than aggressive high speed.
     * This reliably eliminates back-and-forth oscillations across the target angle. */
    const double overshoot_recovery_zone = (cfg_.turn_creep_zone > 0.35f) ? (double)cfg_.turn_creep_zone : 0.35;
    const bool in_creep = (std::fabs(err) <= cfg_.turn_creep_zone) || 
                          (nav_turn_overshot_ && std::fabs(err) <= overshoot_recovery_zone);

    if (!cfg_.use_proportional_turn) {
      ang = cfg_.turn_creep_vel * sign;
    } else if (in_creep) {
      ang = cfg_.turn_creep_vel * sign;
    } else {
      double c = std::fabs(err) * cfg_.turn_kp;
      if (c > cfg_.turn_max_vel) c = cfg_.turn_max_vel;
      ang = c * sign;
    }
    nav_turn_last_cmd_ = ang;
    return false;
  }

  /* ══════════════════════════════════════════════════════════════════════════════
   * 8-directional turn-aware Dijkstra (float costs, pre-allocated scratch + fixed heap).
   * Faithful to ultra_nav.hpp dijkstraPath: corner-cut reject, nav_inflate_cost (p2p only),
   * nav_inflate_no_diag hard rule, turn_penalty per direction change. Fills nd_path_[0..
   * path_len_) with linear cell indices (start..goal). Returns false if unreachable.
   * ────────────────────────────────────────────────────────────────────────────── */
  bool isWallAdjacent(int x, int y) const {
    for (int d = 0; d < 8; ++d) {
      const int ax = x + NAV8_DX[d], ay = y + NAV8_DY[d];
      if (!inBounds(ax, ay)) continue;
      if (grid_.get(ax, ay) == CELL_WALL) return true;
    }
    return false;
  }

  void heapPush(float c, int32_t id) {
    if (nd_heap_n_ >= nd_cap_) return;
    int i = nd_heap_n_++;
    nd_heap_cost_[i] = c;
    nd_heap_id_[i] = id;
    while (i > 0) {
      int par = (i - 1) / 2;
      if (nd_heap_cost_[par] <= nd_heap_cost_[i]) break;
      std::swap(nd_heap_cost_[par], nd_heap_cost_[i]);
      std::swap(nd_heap_id_[par], nd_heap_id_[i]);
      i = par;
    }
  }
  bool heapPop(float &c, int32_t &id) {
    if (nd_heap_n_ == 0) return false;
    c = nd_heap_cost_[0];
    id = nd_heap_id_[0];
    nd_heap_n_--;
    nd_heap_cost_[0] = nd_heap_cost_[nd_heap_n_];
    nd_heap_id_[0] = nd_heap_id_[nd_heap_n_];
    int i = 0;
    for (;;) {
      int l = 2 * i + 1, r = 2 * i + 2, m = i;
      if (l < nd_heap_n_ && nd_heap_cost_[l] < nd_heap_cost_[m]) m = l;
      if (r < nd_heap_n_ && nd_heap_cost_[r] < nd_heap_cost_[m]) m = r;
      if (m == i) break;
      std::swap(nd_heap_cost_[m], nd_heap_cost_[i]);
      std::swap(nd_heap_id_[m], nd_heap_id_[i]);
      i = m;
    }
    return true;
  }

  /* True if a diagonal step d from (x,y) is blocked by corner-cutting or the no-diag rule. */
  bool diagBlocked(int x, int y, int nx, int ny, int d) const {
    if (NAV8_DX[d] == 0 || NAV8_DY[d] == 0)
      return false; /* cardinal */
    if (grid_.get(x + NAV8_DX[d], y) == CELL_WALL ||
        grid_.get(x, y + NAV8_DY[d]) == CELL_WALL)
      return true;
    if (cfg_.nav_inflate_no_diag && (isWallAdjacent(x, y) || isWallAdjacent(nx, ny)))
      return true;
    return false;
  }

  bool dijkstraPath(int sx, int sy, int gx, int gy) {
    path_len_ = 0;
    if (!inBounds(sx, sy) || !inBounds(gx, gy)) return false;
    if (grid_.get(gx, gy) == CELL_WALL) return false;
    const int w = mw(), h = mh(), N = w * h;
    const int sidx = sy * w + sx, gidx = gy * w + gx;
    if (sidx == gidx) { nd_path_[path_len_++] = sidx; return true; }

    const bool inflate_cost = (nav_mode_ != NAV_FULL_SCAN);
    for (int i = 0; i < N * 8; ++i) { nd_dist_[i] = 1e30f; nd_pdir_[i] = 255; }
    nd_heap_n_ = 0;
    const float pen = (float)cfg_.turn_penalty;

    /* seed: all 8 directions out of start (no turn cost for the first move) */
    for (int d = 0; d < 8; ++d) {
      const int nx = sx + NAV8_DX[d], ny = sy + NAV8_DY[d];
      if (!inBounds(nx, ny)) continue;
      const uint8_t v = grid_.get(nx, ny);
      if (v == CELL_WALL || v == CELL_UNKNOWN) continue;
      if (diagBlocked(sx, sy, nx, ny, d)) continue;
      float mc = (NAV8_DX[d] != 0 && NAV8_DY[d] != 0) ? 1.414f : 1.0f;
      if (inflate_cost && isWallAdjacent(nx, ny)) mc += (float)cfg_.nav_inflate_cost;
      const int st = (ny * w + nx) * 8 + d;
      if (mc < nd_dist_[st]) {
        nd_dist_[st] = mc;
        nd_pdir_[st] = (uint8_t)d; /* predecessor is start (loop stops at sidx) */
        heapPush(mc, st);
      }
    }

    int found_dir = -1;
    float pc; int32_t pid;
    while (heapPop(pc, pid)) {
      const int cd = pid & 7, ci = pid >> 3;
      if (pc > nd_dist_[pid]) continue; /* stale */
      if (ci == gidx) { found_dir = cd; break; }
      const int cx = ci % w, cy = ci / w;
      for (int d = 0; d < 8; ++d) {
        const int nx = cx + NAV8_DX[d], ny = cy + NAV8_DY[d];
        if (!inBounds(nx, ny)) continue;
        const uint8_t v = grid_.get(nx, ny);
        if (v == CELL_WALL || v == CELL_UNKNOWN) continue;
        if (diagBlocked(cx, cy, nx, ny, d)) continue;
        float mc = (NAV8_DX[d] != 0 && NAV8_DY[d] != 0) ? 1.414f : 1.0f;
        if (inflate_cost && isWallAdjacent(nx, ny)) mc += (float)cfg_.nav_inflate_cost;
        const float tc = (d != cd) ? pen : 0.0f;
        const float nc = pc + mc + tc;
        const int st = (ny * w + nx) * 8 + d;
        if (nc < nd_dist_[st]) {
          nd_dist_[st] = nc;
          nd_pdir_[st] = (uint8_t)cd;
          heapPush(nc, st);
        }
      }
    }
    if (found_dir < 0) return false;

    /* reconstruct goal..start into the top of nd_path_, then move to the front */
    int tmp_n = 0, idx = gidx, d = found_dir;
    while (idx != sidx) {
      nd_path_[N - 1 - tmp_n] = idx;
      tmp_n++;
      const uint8_t pd = nd_pdir_[idx * 8 + d];
      const int cx = idx % w, cy = idx / w;
      idx = (cy - NAV8_DY[d]) * w + (cx - NAV8_DX[d]);
      d = pd;
      if (tmp_n >= N) return false; /* guard */
    }
    nd_path_[N - 1 - tmp_n] = sidx;
    tmp_n++;
    for (int i = 0; i < tmp_n; ++i)
      nd_path_[i] = nd_path_[N - tmp_n + i];
    path_len_ = tmp_n;
    return true;
  }

  int px(int i) const { return hybrid_mode_ ? (int)hy_path_xy_[2 * i] : (nd_path_[i] % mw()); }
  int py(int i) const { return hybrid_mode_ ? (int)hy_path_xy_[2 * i + 1] : (nd_path_[i] / mw()); }

  /* ══════════════════════════════════════════════════════════════════════════════
   * Full-scan lawn-mower waypoint generation (zero-heap; faithful to generateScanWaypoints).
   * Emits into nd_scan_wp_[0..scan_wp_n_): start row split into right/left of the car, then
   * remaining non-empty rows nearest-to-start-row first (above/below interleaved), each swept
   * in the alternating direction. Rows are naturally increasing-y, so no sort is needed.
   * ────────────────────────────────────────────────────────────────────────────── */
  bool rowHasFree(int r) const {
    for (int x = 0; x < mw(); ++x)
      if (grid_.get(x, r) == CELL_FREE) return true;
    return false;
  }
  void wpPush(int x, int y) {
    if (scan_wp_n_ < mw() * mh())
      nd_scan_wp_[scan_wp_n_++] = y * mw() + x;
  }
  void generateScanWaypoints() {
    scan_wp_n_ = 0;
    const int w = mw(), h = mh();
    /* start row = first non-empty row >= scan_start_row_ */
    int start_row = -1;
    for (int r = 0; r < h; ++r)
      if (r >= scan_start_row_ && rowHasFree(r)) { start_row = r; break; }
    if (start_row < 0) return;

    int leftmost = w, rightmost = -1;
    for (int x = 0; x < w; ++x)
      if (grid_.get(x, start_row) == CELL_FREE) {
        if (x < leftmost) leftmost = x;
        if (x > rightmost) rightmost = x;
      }
    const bool first_sweep_right = (car_x_ - leftmost) <= (rightmost - car_x_);

    /* first row: right group (x>car, increasing) and left group (x<car, decreasing) */
    if (first_sweep_right) {
      for (int x = car_x_ + 1; x < w; ++x) if (grid_.get(x, start_row) == CELL_FREE) wpPush(x, start_row);
      for (int x = car_x_ - 1; x >= 0; --x) if (grid_.get(x, start_row) == CELL_FREE) wpPush(x, start_row);
    } else {
      for (int x = car_x_ - 1; x >= 0; --x) if (grid_.get(x, start_row) == CELL_FREE) wpPush(x, start_row);
      for (int x = car_x_ + 1; x < w; ++x) if (grid_.get(x, start_row) == CELL_FREE) wpPush(x, start_row);
    }

    /* remaining rows: nearest to scan_start_row_ first, alternating above/below (tie->above) */
    bool sweep_right = !first_sweep_right;
    int a = start_row - 1, b = start_row + 1;
    for (;;) {
      while (a >= 0 && !rowHasFree(a)) a--;
      while (b < h && !rowHasFree(b)) b++;
      const bool haveA = (a >= 0), haveB = (b < h);
      if (!haveA && !haveB) break;
      int chosen;
      if (haveA && haveB) {
        const int da = std::abs(a - scan_start_row_), db = std::abs(b - scan_start_row_);
        chosen = (da <= db) ? a-- : b++;
      } else if (haveA) {
        chosen = a--;
      } else {
        chosen = b++;
      }
      if (sweep_right)
        for (int x = 0; x < w; ++x) { if (grid_.get(x, chosen) == CELL_FREE) wpPush(x, chosen); }
      else
        for (int x = w - 1; x >= 0; --x) { if (grid_.get(x, chosen) == CELL_FREE) wpPush(x, chosen); }
      sweep_right = !sweep_right;
    }
  }

  /* ══════════════════════════════════════════════════════════════════════════════
   * Dynamic obstacle handling — attemptSensorEscape (faithful): cross-check the live
   * front/left/right sensors against the planned grid; a planned-WALL cell that reads clear
   * is overridden FREE and the path replanned. Diagonal sensors guard corner false-positives.
   * ────────────────────────────────────────────────────────────────────────────── */
  bool attemptSensorEscape() {
    int fwd_dir = 0; double min_ang = 1e9;
    for (int d = 0; d < 8; ++d) {
      const double ang = std::fabs(norm(current_yaw_ - (map_zero_yaw_ + NAV8_DIR_YAW[d])));
      if (ang < min_ang) { min_ang = ang; fwd_dir = d; }
    }
    /* NAV8 increments CW (+2 = -90deg right, +6 = +90deg left). */
    const int left_dir = (fwd_dir + 6) % 8, right_dir = (fwd_dir + 2) % 8;

    const double diag_hard = cfg_.min_safe_dist_front * 0.5;
    const bool right_corner = frontRight() <= cfg_.min_safe_dist_front && rightD() >= frontRight() * 3.0;
    const bool left_corner = frontLeft() <= cfg_.min_safe_dist_front && leftD() >= frontLeft() * 3.0;
    const bool diag_emerg = frontRight() <= diag_hard || frontLeft() <= diag_hard;
    const bool fwd_diag_blocked = right_corner || left_corner || diag_emerg;
    const double eff_fwd = fwd_diag_blocked ? 0.0 : front();

    const double chk_dist[3] = {eff_fwd, leftD(), rightD()};
    const int chk_dir[3] = {fwd_dir, left_dir, right_dir};

    int ov[3][2]; int ov_n = 0;
    for (int i = 0; i < 3; ++i) {
      if (chk_dist[i] < oneblockStraight() * 1.5) continue;
      const int nx = car_x_ + NAV8_DX[chk_dir[i]], ny = car_y_ + NAV8_DY[chk_dir[i]];
      if (!inBounds(nx, ny)) continue;
      if (grid_.get(nx, ny) == CELL_WALL) {
        grid_.set(nx, ny, CELL_FREE);
        ov[ov_n][0] = nx; ov[ov_n][1] = ny; ov_n++;
      }
    }
    if (ov_n == 0) return false;

    if (nav_mode_ == NAV_FULL_SCAN) {
      wpPush(target_x_, target_y_); /* defer the unreachable target to end of scan */
      target_x_ = ov[0][0]; target_y_ = ov[0][1];
    }
    if (dijkstraPath(car_x_, car_y_, target_x_, target_y_)) {
      return true; /* keep the overrides FREE for the session */
    }
    for (int i = 0; i < ov_n; ++i)
      grid_.set(ov[i][0], ov[i][1], CELL_WALL); /* revert — didn't help */
    return false;
  }

  /* ══════════════════════════════════════════════════════════════════════════════
   * Corner-align boot calibration (analytic wall-anchor) — faithful port of runCornerAlign
   * / findStartCornerWalls / computeAnalyticAnchor. Face each wall of the start corner,
   * average the front range, then set a wall-accurate grid<->odom anchor.
   * ────────────────────────────────────────────────────────────────────────────── */
  static constexpr int NCARD[4] = {0, 2, 4, 6}; /* E N W S direction indices */
  int findStartCornerWalls() {
    corner_walls_n_ = 0;
    for (int i = 0; i < 4; ++i) {
      const int d = NCARD[i];
      const int nx = corner_cell_x_ + NAV8_DX[d], ny = corner_cell_y_ + NAV8_DY[d];
      if (!inBounds(nx, ny) || cellGet(nx, ny) == CELL_WALL)
        corner_walls_[corner_walls_n_++] = d;
    }
    return corner_walls_n_;
  }
  void computeAnalyticAnchor() {
    const double psi = map_zero_yaw_;
    auto uOf = [psi](int d, double &ux, double &uy) {
      const double y = psi + NAV8_DIR_YAW[d]; ux = std::cos(y); uy = std::sin(y);
    };
    const double mount = cfg_.corner_align_front_mount_m;
    const double conv = cfg_.corner_align_wall_conv_m;
    int bi = -1;
    if (corner_meas_n_ == 0) {
      anchor_odom_x_ = pose_.pose_x;
      anchor_odom_y_ = pose_.pose_y;
    } else {
      double uax, uay; uOf(corner_meas_[0].dir, uax, uay);
      const double sa = (corner_meas_[0].ox * uax + corner_meas_[0].oy * uay) +
                        (mount + corner_meas_[0].fd - conv);
      for (int i = 1; i < corner_meas_n_; ++i) {
        double ubx, uby; uOf(corner_meas_[i].dir, ubx, uby);
        if (std::fabs(uax * ubx + uay * uby) < 0.2) { bi = i; break; }
      }
      double cx, cy;
      if (bi >= 0) {
        double ubx, uby; uOf(corner_meas_[bi].dir, ubx, uby);
        const double sb = (corner_meas_[bi].ox * ubx + corner_meas_[bi].oy * uby) +
                          (mount + corner_meas_[bi].fd - conv);
        cx = sa * uax + sb * ubx;
        cy = sa * uay + sb * uby;
      } else {
        const double upx = -uay, upy = uax;
        const double sp = pose_.pose_x * upx + pose_.pose_y * upy;
        cx = sa * uax + sp * upx;
        cy = sa * uay + sp * upy;
      }
      anchor_odom_x_ = cx;
      anchor_odom_y_ = cy;
    }
    anchor_cell_x_ = corner_cell_x_;
    anchor_cell_y_ = corner_cell_y_;
    nav_anchor_set_ = true;
    logEvent("[CORNER_ALIGN] origin anchor=(%.3f, %.3f) from %d walls (bi=%d)",
             anchor_odom_x_, anchor_odom_y_, corner_meas_n_, bi);
  }
  DriveCmd runCornerAlign() {
    if (hybrid_mode_ && !hy_win_valid_) {
      return DriveCmd{0.0, 0.0}; /* wait for initial local window before corner-align */
    }
    switch (corner_phase_) {
    case 0:
      corner_return_yaw_ = current_yaw_;
      corner_meas_n_ = 0;
      if (findStartCornerWalls() == 0) {
        computeAnalyticAnchor();
        finishCornerAlign();
        return DriveCmd{0.0, 0.0};
      }
      corner_wall_idx_ = 0;
      turn_complete_ = false;
      turn_stable_count_ = 0;
      corner_phase_ = 1;
      return DriveCmd{0.0, 0.0};
    case 1: {
      if (corner_wall_idx_ >= corner_walls_n_) {
        turn_complete_ = false;
        turn_stable_count_ = 0;
        corner_phase_ = 3;
        return DriveCmd{0.0, 0.0};
      }
      const int d = corner_walls_[corner_wall_idx_];
      const double yaw_face = norm(map_zero_yaw_ + NAV8_DIR_YAW[d]);
      double ang;
      if (performImuTurn(yaw_face, ang)) {
        corner_settle_count_ = 0;
        corner_sample_count_ = 0;
        corner_phase_ = 2;
        return DriveCmd{0.0, 0.0};
      }
      return DriveCmd{0.0, ang};
    }
    case 2:
      if (corner_sample_count_ < MAX_CORNER_SAMPLES) {
        corner_front_samples_[corner_sample_count_++] = front();
      }
      corner_settle_count_++;
      if (corner_settle_count_ >= (int)cfg_.corner_align_settle_ticks) {
        const double fd = ultraMedianValidRange(corner_front_samples_, corner_sample_count_);
        const int d = corner_walls_[corner_wall_idx_];
        if (fd < cfg_.corner_detect_m && corner_meas_n_ < 4) {
          corner_meas_[corner_meas_n_].dir = d;
          corner_meas_[corner_meas_n_].fd = fd;
          corner_meas_[corner_meas_n_].ox = pose_.pose_x;
          corner_meas_[corner_meas_n_].oy = pose_.pose_y;
          corner_meas_n_++;
          logEvent("[CORNER_ALIGN] wall dir=%d fd=%.3fm (median of %d)",
                   d, fd, corner_sample_count_);
        }
        corner_wall_idx_++;
        turn_complete_ = false;
        turn_stable_count_ = 0;
        corner_phase_ = 1;
      }
      return DriveCmd{0.0, 0.0};
    case 3: {
      double ang;
      if (performImuTurn(corner_return_yaw_, ang)) corner_phase_ = 4;
      else return DriveCmd{0.0, ang};
      return DriveCmd{0.0, 0.0};
    }
    default: /* case 4 */
      computeAnalyticAnchor();
      finishCornerAlign();
      return DriveCmd{0.0, 0.0};
    }
  }
  void finishCornerAlign() {
    car_x_ = corner_cell_x_;
    car_y_ = corner_cell_y_;
    active_ = false; /* setTarget/startFullScan re-arms */
    state_ = NavState::IDLE;
  }

  /* ══════════════════════════════════════════════════════════════════════════════
   * Run-time wall-snap + systematic-slip feed-forward (docs/13). Faithful to tryWallSnap /
   * applySlipFeedforward: at a cardinal block boundary, nudge the anchor toward a KNOWN wall
   * (cross-track from the nearer side wall, along-track from the front, opt-in), learn the
   * per-block body-left slip, and replay it in open space. No-op without real/injected drift.
   * ────────────────────────────────────────────────────────────────────────────── */
  bool predictWallFace(int fx, int fy, int dl, int max_cells, double &pred, int &wx, int &wy) const {
    int cx = fx, cy = fy;
    for (int k = 1; k <= max_cells; ++k) {
      cx += NAV8_DX[dl]; cy += NAV8_DY[dl];
      if (!inBounds(cx, cy) || cellGet(cx, cy) == CELL_WALL) {
        wx = cx; wy = cy;
        pred = (k - 1) * oneblockStraight() + cfg_.corner_align_wall_conv_m;
        return true;
      }
      if (cellGet(cx, cy) != CELL_FREE) return false; /* UNKNOWN between -> uncertain */
    }
    return false;
  }
  void applySlipFeedforward(int d_drive) {
    if (!cfg_.slip_ff_enable || slip_samples_ < (int)cfg_.slip_min_samples) return;
    const int dl = (d_drive + 6) % 8; /* body left (+90deg CCW in NAV8) */
    const double yl = map_zero_yaw_ + NAV8_DIR_YAW[dl];
    double corr = cfg_.slip_ff_k * slip_bodyleft_per_m_ * oneblockStraight();
    const double mx = cfg_.slip_ff_max_corr_cells * oneblockStraight();
    if (corr > mx) corr = mx; else if (corr < -mx) corr = -mx;
    if (std::fabs(corr) < 1e-6) return;
    anchor_odom_x_ += corr * std::cos(yl);
    anchor_odom_y_ += corr * std::sin(yl);
  }
  void tryWallSnap() {
    if ((!cfg_.wall_snap_enable && !cfg_.wall_snap_hard_mode) || !nav_anchor_set_ || is_diagonal_) return;
    int d_drive = -1;
    const int card[4] = {0, 2, 4, 6};
    for (int i = 0; i < 4; ++i)
      if (std::fabs(norm(map_zero_yaw_ + NAV8_DIR_YAW[card[i]] - target_yaw_)) < 0.2) {
        d_drive = card[i]; break;
      }
    if (d_drive < 0) return;

    const int max_cells = (int)(cfg_.wall_snap_max_m / oneblockStraight()) + 1;
    /* NAV8 increments CW: +6 (-2 mod 8) is +90deg CCW (left), +2 is -90deg CW (right). */
    const int dl_left = (d_drive + 6) % 8, dl_right = (d_drive + 2) % 8;
    double med_l = 0.0, med_r = 0.0, med_f = 0.0;
    const double block_lookback = oneblockStraight() * 1.35;
    const bool lok = ultraStableWallSample(side_samples_l_, side_samples_l_count_, last_odom_m_, block_lookback, med_l) &&
                     med_l >= cfg_.wall_snap_min_m && med_l <= cfg_.wall_snap_max_m;
    const bool rok = ultraStableWallSample(side_samples_r_, side_samples_r_count_, last_odom_m_, block_lookback, med_r) &&
                     med_r >= cfg_.wall_snap_min_m && med_r <= cfg_.wall_snap_max_m;
    const bool fok = cfg_.wall_snap_front &&
                     ultraStableWallSample(front_samples_, front_samples_count_, last_odom_m_, block_lookback, med_f) &&
                     med_f >= cfg_.wall_snap_min_m && med_f <= cfg_.wall_snap_max_m;

    if (cfg_.wall_snap_enable) {
      double cx_od, cy_od; cellToOdom(car_x_, car_y_, cx_od, cy_od);
      slip_cross_fired_this_block_ = false;

      auto attempt = [&](int dl, double r, double mount, int cross_sign) {
        if (r < cfg_.wall_snap_min_m || r > cfg_.wall_snap_max_m) return;
        double pred; int wx, wy;
        if (!predictWallFace(car_x_, car_y_, dl, max_cells, pred, wx, wy)) return;
        const double ux = std::cos(map_zero_yaw_ + NAV8_DIR_YAW[dl]);
        const double uy = std::sin(map_zero_yaw_ + NAV8_DIR_YAW[dl]);
        const double measured = (pose_.pose_x * ux + pose_.pose_y * uy) + mount + r;
        const double predicted = (cx_od * ux + cy_od * uy) + pred;
        const double e = measured - predicted;
        if (std::fabs(e) > cfg_.wall_snap_gate_m) {
          logEvent("[WALL_SNAP] dir=%d r=%.3fm e=%.4fm > gate=%.4fm rejected",
                   dl, r, e, cfg_.wall_snap_gate_m);
          return;
        }
        /* Ignore 1cm HC-SR04 quantization jitter (< 1.5 cm) so minor noise does not trigger reaims. */
        constexpr double kWallSnapDeadbandM = 0.015;
        double corr = 0.0;
        if (std::fabs(e) >= kWallSnapDeadbandM) {
          corr = cfg_.wall_snap_k * e;
          const double mx = cfg_.wall_snap_max_corr_cells * oneblockStraight();
          if (corr > mx) corr = mx; else if (corr < -mx) corr = -mx;
          anchor_odom_x_ += corr * ux;
          anchor_odom_y_ += corr * uy;
          logEvent("[WALL_SNAP] dir=%d r=%.3fm e=%.4fm corr=%.4fm cross=%+d",
                   dl, r, e, corr, cross_sign);
        }
        if (cross_sign != 0) {
          const double rate = (cross_sign * corr) / oneblockStraight();
          if (blocks_since_turn_ >= (int)cfg_.slip_skip_after_turn &&
              std::fabs(rate) <= cfg_.slip_max_per_m) {
            if (slip_samples_ == 0) slip_bodyleft_per_m_ = rate;
            else slip_bodyleft_per_m_ = (1.0 - cfg_.slip_ewma_alpha) * slip_bodyleft_per_m_ +
                                        cfg_.slip_ewma_alpha * rate;
            slip_samples_++;
          }
          slip_cross_fired_this_block_ = true;
        }
      };

      if (lok && (!rok || med_l <= med_r))
        attempt(dl_left, med_l, cfg_.wall_snap_side_mount_m, +1);
      else if (rok)
        attempt(dl_right, med_r, cfg_.wall_snap_side_mount_m, -1);

      if (fok)
        attempt(d_drive, med_f, cfg_.corner_align_front_mount_m, 0);

      if (!slip_cross_fired_this_block_)
        applySlipFeedforward(d_drive);
    }

    if (cfg_.wall_snap_hard_mode) {
      applyHardHeadingSquaring(d_drive, max_cells, dl_left, dl_right);
    }
  }

  /* Hard mode: Ultrasonic corridor heading squaring from multi-sample side sensor slope.
   * Ported from UltraMapperCore::applyHardHeadingSquaring (docs/13): rolling multi-block
   * sample window (span >= 0.50m, n >= 6), median outlier rejection, trailing contiguous
   * segment check, linear-fit RMS gate (<= 2.5cm), 1.5 deg deadband, and map-wall verify. */
  void applyHardHeadingSquaring(int d_drive, int max_cells, int dl_left, int dl_right) {
    (void)d_drive;
    if (!cfg_.wall_snap_hard_mode || is_diagonal_)
      return;

    auto fitSlope = [&](const UltraSideSample* samples, int n) -> double {
      /* Returns sentinel (>=900) on failure. Require >= 6 samples spanning >= 0.50m (~2 blocks). */
      if (n < 6) return 999.0;
      if ((last_odom_m_ - samples[n - 1].odom) > 0.25) return 999.0;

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

      /* Use trailing contiguous segment among inliers (breaks on doorway/corner step > 0.08m). */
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

      double sse = 0.0;
      for (int i = start_idx; i < ni; ++i) {
        const double err_d = inliers[i].dist - (md + slope * (inliers[i].odom - mx));
        sse += err_d * err_d;
      }
      if (std::sqrt(sse / m) > 0.025) return 999.0;
      return slope;
    };

    double tilt_sum = 0.0;
    int tilt_count = 0;
    bool left_valid = false, right_valid = false;

    if (side_samples_l_count_ >= 6) {
      double pred; int wx, wy;
      if (predictWallFace(car_x_, car_y_, dl_left, max_cells, pred, wx, wy)) {
        const double slope = fitSlope(side_samples_l_, side_samples_l_count_);
        if (slope < 900.0) {
          left_valid = true;
          tilt_sum += -std::atan(slope);  /* left wall: approaching = CCW tilt = +yaw */
          tilt_count++;
        }
      }
    }
    if (side_samples_r_count_ >= 6) {
      double pred; int wx, wy;
      if (predictWallFace(car_x_, car_y_, dl_right, max_cells, pred, wx, wy)) {
        const double slope = fitSlope(side_samples_r_, side_samples_r_count_);
        if (slope < 900.0) {
          right_valid = true;
          tilt_sum += std::atan(slope);   /* right wall: approaching = CW tilt = -yaw */
          tilt_count++;
        }
      }
    }

    if (tilt_count == 0)
      return;

    const double meas_tilt = tilt_sum / tilt_count;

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
      resetSideSamples();
    }
    logEvent("[WALL_SNAP_HARD] walls=%s%s n_walls=%d tilt=%.2fdeg corr=%.2fdeg offset=%.2fdeg",
             left_valid ? "L" : "", right_valid ? "R" : "", tilt_count,
             meas_tilt * 180.0 / ULTRA_PI, corr * 180.0 / ULTRA_PI,
             yaw_corr_offset_ * 180.0 / ULTRA_PI);
  }

  /* ── reverse intercept (sim onTimer reverse_active_ block) ──────────────────── */
  DriveCmd stepReverse() {
    if (reverse_enc_armed_) {
      reverse_ref_x_ = pose_.pose_x;
      reverse_ref_y_ = pose_.pose_y;
      reverse_ref_yaw_ = current_yaw_;
      reverse_enc_armed_ = false;
    }
    const double dx = pose_.pose_x - reverse_ref_x_, dy = pose_.pose_y - reverse_ref_y_;
    const double backward = -(dx * std::cos(reverse_ref_yaw_) + dy * std::sin(reverse_ref_yaw_));
    double stop_at = reverse_dist_m_ - cfg_.reverse_brake_margin_m;
    if (stop_at < 0.0) stop_at = 0.0;
    if (backward >= stop_at) {
      reverse_active_ = false;
      resetEncBlock(true);
      return DriveCmd{0.0, 0.0};
    }
    double fwd_ang = 0.0;
    performImuTurn(target_yaw_, fwd_ang, true, false); /* reverse: P-only, don't corrupt forward trim */
    return DriveCmd{-cfg_.speed_mps, fwd_ang};
  }

  bool checkPauseRequest(NavState next_state) {
    if (pause_requested_) {
      pause_requested_ = false;
      resume_state_ = next_state;
      state_ = NavState::PAUSED;
      logEvent("[NAV] Safe breakpoint reached: entering PAUSED (resume_state=%d)", (int)resume_state_);
      return true;
    }
    return false;
  }

  /* ══════════════════════════════════════════════════════════════════════════════
   * The FSM. One state advanced per tick; returns the drive command. Ported from
   * ultra_nav.hpp stateMachineStep with ROS/file logging stripped (docs/18 §1).
   * ────────────────────────────────────────────────────────────────────────────── */
  DriveCmd stateMachineStep() {
    prev_state_ = state_;
    switch (state_) {
    case NavState::AWAITING_POSITION:
    case NavState::IDLE:
    case NavState::STOPPED:
    case NavState::PAUSED:
      return DriveCmd{0.0, 0.0};

    case NavState::CORNER_ALIGN:
      return runCornerAlign();

    case NavState::PLANNING:
      return statePlanning();

    case NavState::TURNING:
      return stateTurning();

    case NavState::MOVING:
      return stateMoving();

    case NavState::OBSTACLE_DETECTED:
      return stateObstacleDetected();

    case NavState::REPLANNING:
      return stateReplanning();

    case NavState::ARRIVED:
      return stateArrived();

    case NavState::FULL_SCAN_PLANNING:
      return stateFullScanPlanning();

    case NavState::RETURNING_TO_BASE:
      return stateReturningToBase();
    }
    return DriveCmd{0.0, 0.0};
  }

  DriveCmd statePlanning() {
    if (hybrid_mode_) {
      if (path_len_ > 1) {
        hy_need_plan_ = false;
        path_index_ = 1;
        state_ = NavState::TURNING;
        turn_complete_ = false;
        turn_stable_count_ = 0;
        scan_wait_ = 0;
        scan_wait_log_count_ = 0;
        enc_reset_done_ = false;
        return DriveCmd{0.0, 0.0};
      }
      hy_need_plan_ = true;
      return DriveCmd{0.0, 0.0};
    }
    if (!dijkstraPath(car_x_, car_y_, target_x_, target_y_)) {
      if (!attemptSensorEscape()) {
        if (nav_mode_ == NAV_FULL_SCAN) {
          state_ = NavState::FULL_SCAN_PLANNING;
        } else {
          nav_event_ = 2; /* no path to target -> blocked */
          state_ = NavState::IDLE;
          nav_mode_ = NAV_IDLE;
        }
        return DriveCmd{0.0, 0.0};
      }
    }
    path_index_ = 1; /* index 0 is current cell */
    state_ = NavState::TURNING;
    turn_complete_ = false;
    turn_stable_count_ = 0;
    scan_wait_ = 0;
    scan_wait_log_count_ = 0;
    enc_reset_done_ = false;
    return DriveCmd{0.0, 0.0};
  }

  DriveCmd stateTurning() {
    if (path_index_ >= path_len_) { state_ = NavState::ARRIVED; return DriveCmd{0.0, 0.0}; }

    const int nx = px(path_index_), ny = py(path_index_);
    target_yaw_ = computeHeading(car_x_, car_y_, nx, ny);
    double ang;
    if (!performImuTurn(target_yaw_, ang)) {
      scan_wait_log_count_++;
      if (cfg_.turn_timeout_ticks > 0 && scan_wait_log_count_ > (int)cfg_.turn_timeout_ticks) {
        /* A stalled/timed-out turn is NOT an obstacle in the next cell and must
         * never enter stateReplanning() where noise_tolerance_blocks can falsely
         * declare ARRIVED before the turn even finishes. */
        scan_wait_log_count_ = 0;
        scan_wait_ = 0;
        enc_reset_done_ = false;
        turn_complete_ = false;
        turn_stable_count_ = 0;
        heading_locked_ = false;
        path_len_ = 0;
        if (nav_mode_ == NAV_FULL_SCAN) {
          consec_failed_wps_++;
          if (consec_failed_wps_ >= 3) {
            nav_event_ = 2;
            active_ = false;
            state_ = NavState::IDLE;
            nav_mode_ = NAV_IDLE;
          } else {
            if (hybrid_mode_) hy_need_plan_ = true;
            state_ = NavState::FULL_SCAN_PLANNING;
          }
        } else {
          nav_event_ = 2; /* navigation halted: turn timed out */
          active_ = false;
          state_ = NavState::IDLE;
          nav_mode_ = NAV_IDLE;
        }
        return DriveCmd{0.0, 0.0};
      }
      enc_reset_done_ = false;
      scan_wait_ = 0;
      return DriveCmd{0.0, ang};
    }

    /* turn confirmed aligned */
    if (!enc_reset_done_) {
      is_diagonal_ = isDiagonalMove(car_x_, car_y_, nx, ny);
      heading_locked_ = false;
      enc_reset_done_ = true;
    }
    /* settle wait — let coast finish; encoder reset deferred to after the wait */
    scan_wait_++;
    if (scan_wait_ < (int)cfg_.wait_scan_ticks)
      return DriveCmd{0.0, 0.0};

    obstacle_confirm_count_ = 0;
    scan_wait_log_count_ = 0;
    scan_wait_ = 0;
    enc_reset_done_ = false;

    /* same-direction: preserve enc ref (settle coast is a head-start); dir change: hard reset */
    {
      const double yaw_change = std::fabs(norm(target_yaw_ - heading_lock_yaw_));
      if (yaw_change >= ULTRA_HALF_PI / 2.0) /* >= 45deg -> direction change */
        resetEncBlock(true);
    }
    block_reaim_done_ = false;
    blocks_since_turn_ = 0;
    /* per-turn skid compensation & direction tracking MUST happen before any pause
     * check, otherwise resuming from GYRO_RECAL leaves prev_drive_dir_idx_ stale
     * and falsely flags a 180/90deg dir_change on the next straight block commit. */
    const int dir_idx = computeDirectionIndex(car_x_, car_y_, nx, ny);
    if (prev_drive_dir_idx_ < 0) {
      prev_drive_dir_idx_ = dir_idx;
    } else {
      const double da = norm(NAV8_DIR_YAW[dir_idx] - NAV8_DIR_YAW[prev_drive_dir_idx_]);
      if (std::fabs(da) > 1e-3) {
        const double base = (da > 0) ? cfg_.turn_skid_comp_ccw_m : cfg_.turn_skid_comp_cw_m;
        pending_skid_comp_ = base * (1.0 - std::cos(da));
        prev_drive_dir_idx_ = dir_idx;
      }
    }
    if (checkPauseRequest(NavState::MOVING)) {
      return DriveCmd{0.0, 0.0};
    }
    state_ = NavState::MOVING;
    return DriveCmd{0.0, 0.0};
  }

  DriveCmd stateMoving() {
    if (path_index_ >= path_len_) { state_ = NavState::ARRIVED; return DriveCmd{0.0, 0.0}; }

    const double front_stop = oneblockStraight() * 0.5;
    const double diag_hard = cfg_.min_safe_dist_front * 0.5;
    const double front_gate = oneblockStraight() * 2.0;
    const bool right_corner = frontRight() <= cfg_.min_safe_dist_front &&
                              rightD() >= frontRight() * 3.0 && front() <= front_gate;
    const bool left_corner = frontLeft() <= cfg_.min_safe_dist_front &&
                             leftD() >= frontLeft() * 3.0 && front() <= front_gate;
    const bool diag_emerg = frontRight() <= diag_hard || frontLeft() <= diag_hard;
    const bool diag_blocked = right_corner || left_corner || diag_emerg;

    if (front() <= front_stop || diag_blocked) {
      obstacle_confirm_count_++;
      if (obstacle_confirm_count_ < (int)cfg_.obstacle_confirm_ticks)
        return DriveCmd{0.0, 0.0};

      /* confirmed — commit any coasted-complete blocks, then handle the partial */
      const double req = is_diagonal_ ? oneblockDiagonal() : oneblockStraight();
      double cs = req - cfg_.forward_brake_margin_m; if (cs < 0.0) cs = 0.0;
      while (enc_valid_ && encDist() >= cs) {
        resetEncBlock(false);
        if (path_index_ < path_len_) { car_x_ = px(path_index_); car_y_ = py(path_index_); path_index_++; }
        cs = req - cfg_.forward_brake_margin_m; if (cs < 0.0) cs = 0.0;
      }
      const double x = encDist();
      const double over_thresh = req * (1.0 - cfg_.commit_roundoff);
      const double ignore_thresh = req * cfg_.overshoot_ignore_ratio;
      if (cfg_.commit_roundoff > 0.0 && enc_valid_ && x >= over_thresh &&
          front() <= cfg_.min_safe_dist * 1.5) {
        if (path_index_ < path_len_) { car_x_ = px(path_index_); car_y_ = py(path_index_); path_index_++; }
        resetEncBlock(true);
      } else if (enc_valid_ && x >= ignore_thresh) {
        resetEncBlock(true);
        reverse_dist_m_ = x;
        reverse_active_ = true;
        reverse_enc_armed_ = true;
      } else {
        resetEncBlock(true);
      }
      obstacle_confirm_count_ = 0;
      state_ = NavState::OBSTACLE_DETECTED;
      return DriveCmd{0.0, 0.0};
    }
    obstacle_confirm_count_ = 0;

    /* per-block cross-track re-aim (pure-pursuit look-ahead), computed once at block entry */
    if (cfg_.pose_anchored_blocks && nav_anchor_set_ && !block_started_ && !block_reaim_done_ &&
        path_index_ < path_len_ - 1) {
      block_reaim_done_ = true;
      int li = path_index_;
      const int last = path_len_ - 1;
      const int ddx = px(path_index_) - car_x_, ddy = py(path_index_) - car_y_;
      while (li < last && (li - path_index_ + 1) < (int)cfg_.reaim_lookahead_cells &&
             (px(li + 1) - px(li)) == ddx && (py(li + 1) - py(li)) == ddy)
        li++;
      double tx, ty; cellToOdom(px(li), py(li), tx, ty);
      const double aim = std::atan2(ty - pose_.pose_y, tx - pose_.pose_x);
      if (std::fabs(norm(aim - target_yaw_)) > cfg_.reaim_yaw_threshold) {
        target_yaw_ = aim;
        /* Live PID parity with mapper: do NOT halt forward drive to spin in place
         * for small corrections. Only drop heading lock if drift is severe. */
        const double yaw_err = std::fabs(norm(current_yaw_ - target_yaw_));
        if (yaw_err > (cfg_.realign_yaw_threshold_deg * ULTRA_PI / 180.0)) {
          heading_locked_ = false;
          turn_complete_ = false;
          turn_stable_count_ = 0;
        }
      }
    }

    /* heading acquisition (mapper-parity: stop, use the full P-turn, then snap enc) */
    if (!heading_locked_) {
      const double err = norm(target_yaw_ - current_yaw_);
      if (std::fabs(err) > cfg_.yaw_tolerance) {
        if (turn_complete_) { turn_complete_ = false; turn_stable_count_ = 0; }
        double ang; performImuTurn(target_yaw_, ang);
        return DriveCmd{0.0, ang};
      }
      heading_lock_yaw_ = current_yaw_;
      heading_lock_odom_ = last_odom_m_;
      heading_locked_ = true;
      resetEncBlock(true);
      resetSideSamples();
      if (cfg_.pose_anchored_blocks && !nav_anchor_set_ && enc_valid_) {
        anchor_cell_x_ = car_x_;
        anchor_cell_y_ = car_y_;
        anchor_odom_x_ = pose_.pose_x;
        anchor_odom_y_ = pose_.pose_y;
        nav_anchor_set_ = true;
      }
    }

    /* capture this block's legitimate travel need (drives the dynamic runaway bound) */
    if (cfg_.pose_anchored_blocks && nav_anchor_set_ && !block_started_) {
      double r = poseRemainingTo(px(path_index_), py(path_index_), target_yaw_);
      block_start_remaining_ = r > 0.0 ? r : 0.0;
      block_started_ = true;
    }

    const double req = is_diagonal_ ? oneblockDiagonal() : oneblockStraight();
    double skid = pending_skid_comp_;
    const double skid_cap = 0.5 * req;
    if (skid > skid_cap) skid = skid_cap;
    if (skid < 0.0) skid = 0.0;
    double fwd_req = req - cfg_.forward_brake_margin_m - skid;
    if (fwd_req < 0.0) fwd_req = 0.0;

    bool blk_done;
    double pose_remaining = 0.0;
    if (cfg_.pose_anchored_blocks && nav_anchor_set_) {
      pose_remaining = poseRemainingTo(px(path_index_), py(path_index_), target_yaw_);
      const double enc_safety = block_start_remaining_ + cfg_.pose_gate_enc_safety * req;
      const bool reached = (pose_remaining <= cfg_.forward_brake_margin_m + skid);
      const bool safety = !reached && enc_valid_ && encDist() >= enc_safety;
      blk_done = reached || safety;
    } else {
      blk_done = enc_valid_ && encDist() >= fwd_req;
    }

    if (!blk_done) {
      double fwd_ang = 0.0;
      performImuTurn(target_yaw_, fwd_ang, true); /* driving_straight = true */
      return DriveCmd{cfg_.speed_mps, fwd_ang};
    }

    /* ── block complete ── */
    block_started_ = false;
    block_reaim_done_ = false;
    pending_skid_comp_ = 0.0;
    resetEncBlock(false);
    car_x_ = px(path_index_);
    car_y_ = py(path_index_);
    tryWallSnap();
    /* Keep side_samples_l/r_ rolling across continuing straight blocks (needed for
     * >= 0.50m multi-block slope span in hard squaring); reset front_samples_ per block. */
    resetFrontSamples();
    blocks_since_turn_++;
    if (nav_mode_ == NAV_FULL_SCAN && inBounds(car_x_, car_y_)) {
      if (hybrid_mode_) pushHybridCellUpdate(car_x_, car_y_, 3); /* visited marker */
      else setVisited(car_x_, car_y_);
    }
    path_index_++;

    if (path_index_ >= path_len_) {
      heading_locked_ = false;
      state_ = NavState::ARRIVED;
      return DriveCmd{0.0, 0.0};
    }

    const int nnx = px(path_index_), nny = py(path_index_);
    const int next_dir = computeDirectionIndex(car_x_, car_y_, nnx, nny);
    const double next_yaw = computeHeading(car_x_, car_y_, nnx, nny);
    const bool dir_change = (prev_drive_dir_idx_ >= 0)
                                ? (next_dir != prev_drive_dir_idx_)
                                : (std::fabs(norm(next_yaw - target_yaw_)) > cfg_.yaw_tolerance * 3.0);
    if (dir_change) {
      heading_locked_ = false;
      turn_complete_ = false;
      turn_stable_count_ = 0;
      scan_wait_ = 0;
      scan_wait_log_count_ = 0;
      enc_reset_done_ = false;
      resetSideSamples();
      const double overshoot = (cfg_.pose_anchored_blocks && nav_anchor_set_)
                                   ? std::max(0.0, -poseRemainingTo(car_x_, car_y_, target_yaw_))
                                   : encDist();
      const double ignore_thresh =
          (is_diagonal_ ? oneblockDiagonal() : oneblockStraight()) * cfg_.overshoot_ignore_ratio;
      resetEncBlock(true);
      if (overshoot >= ignore_thresh) {
        reverse_dist_m_ = overshoot;
        reverse_active_ = true;
        reverse_enc_armed_ = true;
      }
      state_ = NavState::TURNING;
    } else {
      is_diagonal_ = isDiagonalMove(car_x_, car_y_, nnx, nny);
      target_yaw_ = norm(next_yaw);
      /* Mapper parity: Keep driving continuously forward with live in-motion steering!
       * Only drop heading_locked_ if error exceeds realign_yaw_threshold_deg (e.g. 3.0 deg). */
      const double yaw_err = std::fabs(norm(current_yaw_ - target_yaw_));
      if (yaw_err > (cfg_.realign_yaw_threshold_deg * ULTRA_PI / 180.0)) {
        heading_locked_ = false;
        turn_complete_ = false;
        turn_stable_count_ = 0;
      }
    }
    if (checkPauseRequest(dir_change ? NavState::TURNING : NavState::MOVING)) {
      return DriveCmd{0.0, 0.0};
    }
    return DriveCmd{0.0, 0.0};
  }

  DriveCmd stateObstacleDetected() {
    if (path_index_ < path_len_) {
      const int bx = px(path_index_), by = py(path_index_);
      if (inBounds(bx, by)) {
        cellSet(bx, by, CELL_WALL);
        if (hybrid_mode_) pushHybridCellUpdate(bx, by, CELL_WALL);
      }
    }
    if (hybrid_mode_) {
      /* Keep existing mapped cells intact (never blindly flip WALL->FREE on adjacent cells). */
      path_len_ = 0;
      hy_need_plan_ = true;
    }
    state_ = NavState::REPLANNING;
    return DriveCmd{0.0, 0.0};
  }

  DriveCmd stateReplanning() {
    if (hybrid_mode_) {
      if (nav_mode_ != NAV_FULL_SCAN && target_x_ >= 0 && target_y_ >= 0) {
        const int dist_to_goal =
            std::max(std::abs(car_x_ - target_x_), std::abs(car_y_ - target_y_));
        if (dist_to_goal <= (int)cfg_.noise_tolerance_blocks) {
          state_ = NavState::ARRIVED;
          return DriveCmd{0.0, 0.0};
        }
      }
      if (path_len_ > 1) {
        hy_need_plan_ = false;
        path_index_ = 1;
        state_ = NavState::TURNING;
        turn_complete_ = false;
        turn_stable_count_ = 0;
        scan_wait_ = 0;
        scan_wait_log_count_ = 0;
        enc_reset_done_ = false;
        return DriveCmd{0.0, 0.0};
      }
      hy_need_plan_ = true;
      return DriveCmd{0.0, 0.0};
    }
    const int dist_to_goal =
        std::max(std::abs(car_x_ - target_x_), std::abs(car_y_ - target_y_));
    if (dist_to_goal <= (int)cfg_.noise_tolerance_blocks) {
      state_ = NavState::ARRIVED;
      return DriveCmd{0.0, 0.0};
    }

    bool have = dijkstraPath(car_x_, car_y_, target_x_, target_y_);
    if (have && nav_mode_ == NAV_FULL_SCAN) {
      const int manhattan = std::abs(car_x_ - target_x_) + std::abs(car_y_ - target_y_);
      if (path_len_ > manhattan + 8) {
        wpPush(target_x_, target_y_); /* behind a wall — defer */
        have = false;
        path_len_ = 0;
      }
    }
    if (!have) have = attemptSensorEscape();

    if (!have) {
      if (nav_mode_ == NAV_FULL_SCAN) {
        consec_failed_wps_++;
        if (consec_failed_wps_ >= 3 && last_good_x_ >= 0 &&
            !(car_x_ == last_good_x_ && car_y_ == last_good_y_)) {
          if (dijkstraPath(car_x_, car_y_, last_good_x_, last_good_y_)) {
            consec_failed_wps_ = 0;
            state_ = NavState::RETURNING_TO_BASE;
            return DriveCmd{0.0, 0.0};
          }
        }
        state_ = NavState::FULL_SCAN_PLANNING;
      } else {
        nav_event_ = 2; /* no alternative path after obstacle -> blocked */
        state_ = NavState::IDLE;
        nav_mode_ = NAV_IDLE;
      }
      return DriveCmd{0.0, 0.0};
    }
    path_index_ = 1;
    state_ = NavState::TURNING;
    turn_complete_ = false;
    turn_stable_count_ = 0;
    scan_wait_ = 0;
    scan_wait_log_count_ = 0;
    enc_reset_done_ = false;
    return DriveCmd{0.0, 0.0};
  }

  DriveCmd stateArrived() {
    if (nav_mode_ == NAV_FULL_SCAN) {
      if (inBounds(car_x_, car_y_)) {
        if (hybrid_mode_) pushHybridCellUpdate(car_x_, car_y_, 3);
        else setVisited(car_x_, car_y_);
      }
      if (!(car_x_ == last_good_x_ && car_y_ == last_good_y_)) {
        last_good_x_ = car_x_;
        last_good_y_ = car_y_;
      }
      consec_failed_wps_ = 0;
      if (hybrid_mode_) {
        path_len_ = 0;
        hy_need_plan_ = true;
      }
      state_ = NavState::FULL_SCAN_PLANNING;
    } else {
      nav_event_ = 1; /* point-to-point target reached */
      state_ = NavState::IDLE;
      nav_mode_ = NAV_IDLE;
    }
    return DriveCmd{0.0, 0.0};
  }

  DriveCmd stateFullScanPlanning() {
    if (hybrid_mode_) {
      if (hy_scan_done_) {
        nav_event_ = 1;
        state_ = NavState::IDLE;
        nav_mode_ = NAV_IDLE;
        return DriveCmd{0.0, 0.0};
      }
      if (path_len_ > 1) {
        hy_need_plan_ = false;
        path_index_ = 1;
        state_ = NavState::TURNING;
        turn_complete_ = false;
        turn_stable_count_ = 0;
        scan_wait_ = 0;
        scan_wait_log_count_ = 0;
        enc_reset_done_ = false;
        return DriveCmd{0.0, 0.0};
      }
      hy_need_plan_ = true;
      return DriveCmd{0.0, 0.0};
    }
    /* pick the next unvisited, in-bounds, FREE waypoint */
    int nt = -1;
    while (scan_wp_index_ < scan_wp_n_) {
      const int idx = nd_scan_wp_[scan_wp_index_];
      const int wx = idx % mw(), wy = idx / mw();
      if (inBounds(wx, wy) && grid_.get(wx, wy) == CELL_FREE && !isVisited(wx, wy)) {
        nt = idx;
        scan_wp_index_++;
        break;
      }
      scan_wp_index_++;
    }
    if (nt < 0) {
      nav_event_ = 1; /* full-coverage scan complete */
      state_ = NavState::IDLE;
      nav_mode_ = NAV_IDLE;
      return DriveCmd{0.0, 0.0};
    }
    target_x_ = nt % mw();
    target_y_ = nt / mw();

    /* group collinear unvisited waypoints into a single segment */
    const int dir_dx = (target_x_ > car_x_) ? 1 : (target_x_ < car_x_ ? -1 : 0);
    const int dir_dy = (target_y_ > car_y_) ? 1 : (target_y_ < car_y_ ? -1 : 0);
    while (scan_wp_index_ < scan_wp_n_) {
      const int idx = nd_scan_wp_[scan_wp_index_];
      const int wx = idx % mw(), wy = idx / mw();
      if (inBounds(wx, wy) && grid_.get(wx, wy) == CELL_FREE && !isVisited(wx, wy) &&
          (wx - target_x_) == dir_dx && (wy - target_y_) == dir_dy) {
        target_x_ = wx;
        target_y_ = wy;
        scan_wp_index_++;
      } else {
        break;
      }
    }

    if (car_x_ == target_x_ && car_y_ == target_y_) {
      if (inBounds(car_x_, car_y_)) setVisited(car_x_, car_y_);
      return DriveCmd{0.0, 0.0}; /* stay in FULL_SCAN_PLANNING, pick next next tick */
    }
    state_ = NavState::PLANNING;
    return DriveCmd{0.0, 0.0};
  }

  DriveCmd stateReturningToBase() {
    if (!dijkstraPath(car_x_, car_y_, last_good_x_, last_good_y_) ||
        (car_x_ == last_good_x_ && car_y_ == last_good_y_)) {
      state_ = NavState::FULL_SCAN_PLANNING;
      return DriveCmd{0.0, 0.0};
    }
    target_x_ = last_good_x_;
    target_y_ = last_good_y_;
    path_index_ = 1;
    state_ = NavState::TURNING;
    turn_complete_ = false;
    turn_stable_count_ = 0;
    scan_wait_ = 0;
    scan_wait_log_count_ = 0;
    enc_reset_done_ = false;
    return DriveCmd{0.0, 0.0};
  }

  /* ── config + modules ───────────────────────────────────────────────────────── */
  ultra_config_t cfg_{};
  uint16_t map_size_ = 64;
  UltraGrid grid_;
  uint8_t *grid_buf_ = nullptr;
  size_t grid_buflen_ = 0;
  UltraPoseIntegrator pose_;

  /* nav lattice / anchor */
  double map_zero_yaw_ = 0.0;
  bool nav_anchor_set_ = false;
  double anchor_odom_x_ = 0.0, anchor_odom_y_ = 0.0;
  int anchor_cell_x_ = 0, anchor_cell_y_ = 0;

  /* FSM */
  NavState state_ = NavState::IDLE;
  bool pause_requested_ = false;
  NavState resume_state_ = NavState::IDLE;
  NavState prev_state_ = NavState::IDLE;
  bool active_ = false;
  bool map_loaded_ = false;
  bool position_set_ = false;
  int nav_mode_ = NAV_IDLE;
  int car_x_ = 0, car_y_ = 0;
  int target_x_ = -1, target_y_ = -1;
  int path_index_ = 0;
  int path_len_ = 0;
  bool is_diagonal_ = false;

  /* heading / turn */
  double current_yaw_ = 0.0;
  double target_yaw_ = 0.0;
  /* Hard Mode Heading Squaring: Side-sensor slope integration */
  double yaw_corr_offset_ = 0.0; /* cumulative heading squaring trim (rad) */
  UltraSideSample side_samples_l_[ULTRA_WALL_MAX_SAMPLES];
  UltraSideSample side_samples_r_[ULTRA_WALL_MAX_SAMPLES];
  UltraSideSample front_samples_[ULTRA_WALL_MAX_SAMPLES];
  int side_samples_l_count_ = 0;
  int side_samples_r_count_ = 0;
  int front_samples_count_ = 0;
  double last_sample_odom_l_ = -999.0;
  double last_sample_odom_r_ = -999.0;
  double last_sample_odom_f_ = -999.0;

  void (*log_cb_)(const char* msg) = nullptr;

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
    if (is_diagonal_) return;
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
    recordOne(leftD(), side_samples_l_, side_samples_l_count_, last_sample_odom_l_, 0.90);
    recordOne(rightD(), side_samples_r_, side_samples_r_count_, last_sample_odom_r_, 0.90);
    if (cfg_.wall_snap_front) {
      recordOne(front(), front_samples_, front_samples_count_, last_sample_odom_f_, 0.40);
    }
  }
  double heading_lock_yaw_ = 0.0;
  double heading_lock_odom_ = -999.0;
  double nav_heading_integral_ = 0.0; /* persistent straight-drive PI integrator */
  bool heading_locked_ = false;
  bool turn_complete_ = false;
  int nav_turn_initial_dir_ = 0;   /* +1 for CCW, -1 for CW at start of turn */
  bool nav_turn_overshot_ = false; /* true once heading crosses target (overshoot detected) */
  double nav_turn_last_cmd_ = 0.0; /* last angular command issued */
  double last_nav_turn_target_ = 0.0; /* last target yaw */
  int turn_stable_count_ = 0;
  int scan_wait_ = 0;
  int scan_wait_log_count_ = 0;
  bool enc_reset_done_ = false;
  int obstacle_confirm_count_ = 0;

  /* pose-anchored block gate */
  double block_start_remaining_ = 0.0;
  bool block_started_ = false;
  bool block_reaim_done_ = false;

  /* scalar block-encoder + pose */
  double last_odom_m_ = 0.0;
  double nav_enc_ref_ = 0.0;
  bool enc_valid_ = false;
  double us_[US_COUNT] = {0, 0, 0, 0, 0};

  /* reverse intercept */
  bool reverse_active_ = false;
  bool reverse_enc_armed_ = false;
  double reverse_dist_m_ = 0.0;
  double reverse_ref_x_ = 0.0, reverse_ref_y_ = 0.0, reverse_ref_yaw_ = 0.0;

  /* per-turn skid comp + slip window */
  double pending_skid_comp_ = 0.0;
  int prev_drive_dir_idx_ = -1;
  int blocks_since_turn_ = 99;

  /* systematic-slip estimator */
  double slip_bodyleft_per_m_ = 0.0;
  int slip_samples_ = 0;
  bool slip_cross_fired_this_block_ = false;

  /* corner-align */
  int corner_phase_ = 0;
  int corner_cell_x_ = 0, corner_cell_y_ = 0;
  double corner_return_yaw_ = 0.0;
  int corner_walls_[4] = {0, 0, 0, 0};
  int corner_walls_n_ = 0;
  int corner_wall_idx_ = 0;
  int corner_settle_count_ = 0;
  static constexpr int MAX_CORNER_SAMPLES = 16;
  double corner_front_samples_[MAX_CORNER_SAMPLES] = {};
  int corner_sample_count_ = 0;
  struct CMeas { int dir; double fd, ox, oy; };
  CMeas corner_meas_[4];
  int corner_meas_n_ = 0;

  /* one-shot UI event (0 none, 1 arrived, 2 blocked); set on FSM outcomes, cleared by takeEvent */
  int nav_event_ = 0;

  /* full-scan */
  int scan_start_row_ = 0;
  int scan_wp_n_ = 0;
  int scan_wp_index_ = 0;
  int last_good_x_ = -1, last_good_y_ = -1;
  int consec_failed_wps_ = 0;

  /* pre-allocated scratch (bindNavScratch) */
  bool scratch_bound_ = false;
  float *nd_dist_ = nullptr;      /* [N*8] Dijkstra cost-to-reach (state = cell*8+dir) */
  float *nd_heap_cost_ = nullptr; /* [CAP] binary-heap keys */
  int32_t *nd_heap_id_ = nullptr; /* [CAP] binary-heap state ids */
  int32_t *nd_path_ = nullptr;    /* [N]   reconstructed path (linear indices)         */
  int32_t *nd_scan_wp_ = nullptr; /* [N]   full-scan waypoint list (linear indices)    */
  uint8_t *nd_pdir_ = nullptr;    /* [N*8] Dijkstra parent direction (255 = unset)     */
  uint8_t *nd_visited_ = nullptr; /* [N]   full-scan visited flags                     */
  int32_t nd_cap_ = 0;            /* heap capacity (= N*8) */
  int32_t nd_heap_n_ = 0;         /* live heap size */

  /* hybrid navigation state (car holds local window + external path; browser plans) */
  bool hybrid_mode_ = false;
  uint16_t global_w_ = 0, global_h_ = 0;
  uint16_t win_r_ = 0, win_size_ = 0;
  int win_cx_ = 0, win_cy_ = 0;
  int win_x0_ = 0, win_y0_ = 0;
  bool hy_win_valid_ = false;
  bool hy_need_plan_ = false;
  bool hy_scan_done_ = false;
  bool hy_blocked_ = false;
  int32_t *hy_path_xy_ = nullptr;
  int hy_path_cap_ = 0;
  struct HyUpd { int x, y; uint8_t v; };
  static constexpr int HY_UPD_CAP = 32;
  HyUpd hy_upds_[HY_UPD_CAP]{};
  int hy_upd_head_ = 0, hy_upd_tail_ = 0;
};

#endif /* ULTRA_NAV_CORE_H */
