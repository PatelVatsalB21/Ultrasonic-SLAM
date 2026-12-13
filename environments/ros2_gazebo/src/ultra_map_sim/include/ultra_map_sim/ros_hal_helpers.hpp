#ifndef ULTRA_MAP_SIM_ROS_HAL_HELPERS_HPP
#define ULTRA_MAP_SIM_ROS_HAL_HELPERS_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "ultra_api.h"
#include "ultra_config.h"
#include "ultra_types.h"
#include "ultra_map_sim/ros_json.hpp"

namespace ultra_ros {

constexpr double kPi = 3.14159265358979323846;

/* Normalize angle in radians to (-pi, pi]. */
inline double normalizeAngleRad(double a) {
  a = std::fmod(a, 2.0 * kPi);
  if (a > kPi) a -= 2.0 * kPi;
  if (a <= -kPi) a += 2.0 * kPi;
  if (a == -kPi) a = kPi;
  return a;
}

/* Extract planar heading (REP-103 CCW+ around +Z) from a quaternion. */
inline double quatToYawRad(double x, double y, double z, double w) {
  const double siny = 2.0 * (w * z + x * y);
  const double cosy = 1.0 - 2.0 * (y * y + z * z);
  return normalizeAngleRad(std::atan2(siny, cosy));
}

/* Reduce a Gazebo/ultrasonic LaserScan beam array to a single scalar range.
 * Maps non-hits (+inf or > max_range) to `open_range_m` (default 10.0m) rather than
 * core's synthetic ULTRA_RANGE_OPEN_M (1.0m) so Gazebo geometry behaves accurately. */
inline float reduceScanRanges(const float *ranges, size_t count,
                              float msg_range_min, float msg_range_max,
                              float min_valid_m = ULTRA_RANGE_MIN_VALID_M,
                              float cfg_max_range_m = 4.0f,
                              float open_range_m = 10.0f) {
  if (!ranges || count == 0) return open_range_m;

  const float max_lim = (msg_range_max > min_valid_m && msg_range_max < cfg_max_range_m)
                            ? msg_range_max
                            : cfg_max_range_m;
  const float eff_min = std::max(min_valid_m, msg_range_min > 0.0f ? msg_range_min : min_valid_m);

  float best = std::numeric_limits<float>::infinity();
  bool any_under_min = false;
  for (size_t i = 0; i < count; ++i) {
    const float r = ranges[i];
    if (std::isnan(r)) continue;
    if (std::isinf(r)) {
      if (r < 0.0f) any_under_min = true;
      continue;
    }
    if (r <= eff_min) {
      any_under_min = true;
    } else if (r <= max_lim && r < best) {
      best = r;
    }
  }
  if (std::isfinite(best)) return best;
  if (any_under_min) return ULTRA_RANGE_WALL_M;
  return open_range_m;
}

/* Signed forward odometry increment projected onto current vehicle heading. */
inline double forwardOdomDeltaM(double dx, double dy, double heading_rad) {
  return dx * std::cos(heading_rad) + dy * std::sin(heading_rad);
}

/* Apply ROS drive shaping (scaling + inline-steering gate during straight motion).
 * Keeps ROS-specific drive adaptation out of portable core/. */
inline void shapeVelocityCmd(float in_lin, float in_ang,
                             bool inline_steering_enable,
                             float linear_scale, float angular_scale,
                             float &out_lin, float &out_ang) {
  out_lin = in_lin * linear_scale;
  const bool moving_linear = std::fabs(in_lin) > 1e-4f;
  out_ang = (moving_linear && !inline_steering_enable) ? 0.0f : (in_ang * angular_scale);
}

/* Simple deterministic cross-track drift injector in ROS HAL for robustness testing. */
struct DriftInjector {
  double rate_m_per_m = 0.0;
  double dir_rad = kPi * 0.5;
  double accum_lat_m = 0.0;

  void accumulate(double ds_fwd) {
    if (rate_m_per_m == 0.0) return;
    accum_lat_m += std::fabs(ds_fwd) * rate_m_per_m;
  }
  void reset() { accum_lat_m = 0.0; }
};

/* Calibration tab primitive runner (idle-mode single-block moves and 90-deg turns). */
class CalibPrimitiveController {
public:
  enum Mode { kNone, kMoveFwd, kMoveRev, kTurnCw, kTurnCcw };

  bool active() const { return mode_ != kNone; }
  Mode mode() const { return mode_; }

  bool start(const std::string &cmd, float odom_m, float yaw_rad,
             double now_sec, const ultra_config_t &c) {
    if (cmd == "stop") {
      stop();
      return true;
    }
    start_sec_ = now_sec;
    stable_ticks_ = 0;
    last_ang_ = 0.0f;
    overshot_ = false;
    if (cmd == "move_one_block") {
      mode_ = kMoveFwd;
      target_odom_ = odom_m + c.oneblock_dist_m;
      return true;
    }
    if (cmd == "move_one_block_reverse") {
      mode_ = kMoveRev;
      target_odom_ = odom_m - c.oneblock_dist_m;
      return true;
    }
    if (cmd == "turn_90_cw" || cmd == "turn_90_ccw") {
      const bool ccw = (cmd == "turn_90_ccw");
      mode_ = ccw ? kTurnCcw : kTurnCw;
      initial_dir_ = ccw ? 1 : -1;
      target_yaw_ = static_cast<float>(
          normalizeAngleRad(static_cast<double>(yaw_rad) + (ccw ? kPi * 0.5 : -kPi * 0.5)));
      return true;
    }
    return false;
  }

  void stop() {
    mode_ = kNone;
    stable_ticks_ = 0;
    last_ang_ = 0.0f;
  }

  /* Returns true on the exact tick a primitive finishes; sets event_msg on finish. */
  bool step(float odom_m, float yaw_rad, double now_sec, const ultra_config_t &c,
            float &out_lin, float &out_ang, std::string &done_msg) {
    out_lin = 0.0f;
    out_ang = 0.0f;
    done_msg.clear();
    if (mode_ == kNone) return false;

    const double elapsed = now_sec - start_sec_;
    if (mode_ == kMoveFwd || mode_ == kMoveRev) {
      const float speed = c.speed_mps > 0.0f ? c.speed_mps : 0.5f;
      if (mode_ == kMoveFwd) {
        if (odom_m >= target_odom_ - c.forward_brake_margin_m || elapsed > 6.0) {
          done_msg = (elapsed > 6.0) ? "move_one_block timeout" : "move_one_block complete";
          stop();
          return true;
        }
        out_lin = speed;
      } else {
        if (odom_m <= target_odom_ + c.reverse_brake_margin_m || elapsed > 6.0) {
          done_msg = (elapsed > 6.0) ? "move_one_block_reverse timeout"
                                     : "move_one_block_reverse complete";
          stop();
          return true;
        }
        out_lin = -speed;
      }
      return false;
    }

    if (elapsed > 8.0) {
      done_msg = "turn_90 timeout";
      stop();
      return true;
    }

    const float err = static_cast<float>(
        normalizeAngleRad(static_cast<double>(target_yaw_) - static_cast<double>(yaw_rad)));
    if (std::fabs(err) < c.yaw_tolerance) {
      last_ang_ = 0.0f;
      ++stable_ticks_;
      if (stable_ticks_ >= static_cast<int>(c.turn_stable_ticks > 0 ? c.turn_stable_ticks : 3)) {
        done_msg = "turn_90 complete";
        stop();
        return true;
      }
      return false;
    }

    stable_ticks_ = 0;
    const float s = (err > 0.0f) ? 1.0f : -1.0f;
    if ((initial_dir_ > 0 && err < 0.0f) || (initial_dir_ < 0 && err > 0.0f)) {
      overshot_ = true;
    }
    if (last_ang_ != 0.0f && ((last_ang_ > 0.0f && s < 0.0f) || (last_ang_ < 0.0f && s > 0.0f))) {
      last_ang_ = 0.0f;
      return false;
    }

    const float rec_zone = std::max(c.turn_creep_zone, 0.35f);
    if (std::fabs(err) <= c.turn_creep_zone || (overshot_ && std::fabs(err) <= rec_zone)) {
      out_ang = s * c.turn_creep_vel;
    } else {
      out_ang = std::clamp(c.turn_kp * err, -c.turn_max_vel, c.turn_max_vel);
    }
    last_ang_ = out_ang;
    return false;
  }

private:
  Mode mode_ = kNone;
  double start_sec_ = 0.0;
  float target_odom_ = 0.0f;
  float target_yaw_ = 0.0f;
  float last_ang_ = 0.0f;
  int initial_dir_ = 0;
  int stable_ticks_ = 0;
  bool overshot_ = false;
};

/* Tracks live grid changes and produces bounded `map_delta` WS messages. */
class MapDeltaTracker {
public:
  void reset() {
    prev_w_ = 0;
    prev_h_ = 0;
    prev_.clear();
  }

  std::vector<std::string> collectDeltaMessages(const uint8_t *packed, uint16_t w, uint16_t h,
                                                size_t max_cells_per_msg = 512) {
    std::vector<std::string> msgs;
    if (!packed || w == 0 || h == 0) return msgs;

    const size_t total = static_cast<size_t>(w) * h;
    if (w != prev_w_ || h != prev_h_ || prev_.size() != total) {
      prev_w_ = w;
      prev_h_ = h;
      prev_.assign(total, 0u);
    }

    struct Cell {
      uint16_t x, y;
      uint8_t v;
    };
    std::vector<Cell> changed;
    for (uint16_t y = 0; y < h; ++y) {
      for (uint16_t x = 0; x < w; ++x) {
        const size_t idx = static_cast<size_t>(y) * w + x;
        const uint8_t v = (packed[idx >> 2] >> ((idx & 3) * 2)) & 0x3u;
        if (v != prev_[idx]) {
          prev_[idx] = v;
          changed.push_back(Cell{x, y, v});
        }
      }
    }

    for (size_t off = 0; off < changed.size(); off += max_cells_per_msg) {
      const size_t end = std::min(changed.size(), off + max_cells_per_msg);
      JsonVal msg = JsonVal::object();
      msg["type"] = JsonVal::str("map_delta");
      msg["w"] = JsonVal::integer(w);
      msg["h"] = JsonVal::integer(h);
      JsonVal cells = JsonVal::array();
      for (size_t i = off; i < end; ++i) {
        JsonVal item = JsonVal::object();
        item["x"] = JsonVal::integer(changed[i].x);
        item["y"] = JsonVal::integer(changed[i].y);
        item["v"] = JsonVal::integer(changed[i].v);
        cells.push(std::move(item));
      }
      msg["cells"] = std::move(cells);
      msgs.push_back(msg.dump());
    }
    return msgs;
  }

private:
  uint16_t prev_w_ = 0;
  uint16_t prev_h_ = 0;
  std::vector<uint8_t> prev_;
};

/* Accumulates streamed Hybrid `map_chunk` lines on the ROS host so `/map.txt` and disk
 * saves remain available even when running unbounded hybrid mapping. */
class HybridGridCache {
public:
  void clear() {
    cells_.clear();
    has_bounds_ = false;
    active_ = false;
  }

  void begin() {
    clear();
    active_ = true;
  }

  void finish() {
    closeOpenWalls();
    active_ = false;
  }

  bool active() const { return active_; }
  bool empty() const { return !has_bounds_; }

  void applyChunk(int32_t gx, int32_t gy, bool horiz, int32_t n, const uint8_t *vals) {
    if (!vals || n <= 0) return;
    for (int32_t i = 0; i < n; ++i) {
      const int32_t x = horiz ? (gx + i) : gx;
      const int32_t y = horiz ? gy : (gy + i);
      const uint8_t v = vals[i];
      cells_[std::make_pair(x, y)] = v;
      if (v != CELL_UNKNOWN) {
        if (!has_bounds_) {
          x0_ = x1_ = x;
          y0_ = y1_ = y;
          has_bounds_ = true;
        } else {
          x0_ = std::min(x0_, x);
          x1_ = std::max(x1_, x);
          y0_ = std::min(y0_, y);
          y1_ = std::max(y1_, y);
        }
      }
    }
  }

  bool fetchLine(int32_t gx, int32_t gy, bool horiz, int32_t n, uint8_t *out) const {
    if (!out || n <= 0) return false;
    for (int32_t i = 0; i < n; ++i) {
      const int32_t x = horiz ? (gx + i) : gx;
      const int32_t y = horiz ? gy : (gy + i);
      auto it = cells_.find(std::make_pair(x, y));
      out[i] = (it == cells_.end()) ? static_cast<uint8_t>(CELL_UNKNOWN) : it->second;
    }
    return true;
  }

  std::string toAscii() const {
    if (!has_bounds_) return "";
    std::string out;
    const int32_t W = x1_ - x0_ + 1;
    const int32_t H = y1_ - y0_ + 1;
    out.reserve(static_cast<size_t>((W + 1) * H));
    for (int32_t y = y0_; y <= y1_; ++y) {
      for (int32_t x = x0_; x <= x1_; ++x) {
        auto it = cells_.find(std::make_pair(x, y));
        const uint8_t v =
            (it == cells_.end()) ? static_cast<uint8_t>(CELL_UNKNOWN) : it->second;
        out.push_back(v == CELL_WALL ? '#' : (v == CELL_FREE ? '.' : '?'));
      }
      out.push_back('\n');
    }
    return out;
  }

  JsonVal toMapJson() const {
    JsonVal doc = JsonVal::object();
    if (!has_bounds_) {
      doc["w"] = JsonVal::integer(0);
      doc["h"] = JsonVal::integer(0);
      doc["cells"] = JsonVal::array();
      return doc;
    }
    const int32_t W = x1_ - x0_ + 1;
    const int32_t H = y1_ - y0_ + 1;
    doc["w"] = JsonVal::integer(W);
    doc["h"] = JsonVal::integer(H);
    JsonVal cells = JsonVal::array();
    for (int32_t y = y0_; y <= y1_; ++y) {
      for (int32_t x = x0_; x <= x1_; ++x) {
        auto it = cells_.find(std::make_pair(x, y));
        const uint8_t v =
            (it == cells_.end()) ? static_cast<uint8_t>(CELL_UNKNOWN) : it->second;
        cells.push(JsonVal::integer(v));
      }
    }
    doc["cells"] = std::move(cells);
    return doc;
  }

private:
  void closeOpenWalls() {
    if (!has_bounds_) return;
    static constexpr int dx[4] = {1, -1, 0, 0};
    static constexpr int dy[4] = {0, 0, 1, -1};
    const int32_t ox = x0_ - 1, oy = y0_ - 1;
    const int32_t W = x1_ - x0_ + 3;
    const int32_t H = y1_ - y0_ + 3;
    std::vector<uint8_t> g(static_cast<size_t>(W) * H, CELL_UNKNOWN);
    for (const auto &kv : cells_) {
      const int32_t x = kv.first.first - ox;
      const int32_t y = kv.first.second - oy;
      if (x >= 0 && x < W && y >= 0 && y < H) g[static_cast<size_t>(y) * W + x] = kv.second;
    }
    for (int32_t y = 0; y < H; ++y) {
      for (int32_t x = 0; x < W; ++x) {
        if (g[static_cast<size_t>(y) * W + x] != CELL_UNKNOWN) continue;
        for (int k = 0; k < 4; ++k) {
          const int32_t nx = x + dx[k], ny = y + dy[k];
          if (nx >= 0 && nx < W && ny >= 0 && ny < H &&
              g[static_cast<size_t>(ny) * W + nx] == CELL_FREE) {
            const int32_t gx = ox + x, gy = oy + y;
            cells_[std::make_pair(gx, gy)] = CELL_WALL;
            x0_ = std::min(x0_, gx);
            x1_ = std::max(x1_, gx);
            y0_ = std::min(y0_, gy);
            y1_ = std::max(y1_, gy);
            break;
          }
        }
      }
    }
  }

  std::map<std::pair<int32_t, int32_t>, uint8_t> cells_;
  int32_t x0_ = 0, y0_ = 0, x1_ = 0, y1_ = 0;
  bool has_bounds_ = false;
  bool active_ = false;
};

/* Pack/unpack helpers for core/ offline occupancy grids. */
inline std::string packedGridToAscii(const uint8_t *g, uint16_t w, uint16_t h) {
  if (!g || w == 0 || h == 0) return "";
  std::string out;
  out.reserve(static_cast<size_t>(w + 1) * h);
  for (uint16_t y = 0; y < h; ++y) {
    for (uint16_t x = 0; x < w; ++x) {
      const size_t i = static_cast<size_t>(y) * w + x;
      const uint8_t v = (g[i >> 2] >> ((i & 3) * 2)) & 0x3u;
      out.push_back(v == CELL_WALL ? '#' : (v == CELL_FREE ? '.' : '?'));
    }
    out.push_back('\n');
  }
  return out;
}

inline JsonVal packedGridToJson(const uint8_t *g, uint16_t w, uint16_t h) {
  JsonVal doc = JsonVal::object();
  doc["w"] = JsonVal::integer(w);
  doc["h"] = JsonVal::integer(h);
  JsonVal cells = JsonVal::array();
  if (g) {
    const size_t total = static_cast<size_t>(w) * h;
    for (size_t i = 0; i < total; ++i) {
      const uint8_t v = (g[i >> 2] >> ((i & 3) * 2)) & 0x3u;
      cells.push(JsonVal::integer(v));
    }
  }
  doc["cells"] = std::move(cells);
  return doc;
}

}  // namespace ultra_ros

#endif  // ULTRA_MAP_SIM_ROS_HAL_HELPERS_HPP
