/* sim_engine.cpp — Portable C++17 simulation bridge for GitHub Pages (WASM) & local preview.
 * Matches ROS 2 + Gazebo (environments/ros2_gazebo + runs/r001 params.yaml + ultra_robot.urdf.xacro):
 *   - Exact URDF 5-sensor mount offsets & 5-beam [-0.15, +0.15] rad cone (min valid in [0.02, 4.0]m, open=10.0m)
 *   - Exact Gazebo .world room geometries & 0.45m corner spawn margins
 *   - Exact runs/r001_2026-12-13_ros2_baseline/params.yaml Core SLAM parameters
 */
#include "ultra_api.h"
#include "world_sim.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#define EXPORT EMSCRIPTEN_KEEPALIVE
#else
#define EXPORT
#endif

namespace {

struct RectWall {
  double x0, y0, x1, y1;
};

struct SensorMount {
  double mx, my, yaw;
};

/* Exact ultra_robot.urdf.xacro ultrasonic mount offsets (lines 208-212) */
constexpr SensorMount kRosMounts[US_COUNT] = {
    { 0.15,  0.00,  0.0000}, /* US_FRONT       */
    { 0.14,  0.08,  0.7854}, /* US_FRONT_LEFT  (+45 deg) */
    { 0.14, -0.08, -0.7854}, /* US_FRONT_RIGHT (-45 deg) */
    {-0.05,  0.11,  1.5708}, /* US_LEFT        (+90 deg) */
    {-0.05, -0.11, -1.5708}, /* US_RIGHT       (-90 deg) */
};

constexpr double kConeOffsets[5] = {-0.15, -0.075, 0.0, 0.075, 0.15};
constexpr double kRosMinValidM = 0.02;
constexpr double kRosMaxRangeM = 4.0;
constexpr float kRosOpenRangeM = 10.0f;

struct EngineState {
  harness::SimWorld world;
  std::vector<RectWall> rects;
  std::vector<RectWall> dynamic_blocks;
  double world_xmin = -2.3, world_ymin = -2.3, world_xmax = 2.3, world_ymax = 2.3;
  double grid_ox = -2.1, grid_oy = -2.1;
  double spawn_x = -1.65, spawn_y = -1.65;
  int nav_origin_x = 1, nav_origin_y = 1;
  double nav_grid_ox = -2.1, nav_grid_oy = -2.1;
  std::string current_world = "u_shape";
  std::string preset_ascii;
  bool custom_map_mode = false;
  std::string upload_err;

  float cmd_lin = 0.0f;
  float cmd_ang = 0.0f;
  uint32_t tick_count = 0;
  int target_x = -1, target_y = -1;

  std::vector<std::pair<double, double>> world_trail;
  std::vector<std::string> logs;
  std::string json_buf;
};

EngineState g_sim;

void push_log(const char *line) {
  if (!line) return;
  g_sim.logs.emplace_back(line);
  if (g_sim.logs.size() > 250) {
    g_sim.logs.erase(g_sim.logs.begin(), g_sim.logs.begin() + (g_sim.logs.size() - 250));
  }
}

double ray_rect_dist(double ox, double oy, double dx, double dy, const RectWall &r) {
  double best = 1e30;
  auto checkV = [&](double cx, double ylo, double yhi) {
    if (std::fabs(dx) < 1e-12) return;
    double t = (cx - ox) / dx;
    if (t <= 1e-9 || t >= best) return;
    double hy = oy + t * dy;
    if (hy >= ylo - 1e-9 && hy <= yhi + 1e-9) best = t;
  };
  auto checkH = [&](double cy, double xlo, double xhi) {
    if (std::fabs(dy) < 1e-12) return;
    double t = (cy - oy) / dy;
    if (t <= 1e-9 || t >= best) return;
    double hx = ox + t * dx;
    if (hx >= xlo - 1e-9 && hx <= xhi + 1e-9) best = t;
  };
  checkV(r.x0, r.y0, r.y1);
  checkV(r.x1, r.y0, r.y1);
  checkH(r.y0, r.x0, r.x1);
  checkH(r.y1, r.x0, r.x1);
  return best;
}

float hal_read_dist(void *, ultra_sensor_id_t s) {
  if (s >= US_COUNT) return kRosOpenRangeM;
  const SensorMount &m = kRosMounts[s];
  const double cy = std::cos(g_sim.world.yaw);
  const double sy = std::sin(g_sim.world.yaw);
  const double mx = g_sim.custom_map_mode ? 0.0 : m.mx;
  const double my = g_sim.custom_map_mode ? 0.0 : m.my;
  const double ox = g_sim.world.x + mx * cy - my * sy;
  const double oy = g_sim.world.y + mx * sy + my * cy;
  const double base_ang = g_sim.world.yaw + m.yaw;

  double best = 1e30;
  bool any_under_min = false;
  for (double off : kConeOffsets) {
    const double a = base_ang + off;
    const double dx = std::cos(a), dy = std::sin(a);
    double ray_hit = 1e30;
    for (const RectWall &r : g_sim.rects) {
      double d = ray_rect_dist(ox, oy, dx, dy, r);
      if (d < ray_hit) ray_hit = d;
    }
    for (const RectWall &r : g_sim.dynamic_blocks) {
      double d = ray_rect_dist(ox, oy, dx, dy, r);
      if (d < ray_hit) ray_hit = d;
    }
    if (ray_hit <= kRosMinValidM) {
      any_under_min = true;
    } else if (ray_hit <= kRosMaxRangeM && ray_hit < best) {
      best = ray_hit;
    }
  }
  if (best <= kRosMaxRangeM) return static_cast<float>(best);
  if (any_under_min) return ULTRA_RANGE_WALL_M;
  return kRosOpenRangeM;
}

float hal_read_yaw(void *) {
  return static_cast<float>(g_sim.world.yaw);
}
float hal_read_odom(void *) {
  return static_cast<float>(g_sim.world.odom_m);
}
void hal_set_vel(void *, float lin, float ang) {
  g_sim.cmd_lin = lin;
  g_sim.cmd_ang = ang;
}
void hal_log(void *, const char *line) {
  push_log(line);
}

ultra_hal_t make_hal() {
  ultra_hal_t h{};
  h.read_distance_m = hal_read_dist;
  h.read_yaw_rad = hal_read_yaw;
  h.read_odom_m = hal_read_odom;
  h.set_velocity = hal_set_vel;
  h.log_line = hal_log;
  h.user = nullptr;
  return h;
}

/* Matches runs/r001_2026-12-13_ros2_baseline/params.yaml */
ultra_config_t make_sim_cfg(bool for_nav) {
  ultra_config_t cfg{};
  ultra_config_default(&cfg);

  cfg.map_size = 64;
  cfg.oneblock_dist_m = 0.30f;
  cfg.corner_align_front_mount_m = 0.15f;
  cfg.wall_snap_side_mount_m = 0.11f;
  cfg.corner_detect_m = 0.60f;

  /* Boot corner-align enabled for Mapping (as in params.yaml), off on NAV handoff */
  cfg.corner_align_enable = !for_nav;
  cfg.corner_align_wall_conv_m = 0.45f;
  cfg.corner_align_settle_ticks = 5;

  cfg.wall_snap_enable = false;
  cfg.slip_ff_enable = false;
  cfg.turn_skid_comp_cw_m = 0.0f;
  cfg.turn_skid_comp_ccw_m = 0.0f;
  cfg.lock_perp_axis = true;
  cfg.lock_perp_monitor_enable = true;
  cfg.lock_perp_budget_m = 0.12f;

  cfg.speed_mps = 0.50f;
  cfg.turn_kp = 1.50f;
  cfg.heading_ki = 0.0f;
  cfg.turn_max_vel = 1.00f;
  cfg.turn_creep_zone = 0.18f;
  cfg.turn_creep_vel = 0.08f;
  cfg.turn_stable_ticks = 4;
  cfg.turn_timeout_ticks = 200;
  cfg.yaw_tolerance = 0.01f;
  cfg.heading_correction_kp = 1.0f;
  cfg.heading_max_correction = 0.40f;
  cfg.use_proportional_turn = true;
  cfg.pose_anchored_blocks = true;
  cfg.lattice_phase_clamp_m = 0.05f;
  cfg.realign_yaw_threshold_deg = 2.0f;
  cfg.reaim_yaw_threshold = 0.05f;
  cfg.reaim_lookahead_cells = 3;

  cfg.min_safe_dist = g_sim.custom_map_mode ? 0.18f : 0.30f;
  cfg.min_safe_dist_side = 0.10f;
  cfg.min_safe_dist_front = g_sim.custom_map_mode ? 0.18f : 0.25f;
  cfg.corner_front_block_max_m = 0.50f;
  cfg.iterable_dist = 0.40f;
  cfg.iterable_dist_find_space = 0.60f;
  cfg.find_space_overshoot_m = 0.13f;
  cfg.reentry_hysteresis = 0.10f;
  cfg.commit_roundoff = 0.10f;
  cfg.commit_wobble_m = 0.05f;
  cfg.overshoot_ignore_ratio = 0.25f;
  cfg.forward_brake_margin_m = 0.015f;
  cfg.step_down_brake_margin_m = 0.015f;
  cfg.reverse_brake_margin_m = 0.015f;
  cfg.wall_near_dist = 0.45f;
  cfg.turn_front_margin = 0.30f;
  cfg.free_max_side_dist = 0.60f;
  cfg.parallel_extra_margin = 0.20f;

  cfg.explore_unknown_enabled = true;
  cfg.explore_pose_anchored = true;
  cfg.explore_overwrite_walls = true;
  cfg.explore_turn_penalty = 1;
  cfg.wait_scan_ticks = 5;
  cfg.obstacle_confirm_ticks = 3;
  cfg.pose_gate_enc_safety = 2.0f;
  cfg.nav_inflate_cost = 4.0f;
  cfg.nav_inflate_no_diag = true;
  cfg.turn_penalty = 3.0f;
  cfg.noise_tolerance_blocks = 2;
  return cfg;
}

/* Convert Gazebo (cx, cy_up, sx, sy) into canvas (+X right, +Y down) rectangle */
void add_gazebo_box(double cx, double cy_gz, double sx, double sy) {
  double x0 = cx - sx * 0.5, x1 = cx + sx * 0.5;
  double y0 = -cy_gz - sy * 0.5, y1 = -cy_gz + sy * 0.5;
  g_sim.rects.push_back({x0, y0, x1, y1});
}

void build_world(const std::string &name) {
  g_sim.current_world = name;
  g_sim.custom_map_mode = false;
  g_sim.upload_err.clear();
  g_sim.rects.clear();
  g_sim.dynamic_blocks.clear();
  g_sim.world_trail.clear();
  g_sim.logs.clear();
  g_sim.tick_count = 0;
  g_sim.cmd_lin = 0.0f;
  g_sim.cmd_ang = 0.0f;
  g_sim.target_x = -1;
  g_sim.target_y = -1;

  if (name == "square") {
    /* square.world: 4.20m x 4.20m internal ([-2.1, +2.1]), 0.2m walls */
    g_sim.world_xmin = -2.3; g_sim.world_ymin = -2.3;
    g_sim.world_xmax =  2.3; g_sim.world_ymax =  2.3;
    g_sim.grid_ox = -2.1; g_sim.grid_oy = -2.1;
    g_sim.spawn_x = -1.65; g_sim.spawn_y = -1.65;
    g_sim.nav_origin_x = 1; g_sim.nav_origin_y = 1;
    add_gazebo_box( 0.0,  2.2, 4.6, 0.2);
    add_gazebo_box( 0.0, -2.2, 4.6, 0.2);
    add_gazebo_box(-2.2,  0.0, 0.2, 4.6);
    add_gazebo_box( 2.2,  0.0, 0.2, 4.6);
    g_sim.preset_ascii =
      "##############\n"
      "#............#\n"
      "#............#\n"
      "#............#\n"
      "#............#\n"
      "#............#\n"
      "#............#\n"
      "#............#\n"
      "#............#\n"
      "#............#\n"
      "#............#\n"
      "#............#\n"
      "#............#\n"
      "##############\n";
  } else if (name == "plus") {
    /* plus.world: 4.20m x 4.20m internal, 1.80m arms */
    g_sim.world_xmin = -2.3; g_sim.world_ymin = -2.3;
    g_sim.world_xmax =  2.3; g_sim.world_ymax =  2.3;
    g_sim.grid_ox = -2.1; g_sim.grid_oy = -2.1;
    g_sim.spawn_x = -0.45; g_sim.spawn_y = -1.65;
    g_sim.nav_origin_x = 5; g_sim.nav_origin_y = 1;
    add_gazebo_box(-1.0,  1.5, 0.2, 1.2);
    add_gazebo_box( 1.0,  1.5, 0.2, 1.2);
    add_gazebo_box(-1.0, -1.5, 0.2, 1.2);
    add_gazebo_box( 1.0, -1.5, 0.2, 1.2);
    add_gazebo_box(-1.5,  1.0, 1.2, 0.2);
    add_gazebo_box(-1.5, -1.0, 1.2, 0.2);
    add_gazebo_box( 1.5,  1.0, 1.2, 0.2);
    add_gazebo_box( 1.5, -1.0, 1.2, 0.2);
    add_gazebo_box( 0.0,  2.2, 2.2, 0.2);
    add_gazebo_box( 0.0, -2.2, 2.2, 0.2);
    add_gazebo_box(-2.2,  0.0, 0.2, 2.2);
    add_gazebo_box( 2.2,  0.0, 0.2, 2.2);
    g_sim.preset_ascii =
      "????######????\n"
      "????#....#????\n"
      "????#....#????\n"
      "????#....#????\n"
      "#####....#####\n"
      "#............#\n"
      "#............#\n"
      "#............#\n"
      "#............#\n"
      "#####....#####\n"
      "????#....#????\n"
      "????#....#????\n"
      "????#....#????\n"
      "????######????\n";
  } else if (name == "plus_obstacle") {
    /* plus_obstacle.world: 4.80m x 4.80m internal, 2.40m arms + 0.60x0.60 center obstacle */
    g_sim.world_xmin = -2.6; g_sim.world_ymin = -2.6;
    g_sim.world_xmax =  2.6; g_sim.world_ymax =  2.6;
    g_sim.grid_ox = -2.4; g_sim.grid_oy = -2.4;
    g_sim.spawn_x = -0.75; g_sim.spawn_y = -1.95;
    g_sim.nav_origin_x = 5; g_sim.nav_origin_y = 1;
    add_gazebo_box(-1.3,  1.8, 0.2, 1.2);
    add_gazebo_box( 1.3,  1.8, 0.2, 1.2);
    add_gazebo_box(-1.3, -1.8, 0.2, 1.2);
    add_gazebo_box( 1.3, -1.8, 0.2, 1.2);
    add_gazebo_box(-1.8,  1.3, 1.2, 0.2);
    add_gazebo_box(-1.8, -1.3, 1.2, 0.2);
    add_gazebo_box( 1.8,  1.3, 1.2, 0.2);
    add_gazebo_box( 1.8, -1.3, 1.2, 0.2);
    add_gazebo_box( 0.0,  2.5, 2.8, 0.2);
    add_gazebo_box( 0.0, -2.5, 2.8, 0.2);
    add_gazebo_box(-2.5,  0.0, 0.2, 2.8);
    add_gazebo_box( 2.5,  0.0, 0.2, 2.8);
    add_gazebo_box( 0.0,  0.0, 0.6, 0.6);
    g_sim.preset_ascii =
      "????########????\n"
      "????#......#????\n"
      "????#......#????\n"
      "????#......#????\n"
      "#####......#####\n"
      "#..............#\n"
      "#.....####.....#\n"
      "#.....####.....#\n"
      "#.....####.....#\n"
      "#.....####.....#\n"
      "#..............#\n"
      "#####......#####\n"
      "????#......#????\n"
      "????#......#????\n"
      "????#......#????\n"
      "????########????\n";
  } else if (name == "h_shape") {
    /* h_shape.world: 3.90m x 3.90m internal ([-1.95, +1.95]), 0.3m walls + 1.5x1.2 pillars */
    g_sim.world_xmin = -2.25; g_sim.world_ymin = -2.25;
    g_sim.world_xmax =  2.25; g_sim.world_ymax =  2.25;
    g_sim.grid_ox = -1.95; g_sim.grid_oy = -1.95;
    g_sim.spawn_x = -1.50; g_sim.spawn_y = -1.50;
    g_sim.nav_origin_x = 1; g_sim.nav_origin_y = 1;
    add_gazebo_box( 0.0,  2.1, 4.4, 0.3);
    add_gazebo_box( 0.0, -2.1, 4.4, 0.3);
    add_gazebo_box(-2.1,  0.0, 0.3, 4.4);
    add_gazebo_box( 2.1,  0.0, 0.3, 4.4);
    add_gazebo_box( 0.0,  1.35, 1.5, 1.2);
    add_gazebo_box( 0.0, -1.35, 1.5, 1.2);
    g_sim.preset_ascii =
      "####?????####\n"
      "#..#?????#..#\n"
      "#..#?????#..#\n"
      "#..#######..#\n"
      "#..#######..#\n"
      "#...........#\n"
      "#...........#\n"
      "#...........#\n"
      "#..#######..#\n"
      "#..#######..#\n"
      "#..#######..#\n"
      "#..#######..#\n"
      "#############\n";
  } else {
    /* u_shape.world: 4.20m x 4.20m internal, inner_block (0, 0.6, 1.8, 3.0) */
    g_sim.current_world = "u_shape";
    g_sim.world_xmin = -2.3; g_sim.world_ymin = -2.3;
    g_sim.world_xmax =  2.3; g_sim.world_ymax =  2.3;
    g_sim.grid_ox = -2.1; g_sim.grid_oy = -2.1;
    g_sim.spawn_x = -1.65; g_sim.spawn_y = -1.65;
    g_sim.nav_origin_x = 1; g_sim.nav_origin_y = 1;
    add_gazebo_box( 0.0,  2.2, 4.6, 0.2);
    add_gazebo_box( 0.0, -2.2, 4.6, 0.2);
    add_gazebo_box(-2.2,  0.0, 0.2, 4.6);
    add_gazebo_box( 2.2,  0.0, 0.2, 4.6);
    add_gazebo_box( 0.0,  0.6, 1.8, 3.0);
    g_sim.preset_ascii =
      "##############\n"
      "#..########..#\n"
      "#..########..#\n"
      "#..########..#\n"
      "#..########..#\n"
      "#..########..#\n"
      "#..########..#\n"
      "#..########..#\n"
      "#..########..#\n"
      "#..########..#\n"
      "#..########..#\n"
      "#............#\n"
      "#............#\n"
      "##############\n";
  }

  g_sim.nav_grid_ox = g_sim.grid_ox;
  g_sim.nav_grid_oy = g_sim.grid_oy;
  g_sim.world.place(g_sim.spawn_x, g_sim.spawn_y, 0.0);
  g_sim.world_trail.push_back({g_sim.world.x, g_sim.world.y});
}

void escape_json(const std::string &in, std::string &out) {
  out.push_back('"');
  for (char c : in) {
    if (c == '"') out += "\\\"";
    else if (c == '\\') out += "\\\\";
    else if (c == '\n') out += "\\n";
    else if (c == '\r') {}
    else if ((unsigned char)c >= 32) out.push_back(c);
  }
  out.push_back('"');
}

} /* namespace */

extern "C" {

EXPORT void sim_init(const char *world_name) {
  build_world(world_name ? std::string(world_name) : std::string("u_shape"));
  ultra_config_t cfg = make_sim_cfg(false);
  ultra_hal_t hal = make_hal();
  ultra_begin(&cfg, &hal);
  ultra_map_alloc(cfg.map_size);
  push_log("[WEB_SIM] Initialized C++17 core + ROS2 Gazebo world & sensor mounts");
}

EXPORT void sim_start_map(void) {
  build_world(g_sim.current_world);
  ultra_config_t cfg = make_sim_cfg(false);
  ultra_hal_t hal = make_hal();
  ultra_begin(&cfg, &hal);
  ultra_map_alloc(cfg.map_size);
  ultra_set_mode(ULTRA_MODE_MAP_OFFLINE);
}

EXPORT bool sim_load_custom_map(const char *ascii) {
  auto reject = [&](const char *reason) {
    g_sim.upload_err = reason;
    std::string msg = std::string("[WEB_SIM] Upload rejected: ") + reason;
    push_log(msg.c_str());
    return false;
  };
  if (!ascii || !*ascii) return reject("empty file");
  if (std::strlen(ascii) > 32768) return reject("file exceeds 32 KB limit");

  std::vector<std::string> raw_lines;
  const char *p = ascii;
  while (*p) {
    const char *eol = std::strchr(p, '\n');
    size_t len = eol ? (size_t)(eol - p) : std::strlen(p);
    while (len > 0 && (p[len - 1] == '\r' || p[len - 1] == ' ' || p[len - 1] == '\t')) len--;
    if (len > 0) {
      std::string row(p, len);
      for (char ch : row) {
        if (ch != '?' && ch != '.' && ch != '#') {
          return reject("invalid character (only '?', '.', '#' allowed)");
        }
      }
      raw_lines.push_back(std::move(row));
    }
    if (!eol) break;
    p = eol + 1;
  }
  if (raw_lines.empty()) return reject("no map rows found");

  int minx = 1 << 30, maxx = -1, miny = 1 << 30, maxy = -1;
  for (int y = 0; y < (int)raw_lines.size(); ++y) {
    for (int x = 0; x < (int)raw_lines[y].size(); ++x) {
      char c = raw_lines[y][x];
      if (c == '.' || c == '#') {
        if (x < minx) minx = x;
        if (x > maxx) maxx = x;
        if (y < miny) miny = y;
        if (y > maxy) maxy = y;
      }
    }
  }
  if (maxx < 0) return reject("map has no '.' or '#' cells");
  int cols = maxx - minx + 1;
  int rows = maxy - miny + 1;
  if (cols < 3 || rows < 3) return reject("map must be at least 3x3 cells");
  if (cols > 64 || rows > 64) return reject("trimmed map exceeds 64x64 limit");

  std::vector<std::string> grid(rows, std::string(cols, '?'));
  int free_count = 0;
  for (int y = 0; y < rows; ++y) {
    const std::string &src = raw_lines[miny + y];
    for (int x = 0; x < cols; ++x) {
      int sx = minx + x;
      if (sx < (int)src.size()) {
        grid[y][x] = src[sx];
        if (src[sx] == '.') free_count++;
      }
    }
  }
  if (free_count < 2) return reject("map needs at least 2 free (.) cells");

  /* Topological guardrail: every free (.) cell must be enclosed (no out-of-bounds or '?') */
  const int dx4[4] = {1, -1, 0, 0}, dy4[4] = {0, 0, 1, -1};
  for (int y = 0; y < rows; ++y) {
    for (int x = 0; x < cols; ++x) {
      if (grid[y][x] != '.') continue;
      if (x == 0 || x == cols - 1 || y == 0 || y == rows - 1) {
        return reject("free (.) cells cannot touch the outer map edge (enclose with '#')");
      }
      for (int k = 0; k < 4; ++k) {
        char nb = grid[y + dy4[k]][x + dx4[k]];
        if (nb == '?') {
          return reject("free (.) cells cannot border unknown ('?') — enclose room with '#'");
        }
      }
    }
  }

  /* Find largest 4-connected free component and pick its top-leftmost cell as spawn */
  std::vector<int> comp_id(rows * cols, -1);
  int best_size = 0, best_sx = -1, best_sy = -1, cid = 0;
  std::vector<std::pair<int, int>> q;
  for (int y = 0; y < rows; ++y) {
    for (int x = 0; x < cols; ++x) {
      if (grid[y][x] != '.' || comp_id[y * cols + x] >= 0) continue;
      q.clear();
      q.push_back({x, y});
      comp_id[y * cols + x] = cid;
      for (size_t qi = 0; qi < q.size(); ++qi) {
        int cx = q[qi].first, cy = q[qi].second;
        for (int k = 0; k < 4; ++k) {
          int nx = cx + dx4[k], ny = cy + dy4[k];
          if (nx >= 0 && nx < cols && ny >= 0 && ny < rows &&
              grid[ny][nx] == '.' && comp_id[ny * cols + nx] < 0) {
            comp_id[ny * cols + nx] = cid;
            q.push_back({nx, ny});
          }
        }
      }
      if ((int)q.size() > best_size) {
        best_size = (int)q.size();
        best_sx = x;
        best_sy = y;
      }
      cid++;
    }
  }
  if (best_size < 2 || best_sx < 0) return reject("no connected >=2-cell free region found");

  std::string trimmed_ascii;
  for (int y = 0; y < rows; ++y) {
    trimmed_ascii += grid[y];
    trimmed_ascii += '\n';
  }

  g_sim.custom_map_mode = true;
  g_sim.upload_err.clear();
  g_sim.rects.clear();
  g_sim.dynamic_blocks.clear();
  g_sim.world_trail.clear();
  g_sim.tick_count = 0;
  g_sim.cmd_lin = 0.0f;
  g_sim.cmd_ang = 0.0f;
  g_sim.target_x = -1;
  g_sim.target_y = -1;

  g_sim.preset_ascii = trimmed_ascii;
  g_sim.world_xmin = 0.0;
  g_sim.world_ymin = 0.0;
  g_sim.world_xmax = cols * 0.30;
  g_sim.world_ymax = rows * 0.30;
  g_sim.grid_ox = 0.0;
  g_sim.grid_oy = 0.0;
  g_sim.nav_grid_ox = 0.0;
  g_sim.nav_grid_oy = 0.0;
  g_sim.nav_origin_x = best_sx;
  g_sim.nav_origin_y = best_sy;
  g_sim.spawn_x = (best_sx + 0.5) * 0.30;
  g_sim.spawn_y = (best_sy + 0.5) * 0.30;

  /* Build physical walls for '#' cells, insetting exposed faces by 0.06m so tight 1-cell
   * corridors remain >0.15m clear of wall faces while adjacent '#' cells stay seamless. */
  const double inset = 0.06;
  for (int y = 0; y < rows; ++y) {
    for (int x = 0; x < cols; ++x) {
      if (grid[y][x] != '#') continue;
      double x0 = x * 0.30 + ((x > 0 && grid[y][x - 1] == '#') ? 0.0 : inset);
      double x1 = (x + 1) * 0.30 - ((x + 1 < cols && grid[y][x + 1] == '#') ? 0.0 : inset);
      double y0 = y * 0.30 + ((y > 0 && grid[y - 1][x] == '#') ? 0.0 : inset);
      double y1 = (y + 1) * 0.30 - ((y + 1 < rows && grid[y + 1][x] == '#') ? 0.0 : inset);
      g_sim.rects.push_back({x0, y0, x1, y1});
    }
  }

  g_sim.world.place(g_sim.spawn_x, g_sim.spawn_y, 0.0);
  g_sim.world_trail.push_back({g_sim.world.x, g_sim.world.y});

  ultra_config_t ncfg = make_sim_cfg(true);
  ultra_hal_t hal = make_hal();
  ultra_begin(&ncfg, &hal);
  if (!ultra_nav_load_map(g_sim.preset_ascii.c_str())) {
    return reject("ultra_nav_load_map rejected custom grid");
  }
  ultra_set_mode(ULTRA_MODE_NAV);
  ultra_update();
  ultra_nav_set_position(best_sx, best_sy, 0.0f);

  char okmsg[128];
  std::snprintf(okmsg, sizeof(okmsg),
                "[WEB_SIM] Loaded custom %dx%d map (%d free cells), spawned at (%d,%d)",
                cols, rows, free_count, best_sx, best_sy);
  push_log(okmsg);
  return true;
}

EXPORT bool sim_switch_to_nav(void) {
  ultra_status_t st{};
  ultra_get_status(&st);

  if (st.mode == ULTRA_MODE_NAV) {
    const char *cur = ultra_nav_state_name(st.state);
    if (cur && std::strcmp(cur, "IDLE") != 0 && std::strcmp(cur, "ARRIVED") != 0 &&
        std::strcmp(cur, "STOPPED") != 0) {
      ultra_nav_stop();
      g_sim.cmd_lin = 0.0f;
      g_sim.cmd_ang = 0.0f;
      g_sim.target_x = -1;
      g_sim.target_y = -1;
    }
    return true;
  }

  ultra_config_t ncfg = make_sim_cfg(true);
  ultra_apply_config(&ncfg);

  const char *sname = ultra_state_name(st.state);
  bool mapped_complete = (st.mode == ULTRA_MODE_MAP_OFFLINE && sname && std::strcmp(sname, "STOPPED") == 0);

  if (mapped_complete) {
    uint16_t gw = 0, gh = 0;
    const uint8_t *packed = ultra_get_grid_packed(&gw, &gh);
    int minx = gw, miny = gh;
    if (packed) {
      for (int y = 0; y < (int)gh; ++y) {
        for (int x = 0; x < (int)gw; ++x) {
          size_t i = (size_t)y * gw + (size_t)x;
          uint8_t v = (packed[i >> 2] >> ((i & 3u) * 2u)) & 0x3u;
          if (v != CELL_UNKNOWN) {
            if (x < minx) minx = x;
            if (y < miny) miny = y;
          }
        }
      }
    }
    if (minx < (int)gw && ultra_nav_use_current_map()) {
      int px = st.cell_x - minx;
      int py = st.cell_y - miny;
      /* Map cell (px, py) directly to current physical world position for exact 1:1 click mapping */
      g_sim.nav_grid_ox = g_sim.world.x - (px + 0.5) * 0.30;
      g_sim.nav_grid_oy = g_sim.world.y - (py + 0.5) * 0.30;
      ultra_set_mode(ULTRA_MODE_NAV);
      ultra_update();
      ultra_nav_set_position(px, py, static_cast<float>(g_sim.world.yaw));
      g_sim.target_x = -1;
      g_sim.target_y = -1;
      push_log("[WEB_SIM] Adopted completed map directly into UltraNavCore");
      return true;
    }
  }

  if (!ultra_nav_load_map(g_sim.preset_ascii.c_str()))
    return false;
  g_sim.world.place(g_sim.spawn_x, g_sim.spawn_y, 0.0);
  g_sim.world_trail.clear();
  g_sim.world_trail.push_back({g_sim.world.x, g_sim.world.y});
  g_sim.nav_grid_ox = g_sim.grid_ox;
  g_sim.nav_grid_oy = g_sim.grid_oy;
  ultra_set_mode(ULTRA_MODE_NAV);
  ultra_update();
  ultra_nav_set_position(g_sim.nav_origin_x, g_sim.nav_origin_y, 0.0f);
  g_sim.target_x = -1;
  g_sim.target_y = -1;
  push_log("[WEB_SIM] Loaded ROS2 preset map into UltraNavCore");
  return true;
}

EXPORT bool sim_nav_target(int tx, int ty) {
  if (!ultra_nav_set_target(tx, ty)) {
    g_sim.target_x = -1;
    g_sim.target_y = -1;
    return false;
  }
  g_sim.target_x = tx;
  g_sim.target_y = ty;
  return true;
}

EXPORT bool sim_nav_scan(void) {
  g_sim.target_x = -1;
  g_sim.target_y = -1;
  return ultra_nav_start_scan();
}

EXPORT void sim_pause(void) {
  ultra_request_pause();
}

EXPORT void sim_resume(void) {
  ultra_resume();
}

EXPORT void sim_add_block(double wx, double wy) {
  double gx = std::floor((wx - g_sim.grid_ox) / 0.30);
  double gy = std::floor((wy - g_sim.grid_oy) / 0.30);
  double bx0 = g_sim.grid_ox + gx * 0.30;
  double by0 = g_sim.grid_oy + gy * 0.30;
  double bx1 = bx0 + 0.30;
  double by1 = by0 + 0.30;
  g_sim.dynamic_blocks.push_back({bx0, by0, bx1, by1});
  char msg[96];
  std::snprintf(msg, sizeof(msg), "[WEB_SIM] Dropped dynamic 0.30m obstacle at (%.2f, %.2f)", (bx0 + bx1) * 0.5, (by0 + by1) * 0.5);
  push_log(msg);
}

EXPORT void sim_step(int ticks) {
  if (ticks < 1) ticks = 1;
  if (ticks > 40) ticks = 40;
  for (int i = 0; i < ticks; ++i) {
    ultra_update();
    g_sim.world.step(g_sim.cmd_lin, g_sim.cmd_ang);
    g_sim.tick_count++;
    if (g_sim.tick_count % 3 == 0) {
      if (g_sim.world_trail.empty() ||
          std::hypot(g_sim.world.x - g_sim.world_trail.back().first,
                     g_sim.world.y - g_sim.world_trail.back().second) > 0.04) {
        g_sim.world_trail.push_back({g_sim.world.x, g_sim.world.y});
        if (g_sim.world_trail.size() > 1500)
          g_sim.world_trail.erase(g_sim.world_trail.begin());
      }
    }
    ultra_status_t st{};
    ultra_get_status(&st);
    const char *sname = (st.mode == ULTRA_MODE_NAV)
                          ? ultra_nav_state_name(st.state)
                          : ultra_state_name(st.state);
    if (sname && (std::strcmp(sname, "STOPPED") == 0 || std::strcmp(sname, "ARRIVED") == 0)) {
      g_sim.cmd_lin = 0.0f;
      g_sim.cmd_ang = 0.0f;
      break;
    }
  }
}

EXPORT const char *sim_get_state_json(void) {
  ultra_status_t st{};
  ultra_get_status(&st);
  const char *sname = (st.mode == ULTRA_MODE_NAV)
                        ? ultra_nav_state_name(st.state)
                        : ultra_state_name(st.state);
  if (!sname) sname = "IDLE";

  uint16_t gw = 0, gh = 0;
  const uint8_t *packed = ultra_get_grid_packed(&gw, &gh);

  int32_t path_xy[256];
  int path_n = (st.mode == ULTRA_MODE_NAV) ? ultra_nav_get_path(path_xy, 128) : 0;

  std::string &j = g_sim.json_buf;
  j.clear();
  j.reserve(16384);

  char buf[256];
  j += "{";
  std::snprintf(buf, sizeof(buf), "\"world\":\"%s\",\"mode\":%d,\"state\":\"%s\",\"ticks\":%u,",
                g_sim.current_world.c_str(), (int)st.mode, sname, (unsigned)g_sim.tick_count);
  j += buf;
  std::snprintf(buf, sizeof(buf), "\"wx\":%.3f,\"wy\":%.3f,\"wyaw\":%.4f,\"odom\":%.3f,",
                g_sim.world.x, g_sim.world.y, g_sim.world.yaw, g_sim.world.odom_m);
  j += buf;
  double act_ox = g_sim.nav_grid_ox, act_oy = g_sim.nav_grid_oy;
  if (st.mode != ULTRA_MODE_NAV && gw > 0 && gh > 0) {
    act_ox = g_sim.spawn_x - ((int)(gw / 2) + 0.5) * 0.30;
    act_oy = g_sim.spawn_y - ((int)(gh / 2) + 0.5) * 0.30;
  }
  std::snprintf(buf, sizeof(buf), "\"bounds\":[%.2f,%.2f,%.2f,%.2f],\"grid_origin\":[%.3f,%.3f],\"nav_origin\":[%.3f,%.3f],\"active_grid_origin\":[%.3f,%.3f],",
                g_sim.world_xmin, g_sim.world_ymin, g_sim.world_xmax, g_sim.world_ymax,
                g_sim.grid_ox, g_sim.grid_oy, g_sim.nav_grid_ox, g_sim.nav_grid_oy,
                act_ox, act_oy);
  j += buf;
  std::snprintf(buf, sizeof(buf), "\"cell\":[%d,%d],\"hdg\":%.1f,\"lin\":%.2f,\"ang\":%.2f,",
                (int)st.cell_x, (int)st.cell_y, st.heading_deg, st.cmd_lin, st.cmd_ang);
  j += buf;
  std::snprintf(buf, sizeof(buf), "\"us\":[%.2f,%.2f,%.2f,%.2f,%.2f],\"mapped\":%u,\"nav_arrived\":%s,\"target\":[%d,%d],",
                st.us_m[0], st.us_m[1], st.us_m[2], st.us_m[3], st.us_m[4],
                (unsigned)st.blocks_mapped, st.nav_arrived ? "true" : "false",
                g_sim.target_x, g_sim.target_y);
  j += buf;

  j += "\"rects\":[";
  for (size_t i = 0; i < g_sim.rects.size(); ++i) {
    if (i) j += ",";
    std::snprintf(buf, sizeof(buf), "[%.2f,%.2f,%.2f,%.2f]",
                  g_sim.rects[i].x0, g_sim.rects[i].y0, g_sim.rects[i].x1, g_sim.rects[i].y1);
    j += buf;
  }
  j += "],\"dyn\":[";
  for (size_t i = 0; i < g_sim.dynamic_blocks.size(); ++i) {
    if (i) j += ",";
    std::snprintf(buf, sizeof(buf), "[%.2f,%.2f,%.2f,%.2f]",
                  g_sim.dynamic_blocks[i].x0, g_sim.dynamic_blocks[i].y0,
                  g_sim.dynamic_blocks[i].x1, g_sim.dynamic_blocks[i].y1);
    j += buf;
  }
  j += "],\"trail\":[";
  for (size_t i = 0; i < g_sim.world_trail.size(); ++i) {
    if (i) j += ",";
    std::snprintf(buf, sizeof(buf), "[%.2f,%.2f]", g_sim.world_trail[i].first, g_sim.world_trail[i].second);
    j += buf;
  }
  j += "],\"path\":[";
  for (int i = 0; i < path_n; ++i) {
    if (i) j += ",";
    std::snprintf(buf, sizeof(buf), "[%d,%d]", (int)path_xy[2 * i], (int)path_xy[2 * i + 1]);
    j += buf;
  }
  j += "],";

  std::snprintf(buf, sizeof(buf), "\"gw\":%u,\"gh\":%u,\"grid\":\"", (unsigned)gw, (unsigned)gh);
  j += buf;
  if (packed && gw > 0 && gh > 0) {
    for (int y = 0; y < (int)gh; ++y) {
      for (int x = 0; x < (int)gw; ++x) {
        size_t i = (size_t)y * gw + (size_t)x;
        uint8_t v = (packed[i >> 2] >> ((i & 3u) * 2u)) & 0x3u;
        j.push_back(v == CELL_WALL ? '#' : (v == CELL_FREE ? '.' : '?'));
      }
    }
  }
  j += "\",\"upload_err\":";
  escape_json(g_sim.upload_err, j);
  j += ",\"logs\":[";
  size_t lstart = (g_sim.logs.size() > 120) ? (g_sim.logs.size() - 120) : 0;
  for (size_t i = lstart; i < g_sim.logs.size(); ++i) {
    if (i > lstart) j += ",";
    escape_json(g_sim.logs[i], j);
  }
  j += "]}";
  return j.c_str();
}

} /* extern "C" */

#ifndef __EMSCRIPTEN__
#include <iostream>
int main() {
  std::ios::sync_with_stdio(false);
  std::cin.tie(nullptr);
  sim_init("u_shape");
  std::string cmd;
  while (std::getline(std::cin, cmd)) {
    if (cmd.rfind("INIT ", 0) == 0) {
      sim_init(cmd.c_str() + 5);
    } else if (cmd == "MAP") {
      sim_start_map();
    } else if (cmd == "NAV") {
      sim_switch_to_nav();
    } else if (cmd.rfind("TARGET ", 0) == 0) {
      int tx = 1, ty = 1;
      if (std::sscanf(cmd.c_str() + 7, "%d %d", &tx, &ty) == 2)
        sim_nav_target(tx, ty);
    } else if (cmd == "SCAN") {
      sim_nav_scan();
    } else if (cmd == "PAUSE") {
      sim_pause();
    } else if (cmd == "RESUME") {
      sim_resume();
    } else if (cmd.rfind("OBS ", 0) == 0) {
      double ox = 0.0, oy = 0.0;
      if (std::sscanf(cmd.c_str() + 4, "%lf %lf", &ox, &oy) == 2)
        sim_add_block(ox, oy);
    } else if (cmd.rfind("STEP ", 0) == 0) {
      int n = 1;
      std::sscanf(cmd.c_str() + 5, "%d", &n);
      sim_step(n);
    } else if (cmd.rfind("UPLOAD_HEX ", 0) == 0) {
      const char *hx = cmd.c_str() + 11;
      std::string decoded;
      for (size_t i = 0; hx[i] && hx[i + 1]; i += 2) {
        unsigned int v = 0;
        if (std::sscanf(hx + i, "%2x", &v) == 1) decoded.push_back((char)v);
      }
      sim_load_custom_map(decoded.c_str());
    } else if (cmd == "QUIT") {
      break;
    }
    std::cout << sim_get_state_json() << "\n" << std::flush;
  }
  return 0;
}
#endif
