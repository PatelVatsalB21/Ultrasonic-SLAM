/* world_sim.h — HOST-ONLY test world for the harness (NOT part of the core).
 *
 * A 2-D world of axis-aligned wall SEGMENTS + a virtual diff-drive robot backing the
 * ultra_hal_t inputs, so the core can be driven end-to-end without ROS/Gazebo and its map
 * compared to the sim (docs/15 §2). Host-only -> MAY use STL.
 *
 * Geometry is a set of segments (vertical x=c over y∈[a,b], or horizontal y=c over x∈[a,b]),
 * so non-convex rooms (u_shape = room minus a block) work, not just rectangles.
 *
 * Robot ground-truth pose (x,y,yaw) integrates the commanded (lin,ang) at dt=ULTRA_TIMER_MS/
 * 1000 (unicycle, mirrors Gazebo diff_drive). odom_m is the SIGNED forward-distance integral.
 * range(mount) ray-casts from the robot CENTRE to the nearest segment, with the docs/09 §4.3
 * sentinels (max sensor range 4.0 m -> OPEN). Mount offsets ignored for now.
 */
#ifndef WORLD_SIM_H
#define WORLD_SIM_H

#include "ultra_types.h"
#include <cmath>
#include <vector>

namespace harness {

static const double SIM_PI = 3.14159265358979323846;
static const double SIM_SENSOR_MAX_M = 4.0;

inline double mountAngle(ultra_sensor_id_t s) {
  switch (s) {
  case US_FRONT:       return 0.0;
  case US_FRONT_LEFT:  return +SIM_PI / 4.0;
  case US_FRONT_RIGHT: return -SIM_PI / 4.0;
  case US_LEFT:        return +SIM_PI / 2.0;
  case US_RIGHT:       return -SIM_PI / 2.0;
  default:             return 0.0;
  }
}

/* Axis-aligned wall segment. vertical: x=c, y∈[lo,hi]; horizontal: y=c, x∈[lo,hi]. */
struct Seg {
  bool vertical;
  double c, lo, hi;
};

class SimWorld {
public:
  double x = 0.0, y = 0.0, yaw = 0.0;
  double odom_m = 0.0;

  /* Default: a 4x4 room with the robot centred (used by the unit tests). */
  SimWorld() { initRoom(4.0, 4.0, 2.0, 2.0, 0.0); }

  /* Rectangular room [0,W]x[0,H] (the convex case). */
  void initRoom(double w_m, double h_m, double sx, double sy, double syaw) {
    segs_.clear();
    addV(0.0, 0.0, h_m);
    addV(w_m, 0.0, h_m);
    addH(0.0, 0.0, w_m);
    addH(h_m, 0.0, w_m);
    place(sx, sy, syaw);
  }

  /* General room rectangle [x0,x1]x[y0,y1] with no interior obstacles. */
  void initRect(double x0, double y0, double x1, double y1, double sx, double sy,
                double syaw) {
    segs_.clear();
    addRect(x0, y0, x1, y1);
    place(sx, sy, syaw);
  }

  /* Add an interior solid block [bx0,bx1]x[by0,by1] (its faces become walls). */
  void addBlock(double bx0, double by0, double bx1, double by1) {
    addRect(bx0, by0, bx1, by1);
  }

  void place(double sx, double sy, double syaw) {
    x = sx;
    y = sy;
    yaw = norm(syaw);
    odom_m = 0.0;
  }

  void step(double lin, double ang) {
    const double dt = ULTRA_TIMER_MS / 1000.0;
    x += lin * std::cos(yaw) * dt;
    y += lin * std::sin(yaw) * dt;
    yaw = norm(yaw + ang * dt);
    odom_m += lin * dt;
  }

  double range(double mount) const {
    const double a = yaw + mount;
    const double dx = std::cos(a), dy = std::sin(a);
    double best = 1e30;
    for (const Seg &s : segs_)
      hitSeg(s, dx, dy, best);
    if (best > SIM_SENSOR_MAX_M)
      return ULTRA_RANGE_OPEN_M;
    if (best < ULTRA_RANGE_MIN_VALID_M)
      return ULTRA_RANGE_WALL_M;
    return best;
  }

private:
  std::vector<Seg> segs_;

  void addV(double c, double lo, double hi) { segs_.push_back({true, c, lo, hi}); }
  void addH(double c, double lo, double hi) { segs_.push_back({false, c, lo, hi}); }
  void addRect(double x0, double y0, double x1, double y1) {
    addV(x0, y0, y1);
    addV(x1, y0, y1);
    addH(y0, x0, x1);
    addH(y1, x0, x1);
  }

  void hitSeg(const Seg &s, double dx, double dy, double &best) const {
    if (s.vertical) {
      if (std::fabs(dx) < 1e-12) return;
      const double t = (s.c - x) / dx;
      if (t <= 1e-9 || t >= best) return;
      const double hy = y + t * dy;
      if (hy >= s.lo - 1e-9 && hy <= s.hi + 1e-9) best = t;
    } else {
      if (std::fabs(dy) < 1e-12) return;
      const double t = (s.c - y) / dy;
      if (t <= 1e-9 || t >= best) return;
      const double hx = x + t * dx;
      if (hx >= s.lo - 1e-9 && hx <= s.hi + 1e-9) best = t;
    }
  }

  static double norm(double a) {
    while (a > SIM_PI) a -= 2.0 * SIM_PI;
    while (a <= -SIM_PI) a += 2.0 * SIM_PI;
    return a;
  }
};

/* Build the u_shape world from worlds/u_shape.world: 4x4 m room (x,y in [-2,2]) with a
 * central block x∈[-1,1], y∈[-1,2] attached to the top wall (a downward-opening U). Robot
 * spawns at the launch `spawns` pose (-1.5, 1.8, yaw 0). */
inline void initUShape(SimWorld &w) {
  w.initRect(-2.0, -2.0, 2.0, 2.0, -1.5, 1.8, 0.0);
  w.addBlock(-1.0, -1.0, 1.0, 2.0);
}

} /* namespace harness */

#endif /* WORLD_SIM_H */
