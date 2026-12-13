/* ultra_lattice.h — pose<->cell coordinate transforms (C++ internal).
 *
 * Transcribed BIT-FOR-BIT from ultra_mapper.hpp poseToCell() / cellToIdealPose().
 * Uses DOUBLE math deliberately, for exact parity with the sim during the harness
 * map-diff gate (docs/15 §2). Any double->float optimization comes LATER, only behind
 * the float gate — not now.
 *
 * Frame convention (docs/01 §5):
 *   grid +X = along initial_yaw  (the sweep axis)
 *   grid +Y = 90 deg left of initial_yaw (the step-down axis)
 * The grid origin cell (origin_x, origin_y) corresponds to world pose (pose_start_*).
 */
#ifndef ULTRA_LATTICE_H
#define ULTRA_LATTICE_H

#include <math.h>

struct UltraLattice {
  double pose_start_x = 0.0; /* world pose that maps to the origin cell */
  double pose_start_y = 0.0;
  double initial_yaw = 0.0;  /* heading that defines grid +X */
  double oneblock_m = 0.30;  /* metres per cell */
  int origin_x = 0;          /* grid cell of pose_start */
  int origin_y = 0;

  /* World pose -> grid cell (rounds to the nearest lattice cell). */
  void poseToCell(double pose_x, double pose_y, int &cx, int &cy) const {
    const double dwx = pose_x - pose_start_x;
    const double dwy = pose_y - pose_start_y;
    const double c = cos(initial_yaw), s = sin(initial_yaw);
    const double fwd = dwx * c + dwy * s;   /* along heading  -> grid +X */
    const double left = -dwx * s + dwy * c; /* 90 left        -> grid +Y */
    const double inv = (oneblock_m > 1e-6) ? (1.0 / oneblock_m) : 0.0;
    cx = origin_x + static_cast<int>(lround(fwd * inv));
    cy = origin_y + static_cast<int>(lround(left * inv));
  }

  /* Inverse: the world pose of the exact CENTRE of grid cell (cx, cy). */
  void cellToIdealPose(int cx, int cy, double &ix, double &iy) const {
    const double fwd = (cx - origin_x) * oneblock_m;
    const double left = (cy - origin_y) * oneblock_m;
    const double c = cos(initial_yaw), s = sin(initial_yaw);
    const double dwx = fwd * c - left * s;
    const double dwy = fwd * s + left * c;
    ix = pose_start_x + dwx;
    iy = pose_start_y + dwy;
  }
};

#endif /* ULTRA_LATTICE_H */
