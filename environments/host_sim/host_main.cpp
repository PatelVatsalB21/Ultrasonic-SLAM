/* host_main.cpp — host harness entry (PlatformIO `native` env + CMake fallback).
 *
 * Verifies the extracted core modules WITHOUT ROS. As more of the algorithm is ported
 * (docs/10 Phase 1), this grows toward driving whole scripted worlds and diffing the
 * map against the sim (docs/15 §2). For now it unit-tests the first two bricks:
 *   - UltraGrid    (2-bit packed occupancy grid)        ultra_grid.h
 *   - UltraLattice (pose<->cell transforms, sim-parity) ultra_lattice.h
 *
 * Exit code 0 = all pass; nonzero = a check failed. ASCII-only output (Windows console).
 */
#include "ultra_api.h"
#include "ultra_blockgate.h"
#include "ultra_grid.h"
#include "ultra_hybrid.h"
#include "ultra_lattice.h"
#include "ultra_mapper_core.h"
#include "ultra_nav_core.h"
#include "ultra_pose.h"
#include "ultra_sensor.h"
#include "ultra_types.h"

#include "world_sim.h" /* host-only test world (ray-cast HAL + kinematics) */

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <utility>
#include <vector>

/* Local PI — do NOT rely on M_PI (hidden under strict -std=c++17 / MSVC). */
static const double kPi = 3.14159265358979323846;

static int g_fail = 0;
#define CHECK(cond)                                                            \
  do {                                                                         \
    if (!(cond)) {                                                             \
      std::printf("  FAIL (line %d): %s\n", __LINE__, #cond);                  \
      ++g_fail;                                                                \
    }                                                                          \
  } while (0)

/* ── Brick 1: packed grid ─────────────────────────────────────────────────── */
static void testGrid() {
  std::printf("[grid] 2-bit packed occupancy grid\n");

  /* packing size: 10x10 = 100 cells / 4 = 25 bytes */
  CHECK(UltraGrid::bytesFor(10, 10) == 25u);
  CHECK(UltraGrid::bytesFor(1, 1) == 1u);
  CHECK(UltraGrid::bytesFor(8, 1) == 2u);

  /* init rejects an undersized buffer */
  uint8_t small[5];
  UltraGrid bad;
  CHECK(bad.init(10, 10, small, sizeof(small)) == false);

  /* a 16x16 grid (64 bytes) — exercise set/get against a reference int array */
  uint8_t buf[UltraGrid::bytesFor(16, 16)];
  UltraGrid g;
  CHECK(g.init(16, 16, buf, sizeof(buf)) == true);
  CHECK(g.width() == 16 && g.height() == 16);
  CHECK(g.count(CELL_UNKNOWN) == 256u); /* cleared to UNKNOWN */

  uint8_t ref[16][16];
  for (int y = 0; y < 16; ++y)
    for (int x = 0; x < 16; ++x)
      ref[y][x] = CELL_UNKNOWN;

  /* deterministic pseudo-pattern of 0/1/2 writes */
  for (int y = 0; y < 16; ++y)
    for (int x = 0; x < 16; ++x) {
      uint8_t v = static_cast<uint8_t>((x * 3 + y * 7) % 3); /* 0,1,2 */
      g.set(x, y, v);
      ref[y][x] = v;
    }
  bool packed_matches_ref = true;
  for (int y = 0; y < 16; ++y)
    for (int x = 0; x < 16; ++x)
      if (g.get(x, y) != ref[y][x])
        packed_matches_ref = false;
  CHECK(packed_matches_ref);

  /* counts agree with the reference */
  uint32_t rf = 0, rw = 0, ru = 0;
  for (int y = 0; y < 16; ++y)
    for (int x = 0; x < 16; ++x) {
      if (ref[y][x] == CELL_FREE)
        ++rf;
      else if (ref[y][x] == CELL_WALL)
        ++rw;
      else
        ++ru;
    }
  CHECK(g.count(CELL_FREE) == rf);
  CHECK(g.count(CELL_WALL) == rw);
  CHECK(g.count(CELL_UNKNOWN) == ru);

  /* out-of-bounds: get returns UNKNOWN, set is a no-op (no crash) */
  CHECK(g.get(-1, 0) == CELL_UNKNOWN);
  CHECK(g.get(16, 0) == CELL_UNKNOWN);
  CHECK(g.get(0, 16) == CELL_UNKNOWN);
  g.set(-1, -1, CELL_WALL);
  g.set(100, 100, CELL_WALL);
  CHECK(g.count(CELL_FREE) + g.count(CELL_WALL) + g.count(CELL_UNKNOWN) == 256u);

  /* overwrite within a shared byte doesn't corrupt neighbours */
  g.clear(CELL_UNKNOWN);
  g.set(0, 0, CELL_WALL); /* cells 0..3 share byte 0 */
  g.set(1, 0, CELL_FREE);
  g.set(2, 0, CELL_WALL);
  CHECK(g.get(0, 0) == CELL_WALL);
  CHECK(g.get(1, 0) == CELL_FREE);
  CHECK(g.get(2, 0) == CELL_WALL);
  CHECK(g.get(3, 0) == CELL_UNKNOWN);
}

/* ── Brick 2: lattice (pose<->cell), parity with ultra_mapper.hpp ─────────── */
static void testLattice() {
  std::printf("[lattice] pose<->cell transforms (double, sim-parity)\n");

  UltraLattice L;
  L.oneblock_m = 0.30;
  L.origin_x = 5;
  L.origin_y = 5;
  L.pose_start_x = 1.000;
  L.pose_start_y = 2.000;

  /* heading 0: grid +X == world +X, grid +Y == world +Y */
  L.initial_yaw = 0.0;
  int cx = 0, cy = 0;
  L.poseToCell(L.pose_start_x, L.pose_start_y, cx, cy);
  CHECK(cx == 5 && cy == 5); /* at the origin pose -> origin cell */

  L.poseToCell(L.pose_start_x + 0.30, L.pose_start_y, cx, cy);
  CHECK(cx == 6 && cy == 5); /* one block along heading -> +1 in X */

  L.poseToCell(L.pose_start_x, L.pose_start_y + 0.60, cx, cy);
  CHECK(cx == 5 && cy == 7); /* two blocks left -> +2 in Y */

  L.poseToCell(L.pose_start_x + 0.14, L.pose_start_y, cx, cy);
  CHECK(cx == 5); /* 0.14 < half a block -> rounds to same cell */

  /* heading +90 deg: grid +X now points along world +Y */
  L.initial_yaw = kPi / 2.0;
  L.poseToCell(L.pose_start_x, L.pose_start_y + 0.30, cx, cy);
  CHECK(cx == 6 && cy == 5);

  /* round-trip: cell -> ideal pose -> cell returns the same cell, any heading */
  for (double yaw = -kPi; yaw < kPi; yaw += 0.37) {
    L.initial_yaw = yaw;
    bool rt_ok = true;
    for (int gy = 0; gy < 10 && rt_ok; ++gy)
      for (int gx = 0; gx < 10 && rt_ok; ++gx) {
        double ix, iy;
        int bx, by;
        L.cellToIdealPose(gx, gy, ix, iy);
        L.poseToCell(ix, iy, bx, by);
        if (bx != gx || by != gy)
          rt_ok = false;
      }
    CHECK(rt_ok);
  }
}

/* ── Brick 3: sensor reduction, parity with medianRange() ─────────────────── */
/* tolerance ~1e-6: tight enough to catch real errors, loose enough for values that
 * originate as float samples (float epsilon ~1.2e-7). */
static bool approx(double a, double b) { return std::fabs(a - b) < 1e-6; }

static void testSensor() {
  std::printf("[sensor] range reduction (medianRange parity)\n");

  const float odd[] = {0.5f, 0.4f, 0.6f}; /* sorted 0.4,0.5,0.6 -> median 0.5 */
  CHECK(approx(ultraReduceRange(odd, 3), 0.5));

  const float even[] = {0.4f, 0.6f}; /* sim returns vals[size/2] = vals[1] = 0.6 */
  CHECK(approx(ultraReduceRange(even, 2), 0.6));

  const float nans[] = {NAN, INFINITY}; /* nothing valid, no clip -> OPEN (10.0) */
  CHECK(approx(ultraReduceRange(nans, 2), (double)ULTRA_RANGE_OPEN_M));

  const float clips[] = {0.01f, 0.015f}; /* all <= 0.02 -> WALL (0.01) */
  CHECK(approx(ultraReduceRange(clips, 2), (double)ULTRA_RANGE_WALL_M));

  const float mix[] = {0.01f, 0.5f, 0.6f, NAN}; /* valid 0.5,0.6 -> 0.6 (clip ignored) */
  CHECK(approx(ultraReduceRange(mix, 4), 0.6));

  CHECK(approx(ultraReduceRange(nullptr, 0), (double)ULTRA_RANGE_OPEN_M)); /* empty */
}

/* ── Brick 4: pose integrator, parity with onOdom() (scalar form) ─────────── */
static void testPose() {
  std::printf("[pose] continuous pose integrator (onOdom parity, scalar)\n");

  UltraPoseIntegrator P;
  P.update(5.0, 0.0); /* 1st: enc ref = 5.0, pose stays (0,0), origin not set */
  CHECK(approx(P.pose_x, 0.0) && approx(P.pose_y, 0.0));
  CHECK(P.encValid());

  P.update(5.0, 0.0); /* 2nd: origin set; no motion */
  CHECK(approx(P.pose_x, 0.0) && approx(P.pose_y, 0.0));
  CHECK(approx(P.encDist(), 0.0));

  P.update(5.30, 0.0); /* +0.30 m along heading 0 -> +x */
  CHECK(approx(P.pose_x, 0.30) && approx(P.pose_y, 0.0));
  CHECK(approx(P.encDist(), 0.30));

  P.update(5.60, kPi / 2.0); /* +0.30 m along heading +90 -> +y */
  CHECK(approx(P.pose_x, 0.30) && approx(P.pose_y, 0.30));
  CHECK(approx(P.encDist(), 0.60));

  P.resetEncoderBlock(5.60); /* block boundary: enc reference re-zeroed */
  CHECK(approx(P.encDist(), 0.0));
  P.update(5.90, kPi / 2.0);
  CHECK(approx(P.encDist(), 0.30));
  CHECK(approx(P.pose_y, 0.60)); /* another +0.30 m along +y */

  /* reverse motion (odom can't go backward, but heading flip integrates back) */
  P.update(6.20, -kPi / 2.0); /* +0.30 m along heading -90 -> -y */
  CHECK(approx(P.pose_y, 0.30));
}

/* grid -> ?/./# text (the map_output.txt format; the unit of the map-diff gate) */
static std::string dumpGridAscii(const UltraGrid &g) {
  std::string out;
  for (uint16_t y = 0; y < g.height(); ++y) {
    for (uint16_t x = 0; x < g.width(); ++x) {
      const uint8_t v = g.get(x, y);
      out += (v == CELL_WALL ? '#' : (v == CELL_FREE ? '.' : '?'));
    }
    out += '\n';
  }
  return out;
}

/* ── Brick 5: the harness world (ray-cast HAL + diff-drive kinematics) ─────── */
static void testWorld() {
  std::printf("[world] SimWorld ray-cast + kinematics\n");
  using harness::mountAngle;
  using harness::SimWorld;

  SimWorld w; /* default 4x4 room, robot centred at (2,2) facing +x */

  /* centre of a 4x4 room: every cardinal beam hits a wall 2.0 m away */
  CHECK(approx(w.range(mountAngle(US_FRONT)), 2.0));
  CHECK(approx(w.range(mountAngle(US_LEFT)), 2.0));
  CHECK(approx(w.range(mountAngle(US_RIGHT)), 2.0));
  /* +45 diagonal from centre hits the corner at 2*sqrt(2) */
  CHECK(approx(w.range(mountAngle(US_FRONT_LEFT)), 2.0 * std::sqrt(2.0)));

  /* beam longer than the sensor max -> OPEN sentinel */
  SimWorld wide;
  wide.initRoom(20.0, 4.0, 2.0, 2.0, 0.0);
  CHECK(approx(wide.range(mountAngle(US_FRONT)), (double)ULTRA_RANGE_OPEN_M));

  /* very close wall -> WALL clip sentinel */
  SimWorld near;
  near.initRoom(4.0, 4.0, 0.005, 2.0, harness::SIM_PI); /* facing -x, 5 mm from x=0 */
  CHECK(approx(near.range(mountAngle(US_FRONT)), (double)ULTRA_RANGE_WALL_M));

  /* kinematics: forward, turn, reverse (dt = 0.05) */
  SimWorld k; /* (2,2,0) */
  k.step(0.5, 0.0);
  CHECK(approx(k.x, 2.025) && approx(k.y, 2.0) && approx(k.odom_m, 0.025));
  CHECK(approx(k.yaw, 0.0));
  k.step(0.0, 1.0);
  CHECK(approx(k.yaw, 0.05));
  SimWorld r; /* reverse decreases signed odom */
  r.step(-0.5, 0.0);
  CHECK(approx(r.x, 1.975) && approx(r.odom_m, -0.025));
}

/* ── Brick 6: grid -> ascii dump (the map-diff unit) ──────────────────────── */
static void testDump() {
  std::printf("[dump] grid -> ?/./# text\n");
  uint8_t buf[UltraGrid::bytesFor(3, 2)];
  UltraGrid g;
  g.init(3, 2, buf, sizeof(buf));
  g.set(0, 0, CELL_WALL);
  g.set(1, 0, CELL_FREE); /* (2,0) stays UNKNOWN */
  g.set(0, 1, CELL_FREE);
  g.set(1, 1, CELL_WALL); /* (2,1) stays UNKNOWN */
  CHECK(dumpGridAscii(g) == std::string("#.?\n.#?\n"));
}

/* ── Brick 7: pose-anchored block gate, parity with the MOVE_FORWARD gate ─── */
static void testBlockGate() {
  std::printf("[blockgate] pose-anchored block gate (poseProgress/blockDone)\n");
  UltraBlockGate g; /* oneblock 0.30, margin 0, enc_target 0.30, safety 1.5, anchored */

  const bool fwd = false, lcv = true, os = true;

  /* forward along heading 0: not done at 0.29 m, done at 0.30 m */
  CHECK(g.blockDone(fwd, lcv, os, 0.29, 0, 0, 0, 0.0, 0.29) == false);
  CHECK(g.blockDone(fwd, lcv, os, 0.30, 0, 0, 0, 0.0, 0.30) == true);

  /* progress is the displacement projected onto the heading */
  CHECK(approx(g.progress(fwd, lcv, os, 0.25, 0, 0, 0, 0.0, 0.25), 0.25));
  CHECK(approx(g.progress(fwd, lcv, os, 0, 0.30, 0, 0, kPi / 2, 0.30), 0.30));

  /* forward brake margin fires the gate early */
  g.forward_brake_margin_m = 0.05; g.step_down_brake_margin_m = 0.05;
  CHECK(approx(g.stopThreshold(false), 0.25));
  CHECK(g.blockDone(fwd, lcv, os, 0.25, 0, 0, 0, 0.0, 0.25) == true);
  g.forward_brake_margin_m = 0.0; g.step_down_brake_margin_m = 0.0;

  /* MOVE_DOWN (down=true) falls back to the raw encoder distance vs enc_block_target */
  CHECK(g.blockDone(true, lcv, os, 5, 5, 0, 0, 0.0, 0.29) == false);
  CHECK(g.blockDone(true, lcv, os, 5, 5, 0, 0, 0.0, 0.30) == true);

  /* runaway safety: heading perpendicular to motion -> prog 0, but enc_dist trips it
   * at oneblock*safety = 0.45 */
  CHECK(g.blockDone(fwd, lcv, os, 0, 0, 0, 0, 0.0, 0.44) == false);
  CHECK(g.blockDone(fwd, lcv, os, 0, 0, 0, 0, 0.0, 0.46) == true);

  /* no valid last-commit pose -> fallback to enc_dist (pose ignored) */
  CHECK(g.blockDone(fwd, false, os, 0.30, 0, 0, 0, 0.0, 0.10) == false);
}

/* ── Brick 8: end-to-end serpentine run (2-D integration test) ─────────────── */
static void testMapperRun() {
  std::printf("[mapper] serpentine integration (sweep a square room -> 2-D FREE region)\n");
  using harness::mountAngle;
  using harness::SimWorld;

  /* ~1.5 x 1.5 m room; robot starts near a corner, facing +x */
  SimWorld w;
  w.initRoom(1.5, 1.5, 0.45, 0.45, 0.0);

  ultra_config_t cfg{};
  cfg.map_size = 24;
  cfg.oneblock_dist_m = 0.30;
  cfg.speed_mps = 0.5;
  cfg.min_safe_dist = 0.30;
  cfg.iterable_dist = 0.40;
  cfg.iterable_dist_find_space = 0.60;
  cfg.side_confirm_ticks = 10;
  cfg.min_safe_dist_front = 0.20;
  cfg.parallel_extra_margin = 0.20;
  cfg.forward_brake_margin_m = 0.0; cfg.step_down_brake_margin_m = 0.015;
  cfg.pose_anchored_blocks = true;
  cfg.lock_perp_axis = true; /* always-lock perp (no drift in exact sim; monitor off here) */
  cfg.yaw_tolerance = 0.05;
  cfg.turn_stable_ticks = 3;
  cfg.turn_kp = 1.2;
  cfg.turn_max_vel = 1.0;
  cfg.turn_creep_zone = 0.15;
  cfg.turn_creep_vel = 0.05;

  uint8_t buf[UltraGrid::bytesFor(24, 24)];
  UltraMapperCore m;
  CHECK(m.begin(cfg, buf, sizeof(buf)));
  m.start();

  int t = 0;
  const int kMaxT = 40000;
  for (; t < kMaxT && m.state() != MapperState::STOPPED; ++t) {
    double us[US_COUNT];
    for (int i = 0; i < US_COUNT; ++i)
      us[i] = w.range(mountAngle((ultra_sensor_id_t)i));
    DriveCmd c = m.step(us, w.yaw, w.odom_m);
    w.step(c.lin, c.ang);
  }

  CHECK(m.state() == MapperState::STOPPED);
  CHECK(t < kMaxT); /* did not time out */

  /* analyse: the serpentine should fill a 2-D region (multiple rows AND columns) */
  const UltraGrid &g = m.grid();
  int freeCount = 0, wallCount = 0;
  int minx = 1 << 30, maxx = -1, miny = 1 << 30, maxy = -1;
  bool rows[64] = {false}, cols[64] = {false};
  for (int y = 0; y < (int)g.height(); ++y)
    for (int x = 0; x < (int)g.width(); ++x) {
      const uint8_t v = g.get(x, y);
      if (v == CELL_FREE) {
        ++freeCount;
        rows[y] = true;
        cols[x] = true;
        if (x < minx) minx = x;
        if (x > maxx) maxx = x;
        if (y < miny) miny = y;
        if (y > maxy) maxy = y;
      } else if (v == CELL_WALL) {
        ++wallCount;
      }
    }
  int nrows = 0, ncols = 0;
  for (int i = 0; i < 64; ++i) {
    if (rows[i]) ++nrows;
    if (cols[i]) ++ncols;
  }
  CHECK(freeCount >= 8); /* a real 2-D sweep, not one row */
  CHECK(nrows >= 3);     /* multiple serpentine rows (MOVE_DOWN worked) */
  CHECK(ncols >= 2);     /* each row spans several columns */
  CHECK(wallCount >= 2); /* side walls marked on multiple rows */

  /* boundary closed: every FREE cell's 4 cardinal neighbours are FREE or WALL (no
   * UNKNOWN) — i.e. markParallelWalls + START/FAR walls enclosed the swept region */
  bool enclosed = true;
  for (int y = 0; y < (int)g.height(); ++y)
    for (int x = 0; x < (int)g.width(); ++x)
      if (g.get(x, y) == CELL_FREE) {
        if (g.get(x + 1, y) == CELL_UNKNOWN || g.get(x - 1, y) == CELL_UNKNOWN ||
            g.get(x, y + 1) == CELL_UNKNOWN || g.get(x, y - 1) == CELL_UNKNOWN)
          enclosed = false;
      }
  CHECK(enclosed);

  std::printf("        ticks=%d free=%d wall=%d rows=%d cols=%d bbox=(%d,%d)-(%d,%d)\n",
              t, freeCount, wallCount, nrows, ncols, minx, miny, maxx, maxy);
  /* build the trimmed map (FREE bbox + 1 wall ring) as ?/./# text */
  std::string got;
  for (int y = miny - 1; y <= maxy + 1; ++y) {
    for (int x = minx - 1; x <= maxx + 1; ++x) {
      const uint8_t v = g.get(x, y);
      got += (v == CELL_WALL ? '#' : (v == CELL_FREE ? '.' : '?'));
    }
    got += '\n';
  }
  for (size_t i = 0, ln = 0; i < got.size(); ++i) { /* echo, indented */
    if (ln == 0)
      std::printf("        ");
    std::putchar(got[i]);
    ln = (got[i] == '\n') ? 0 : ln + 1;
  }

  /* Regression BASELINE lock: a 3x3 FREE room ringed by WALL, diagonal corners UNKNOWN.
   * NOTE: this is the PORT's current output locked as a regression guard — NOT yet the
   * sim's map_output.txt. When a square world is run in the Ubuntu sim, replace this with
   * the sim's trimmed map to turn this into the true map-diff parity gate (docs/15 §2). */
  const std::string baseline = "?###?\n"
                               "#...#\n"
                               "#...#\n"
                               "#...#\n"
                               "?###?\n";
  CHECK(got == baseline);
}

/* ── Brick 9: u_shape — exercises FIND_SPACE on a real non-convex room ─────── */
static void fillUShapeCfg(ultra_config_t &cfg) {
  cfg.map_size = 40;
  cfg.oneblock_dist_m = 0.30;
  cfg.speed_mps = 0.5;
  cfg.min_safe_dist = 0.30;
  cfg.min_safe_dist_front = 0.20;
  cfg.iterable_dist = 0.40;
  cfg.iterable_dist_find_space = 0.60;
  cfg.side_confirm_ticks = 3;
  cfg.parallel_extra_margin = 0.20;
  cfg.forward_brake_margin_m = 0.0; cfg.step_down_brake_margin_m = 0.015;
  cfg.pose_anchored_blocks = true;
  cfg.lock_perp_axis = true; /* always-lock perp (no drift in exact sim; monitor off here) */
  cfg.yaw_tolerance = 0.05;
  cfg.turn_stable_ticks = 3;
  cfg.turn_kp = 1.2;
  cfg.turn_max_vel = 1.0;
  cfg.turn_creep_zone = 0.15;
  cfg.turn_creep_vel = 0.05;
  cfg.use_proportional_turn = true;
  /* EXPLORE_UNKNOWN: physically visit the second arm of the U after the sweep ends. */
  cfg.explore_unknown_enabled = true;
  cfg.explore_pose_anchored = true;
  cfg.explore_turn_penalty = 3;
  cfg.wait_scan_ticks = 3;
  cfg.obstacle_confirm_ticks = 8;
  cfg.pose_gate_enc_safety = 1.5;
  cfg.commit_roundoff = 0.15;
  cfg.free_max_side_dist = 0.70;
  cfg.min_safe_dist_side = 0.20;
}

static void testUShape() {
  std::printf("[u_shape] non-convex room: drive the U, FIND_SPACE + EXPLORE_UNKNOWN\n");
  harness::SimWorld w;
  harness::initUShape(w); /* 4x4 room minus central block; spawn (-1.5,1.8) yaw 0 */

  ultra_config_t cfg{};
  fillUShapeCfg(cfg);
  uint8_t buf[UltraGrid::bytesFor(40, 40)];
  static uint8_t exbuf[UltraMapperCore::exploreScratchBytes(40)];
  UltraMapperCore m;
  CHECK(m.begin(cfg, buf, sizeof(buf)));
  CHECK(m.bindExploreScratch(exbuf, sizeof(exbuf)));
  m.start();

  int t = 0;
  for (; t < 20000 && m.state() != MapperState::STOPPED; ++t) {
    double us[US_COUNT];
    for (int i = 0; i < US_COUNT; ++i)
      us[i] = w.range(harness::mountAngle((ultra_sensor_id_t)i));
    DriveCmd c = m.step(us, w.yaw, w.odom_m);
    w.step(c.lin, c.ang);
  }

  const UltraGrid &g = m.grid();
  int freeCount = 0, wallCount = 0, minx = 1 << 30, maxx = -1, miny = 1 << 30, maxy = -1;
  for (int y = 0; y < (int)g.height(); ++y)
    for (int x = 0; x < (int)g.width(); ++x) {
      const uint8_t v = g.get(x, y);
      if (v != CELL_UNKNOWN) {
        if (x < minx) minx = x;
        if (x > maxx) maxx = x;
        if (y < miny) miny = y;
        if (y > maxy) maxy = y;
      }
      if (v == CELL_FREE) ++freeCount;
      else if (v == CELL_WALL) ++wallCount;
    }

  CHECK(m.state() == MapperState::STOPPED); /* terminated cleanly */
  CHECK(t < 20000);                          /* no runaway */
  CHECK(m.findSpaceUsed());                  /* the U forced a FIND_SPACE backtrack */
  CHECK(m.exploreUsed());                    /* and an EXPLORE_UNKNOWN frontier pass */
  CHECK(freeCount >= 20);                    /* both arms + base mapped (was ~12 with one arm) */

  std::printf("        ticks=%d free=%d wall=%d find_space=%d explore=%d bbox=(%d,%d)-(%d,%d)\n",
              t, freeCount, wallCount, (int)m.findSpaceUsed(), (int)m.exploreUsed(), minx, miny,
              maxx, maxy);
  if (maxx >= minx)
    for (int y = miny; y <= maxy; ++y) {
      std::printf("        ");
      for (int x = minx; x <= maxx; ++x) {
        const uint8_t v = g.get(x, y);
        std::putchar(v == CELL_WALL ? '#' : (v == CELL_FREE ? '.' : '?'));
      }
      std::putchar('\n');
    }
}

/* ── Brick 10: corner-align boot calibration (probe walls -> wall-referenced origin) ── */
static void testCornerAlign() {
  std::printf("[corner_align] boot calibration: probe corner walls -> analytic origin\n");
  using harness::mountAngle;
  using harness::SimWorld;

  SimWorld w;
  w.initRoom(1.5, 1.5, 0.45, 0.45, 0.0); /* robot near a corner, facing +x */

  ultra_config_t cfg{};
  cfg.map_size = 24;
  cfg.oneblock_dist_m = 0.30;
  cfg.speed_mps = 0.5;
  cfg.min_safe_dist = 0.30;
  cfg.iterable_dist = 0.40;
  cfg.iterable_dist_find_space = 0.60;
  cfg.side_confirm_ticks = 3;
  cfg.min_safe_dist_front = 0.20;
  cfg.parallel_extra_margin = 0.20;
  cfg.forward_brake_margin_m = 0.0; cfg.step_down_brake_margin_m = 0.015;
  cfg.pose_anchored_blocks = true;
  cfg.lock_perp_axis = true; /* always-lock perp (no drift in exact sim; monitor off here) */
  cfg.yaw_tolerance = 0.05;
  cfg.turn_stable_ticks = 3;
  cfg.turn_kp = 1.2;
  cfg.turn_max_vel = 1.0;
  cfg.turn_creep_zone = 0.15;
  cfg.turn_creep_vel = 0.05;
  /* enable boot corner-align. mount=0 (harness ray-casts from robot centre); conv 0.35. */
  cfg.corner_align_enable = true;
  cfg.corner_detect_m = 0.60;
  cfg.corner_align_wall_conv_m = 0.35;
  cfg.corner_align_settle_ticks = 3;
  cfg.corner_align_front_mount_m = 0.0;

  uint8_t buf[UltraGrid::bytesFor(24, 24)];
  UltraMapperCore m;
  CHECK(m.begin(cfg, buf, sizeof(buf)));
  m.start();

  bool saw_corner_align = false;
  int t = 0;
  const int kMaxT = 40000;
  for (; t < kMaxT && m.state() != MapperState::STOPPED; ++t) {
    double us[US_COUNT];
    for (int i = 0; i < US_COUNT; ++i)
      us[i] = w.range(mountAngle((ultra_sensor_id_t)i));
    DriveCmd c = m.step(us, w.yaw, w.odom_m);
    if (m.state() == MapperState::CORNER_ALIGN)
      saw_corner_align = true;
    w.step(c.lin, c.ang);
  }

  const UltraGrid &g = m.grid();
  int freeCount = 0;
  for (int y = 0; y < (int)g.height(); ++y)
    for (int x = 0; x < (int)g.width(); ++x)
      if (g.get(x, y) == CELL_FREE)
        ++freeCount;

  CHECK(saw_corner_align);     /* the CORNER_ALIGN state was actually entered */
  CHECK(m.cornerAlignDone());  /* boot calibration completed */
  CHECK(m.state() == MapperState::STOPPED); /* then mapped + terminated cleanly */
  CHECK(t < kMaxT);            /* no runaway */
  CHECK(freeCount >= 4);       /* mapped a real region on the wall-referenced lattice */
  std::printf("        ticks=%d corner_align=%d free=%d\n", t, (int)saw_corner_align, freeCount);
}

/* ── Mapper noise & stall hardening regression (Log 87): 0.55m spike during CORNER_ALIGN,
 * open 1.00m timeout on front sensor with wall_snap_front ON, and stalled MOVE_DOWN turn. */
static void testMapperNoiseAndStallHardening() {
  std::printf("[mapper_hardening] CORNER_ALIGN spike + wall_snap open-cap + MOVE_DOWN stall guard\n");
  using harness::mountAngle;
  using harness::SimWorld;

  /* 1. Room mapping with CORNER_ALIGN 0.55m spike + wall_snap ON + outlier pings */
  SimWorld w;
  w.initRoom(1.5, 1.2, 0.25, 0.25, 0.0); /* close bottom-left corner */

  ultra_config_t cfg{};
  cfg.map_size = 24;
  cfg.oneblock_dist_m = 0.30;
  cfg.speed_mps = 0.5;
  cfg.min_safe_dist = 0.25;
  cfg.iterable_dist = 0.40;
  cfg.iterable_dist_find_space = 0.60;
  cfg.side_confirm_ticks = 3;
  cfg.min_safe_dist_front = 0.20;
  cfg.parallel_extra_margin = 0.05;
  cfg.forward_brake_margin_m = 0.0;
  cfg.step_down_brake_margin_m = 0.0;
  cfg.pose_anchored_blocks = true;
  cfg.lock_perp_axis = true;
  cfg.lock_perp_monitor_enable = true;
  cfg.lock_perp_budget_m = 0.15;
  cfg.wall_snap_enable = true;
  cfg.wall_snap_k = 0.5;
  cfg.wall_snap_min_m = 0.08;
  cfg.wall_snap_max_m = 1.0; /* intentionally == ULTRA_RANGE_OPEN_M to verify 1.00m exclusion */
  cfg.wall_snap_gate_m = 0.5;
  cfg.wall_snap_max_corr_cells = 0.5;
  cfg.wall_snap_front = true;
  cfg.wall_snap_hard_mode = true;
  cfg.wall_snap_hard_k = 0.4;
  cfg.wall_snap_hard_max_gate_rad = 0.12;
  cfg.wall_snap_hard_max_corr_rad = 0.035;
  cfg.yaw_tolerance = 0.03;
  cfg.turn_stable_ticks = 3;
  cfg.turn_kp = 1.2;
  cfg.turn_max_vel = 1.0;
  cfg.turn_creep_zone = 0.18;
  cfg.turn_creep_vel = 0.075;
  cfg.corner_align_enable = true;
  cfg.corner_detect_m = 0.60;
  cfg.corner_align_wall_conv_m = 0.25;
  cfg.corner_align_settle_ticks = 5;
  cfg.corner_align_front_mount_m = 0.0;
  cfg.wait_scan_ticks = 4;
  cfg.obstacle_confirm_ticks = 3;

  static int wall_snap_open_bug_logs = 0;
  wall_snap_open_bug_logs = 0;
  uint8_t buf[UltraGrid::bytesFor(24, 24)];
  UltraMapperCore m;
  m.setLogCallback([](const char *msg) {
    if (std::strstr(msg, "[WALL_SNAP]") && std::strstr(msg, "r=1.000m")) {
      wall_snap_open_bug_logs++;
    }
  });
  CHECK(m.begin(cfg, buf, sizeof(buf)));
  m.start();

  bool injected_ca_spike = false;
  int rows_seen = 0;
  int last_cy = m.cy();
  int t = 0;
  const int kMaxT = 30000;
  for (; t < kMaxT && m.state() != MapperState::STOPPED; ++t) {
    double us[US_COUNT];
    for (int i = 0; i < US_COUNT; ++i)
      us[i] = w.range(mountAngle((ultra_sensor_id_t)i));
    if (m.state() == MapperState::CORNER_ALIGN && !injected_ca_spike && w.yaw < -1.4) {
      us[US_FRONT] = 0.55; /* inject Log 87 CORNER_ALIGN outlier spike */
      injected_ca_spike = true;
    } else if (m.state() == MapperState::MOVE_FORWARD && (t % 19 == 0)) {
      us[US_LEFT] = 0.04; /* periodic single-ping dip */
    }
    DriveCmd c = m.step(us, w.yaw, w.odom_m);
    if (m.cy() != last_cy) {
      rows_seen++;
      last_cy = m.cy();
    }
    w.step(c.lin, c.ang);
  }
  CHECK(injected_ca_spike);
  CHECK(wall_snap_open_bug_logs == 0); /* 1.000m open sentinel never accepted by tryWallSnap */
  CHECK(m.state() == MapperState::STOPPED);
  CHECK(rows_seen >= 2); /* stepped across multiple rows instead of target=0.000m */

  /* 2. Stalled MOVE_DOWN turn (> 10 deg error) switches safely to FIND_SPACE instead of ramming */
  SimWorld w2;
  w2.initRoom(1.5, 1.2, 0.25, 0.25, 0.0);
  ultra_config_t cfg2 = cfg;
  cfg2.corner_align_enable = false;
  static int stall_find_space_logs = 0;
  stall_find_space_logs = 0;
  UltraMapperCore m2;
  m2.setLogCallback([](const char *msg) {
    if (std::strstr(msg, "MOVE_DOWN: turn stalled near corner -> switching to FIND_SPACE")) {
      stall_find_space_logs++;
    }
  });
  CHECK(m2.begin(cfg2, buf, sizeof(buf)));
  m2.start();
  bool reached_move_down = false;
  bool left_move_down_cleanly = false;
  for (int t2 = 0; t2 < 10000 && m2.state() != MapperState::STOPPED; ++t2) {
    double us[US_COUNT];
    for (int i = 0; i < US_COUNT; ++i)
      us[i] = w2.range(mountAngle((ultra_sensor_id_t)i));
    DriveCmd c = m2.step(us, w2.yaw, w2.odom_m);
    if (m2.state() == MapperState::MOVE_DOWN) {
      reached_move_down = true;
      /* Freeze yaw once halfway into the MOVE_DOWN turn (~18 deg shy of +90) to force stall */
      if (w2.yaw > 1.20) {
        w2.step(c.lin, 0.0);
      } else {
        w2.step(c.lin, c.ang);
      }
      CHECK(c.lin <= 0.0); /* must NOT command forward speed into corner when stalled */
      continue;
    }
    if (reached_move_down && m2.state() == MapperState::FIND_SPACE) {
      left_move_down_cleanly = true;
      break;
    }
    w2.step(c.lin, c.ang);
  }
  CHECK(reached_move_down);
  CHECK(left_move_down_cleanly);
  CHECK(stall_find_space_logs == 1);
  std::printf("        ticks=%d rows=%d open_snap_bugs=%d stall_guard=%d\n", t, rows_seen,
              wall_snap_open_bug_logs, stall_find_space_logs);
}

/* ── Brick 11: re-entry — a floating island makes a sweep row re-enter + RE_ENTRY_RECOVERY ─ */
static void testReEntry() {
  std::printf("[re_entry] floating island -> NEXT_ROW re-entry + RE_ENTRY_RECOVERY\n");
  using harness::mountAngle;
  using harness::SimWorld;

  /* 2.1 x 1.5 m room with a floating interior island near the top. A sweep row that passes
   * the island then sees open space continuing in the just-finished direction -> NEXT_ROW
   * re-enters that direction; hitting the far wall triggers RE_ENTRY_RECOVERY to back out. */
  SimWorld w;
  w.initRect(0.0, 0.0, 2.1, 1.5, 0.2, 1.3, 0.0); /* spawn top-left, facing +x */
  w.addBlock(0.6, 0.9, 1.5, 1.2);                /* floating island near the top */

  ultra_config_t cfg{};
  cfg.map_size = 24;
  cfg.oneblock_dist_m = 0.30;
  cfg.speed_mps = 0.5;
  cfg.min_safe_dist = 0.30;
  cfg.iterable_dist = 0.40;
  cfg.iterable_dist_find_space = 0.60;
  cfg.side_confirm_ticks = 3;
  cfg.min_safe_dist_front = 0.20;
  cfg.parallel_extra_margin = 0.20;
  cfg.forward_brake_margin_m = 0.0; cfg.step_down_brake_margin_m = 0.015;
  cfg.pose_anchored_blocks = true;
  cfg.lock_perp_axis = true; /* always-lock perp (no drift in exact sim; monitor off here) */
  cfg.yaw_tolerance = 0.05;
  cfg.turn_stable_ticks = 3;
  cfg.turn_kp = 1.2;
  cfg.turn_max_vel = 1.0;
  cfg.turn_creep_zone = 0.15;
  cfg.turn_creep_vel = 0.05;
  cfg.reentry_hysteresis = 0.10;
  cfg.wait_scan_ticks = 3;
  cfg.explore_unknown_enabled = true;
  cfg.explore_pose_anchored = true;
  cfg.explore_turn_penalty = 3;
  cfg.obstacle_confirm_ticks = 8;
  cfg.pose_gate_enc_safety = 1.5;
  cfg.commit_roundoff = 0.15;
  cfg.free_max_side_dist = 0.70;

  uint8_t buf[UltraGrid::bytesFor(24, 24)];
  static uint8_t exbuf[UltraMapperCore::exploreScratchBytes(24)];
  UltraMapperCore m;
  CHECK(m.begin(cfg, buf, sizeof(buf)));
  CHECK(m.bindExploreScratch(exbuf, sizeof(exbuf)));
  m.start();

  int t = 0;
  const int kMaxT = 60000;
  for (; t < kMaxT && m.state() != MapperState::STOPPED; ++t) {
    double us[US_COUNT];
    for (int i = 0; i < US_COUNT; ++i)
      us[i] = w.range(mountAngle((ultra_sensor_id_t)i));
    DriveCmd c = m.step(us, w.yaw, w.odom_m);
    w.step(c.lin, c.ang);
  }

  const UltraGrid &g = m.grid();
  int freeCount = 0, minx = 1 << 30, maxx = -1, miny = 1 << 30, maxy = -1;
  for (int y = 0; y < (int)g.height(); ++y)
    for (int x = 0; x < (int)g.width(); ++x) {
      const uint8_t v = g.get(x, y);
      if (v != CELL_UNKNOWN) {
        if (x < minx) minx = x;
        if (x > maxx) maxx = x;
        if (y < miny) miny = y;
        if (y > maxy) maxy = y;
      }
      if (v == CELL_FREE) ++freeCount;
    }

  CHECK(m.state() == MapperState::STOPPED); /* terminated cleanly */
  CHECK(t < kMaxT);                          /* no runaway/hang */
  CHECK(m.reEntryUsed());                    /* the island forced a NEXT_ROW re-entry */
  CHECK(m.recoveryUsed());                   /* and RE_ENTRY_RECOVERY backed out of it */
  std::printf("        ticks=%d free=%d re_entry=%d recovery=%d bbox=(%d,%d)-(%d,%d)\n", t,
              freeCount, (int)m.reEntryUsed(), (int)m.recoveryUsed(), minx, miny, maxx, maxy);
  if (maxx >= minx)
    for (int y = miny; y <= maxy; ++y) {
      std::printf("        ");
      for (int x = minx; x <= maxx; ++x) {
        const uint8_t v = g.get(x, y);
        std::putchar(v == CELL_WALL ? '#' : (v == CELL_FREE ? '.' : '?'));
      }
      std::putchar('\n');
    }
}

/* ══════════════════════════════════════════════════════════════════════════════
 * NAV bricks (docs/18): the ported ultra_nav_core driven through SimWorld.
 * ────────────────────────────────────────────────────────────────────────────── */

/* Exact-sim nav config (no drift injection; corner-align/wall-snap off so the anchor is
 * the spawn pose, matching the ray-cast world 1:1). */
static void navFillCfg(ultra_config_t &cfg, uint16_t map_size) {
  cfg.map_size = map_size;
  cfg.oneblock_dist_m = 0.30;
  cfg.speed_mps = 0.5;
  cfg.min_safe_dist = 0.25;
  cfg.min_safe_dist_side = 0.10;
  cfg.min_safe_dist_front = 0.25;
  cfg.commit_roundoff = 0.15;
  cfg.overshoot_ignore_ratio = 0.05;
  cfg.pose_anchored_blocks = true;
  cfg.pose_gate_enc_safety = 1.0;
  cfg.reaim_yaw_threshold = 0.087;
  cfg.reaim_lookahead_cells = 3;
  cfg.nav_inflate_cost = 4.0;
  cfg.nav_inflate_no_diag = true;
  cfg.turn_penalty = 3.0;
  cfg.noise_tolerance_blocks = 2;
  cfg.corner_align_enable = false;   /* anchor at spawn pose (exact-sim harness) */
  cfg.corner_align_wall_conv_m = 0.35;
  cfg.corner_align_front_mount_m = 0.0;
  cfg.wall_snap_enable = false;      /* no-op without drift */
  cfg.slip_ff_enable = false;
  cfg.yaw_tolerance = 0.05;
  cfg.turn_kp = 1.2;
  cfg.turn_max_vel = 1.0;
  cfg.turn_creep_zone = 0.15;
  cfg.turn_creep_vel = 0.05;
  cfg.use_proportional_turn = true;
  cfg.turn_stable_ticks = 3;
  cfg.turn_timeout_ticks = 400;
  cfg.wait_scan_ticks = 3;
  cfg.obstacle_confirm_ticks = 8;
  cfg.forward_brake_margin_m = 0.015; /* fire the block gate before the front-stop at a wall */
  
}

/* World rectangle enclosing a full-interior grid room: start cell (px,py) sits at world
 * (sx,sy); grid +X = world +x, grid +Y = world -y (nav frame at map_yaw 0). */
static void navRectWorld(harness::SimWorld &w, int cols, int rows, int px, int py,
                         double sx, double sy, double ob) {
  const double xmin = sx + (1 - px) * ob - 0.5 * ob;
  const double xmax = sx + ((cols - 2) - px) * ob + 0.5 * ob;
  const double ymax = sy + (py - 1) * ob + 0.5 * ob;        /* row 1 = top (max y) */
  const double ymin = sy + (py - (rows - 2)) * ob - 0.5 * ob;
  w.initRect(xmin, ymin, xmax, ymax, sx, sy, 0.0);
}

static void navWarmup(UltraNavCore &nav, harness::SimWorld &w, int ticks) {
  for (int i = 0; i < ticks; ++i) {
    double us[US_COUNT];
    for (int s = 0; s < US_COUNT; ++s) us[s] = w.range(harness::mountAngle((ultra_sensor_id_t)s));
    nav.step(us, w.yaw, w.odom_m);
    w.step(0.0, 0.0);
  }
}

/* ── Brick 12: 8-dir turn-aware Dijkstra ──────────────────────────────────────── */
static void testNavDijkstra() {
  std::printf("[nav_dijkstra] 8-dir turn-aware planner (corner-cut / no-diag / unreachable)\n");
  ultra_config_t cfg{};
  navFillCfg(cfg, 24);
  static uint8_t gbuf[UltraGrid::bytesFor(24, 24)];
  static uint8_t sbuf[UltraNavCore::navScratchBytes(24)];
  UltraNavCore nav;
  CHECK(nav.begin(cfg, gbuf, sizeof(gbuf)));
  CHECK(nav.bindNavScratch(sbuf, sizeof(sbuf)));

  /* open 7x5 room: straight run beats a zig-zag (turn penalty) */
  const char *open = "#######\n#.....#\n#.....#\n#.....#\n#######\n";
  CHECK(nav.loadMapAscii(open));
  CHECK(nav.planForTest(1, 2, 5, 2)); /* same row -> straight line, len 5 */
  CHECK(nav.pathLen() == 5);
  int x, y;
  CHECK(nav.pathAt(0, x, y) && x == 1 && y == 2);
  CHECK(nav.pathAt(4, x, y) && x == 5 && y == 2);
  bool straight = true;
  for (int i = 0; i < nav.pathLen(); ++i) { nav.pathAt(i, x, y); if (y != 2) straight = false; }
  CHECK(straight); /* turn penalty keeps it on the row rather than diagonal detours */

  /* a wall gap forces a detour; still reachable */
  const char *maze = "#######\n#.....#\n#.##..#\n#.....#\n#######\n";
  CHECK(nav.loadMapAscii(maze));
  CHECK(nav.planForTest(1, 1, 5, 1));
  CHECK(nav.pathLen() > 0);

  /* unreachable goal (walled off) -> empty */
  const char *walled = "#######\n#.#...#\n#.#...#\n#.#...#\n#######\n";
  CHECK(nav.loadMapAscii(walled));
  CHECK(nav.planForTest(1, 1, 3, 1) == false); /* col 2 is a solid wall divider */
  std::printf("        planner ok (straight/detour/unreachable)\n");
}

/* ── Brick 13: point-to-point navigation in a room ────────────────────────────── */
static void testNavP2P() {
  std::printf("[nav_p2p] load map, set position, drive point-to-point to a target\n");
  ultra_config_t cfg{};
  navFillCfg(cfg, 24);
  static uint8_t gbuf[UltraGrid::bytesFor(24, 24)];
  static uint8_t sbuf[UltraNavCore::navScratchBytes(24)];
  UltraNavCore nav;
  CHECK(nav.begin(cfg, gbuf, sizeof(gbuf)));
  CHECK(nav.bindNavScratch(sbuf, sizeof(sbuf)));

  harness::SimWorld w;
  navRectWorld(w, 9, 7, 1, 1, 1.5, 1.5, 0.30); /* start cell (1,1) at world (1.5,1.5) */
  navWarmup(nav, w, 3);

  const char *map = "#########\n#.......#\n#.......#\n#.......#\n#.......#\n#.......#\n#########\n";
  CHECK(nav.loadMapAscii(map));
  CHECK(nav.setPosition(1, 1, 0.0));
  CHECK(nav.setTarget(4, 3));

  int t = 0;
  const int kMaxT = 12000;
  for (; t < kMaxT; ++t) {
    if (nav.state() == NavState::IDLE && !nav.active()) break;
    double us[US_COUNT];
    for (int s = 0; s < US_COUNT; ++s) us[s] = w.range(harness::mountAngle((ultra_sensor_id_t)s));
    DriveCmd c = nav.step(us, w.yaw, w.odom_m);
    w.step(c.lin, c.ang);
    if (nav.state() == NavState::IDLE) break;
  }
  CHECK(t < kMaxT);
  const int dx = std::abs(nav.cx() - 4), dy = std::abs(nav.cy() - 3);
  CHECK(std::max(dx, dy) <= (int)cfg.noise_tolerance_blocks); /* reached (within tolerance) */
  CHECK(nav.takeEvent() == 1); /* one-shot "arrived" event latched for the UI */
  std::printf("        ticks=%d final=(%d,%d) target=(4,3)\n", t, nav.cx(), nav.cy());
}

/* ── Cooperative Pause: requestPause -> safe breakpoint -> PAUSED -> resume ── */
static void testNavCooperativePause() {
  std::printf("[nav_pause] requestPause -> halts at block boundary (PAUSED) -> resume\n");
  ultra_config_t cfg{};
  navFillCfg(cfg, 24);
  static uint8_t gbuf[UltraGrid::bytesFor(24, 24)];
  static uint8_t sbuf[UltraNavCore::navScratchBytes(24)];
  UltraNavCore nav;
  CHECK(nav.begin(cfg, gbuf, sizeof(gbuf)));
  CHECK(nav.bindNavScratch(sbuf, sizeof(sbuf)));

  harness::SimWorld w;
  navRectWorld(w, 9, 7, 1, 1, 1.5, 1.5, 0.30);
  navWarmup(nav, w, 3);

  const char *map = "#########\n#.......#\n#.......#\n#.......#\n#.......#\n#.......#\n#########\n";
  CHECK(nav.loadMapAscii(map));
  CHECK(nav.setPosition(1, 1, 0.0));
  CHECK(nav.setTarget(5, 1));

  bool requested = false;
  bool verified_paused = false;
  int paused_ticks = 0;
  int t = 0;
  const int kMaxT = 12000;
  for (; t < kMaxT; ++t) {
    if (nav.state() == NavState::IDLE && !nav.active()) break;
    double us[US_COUNT];
    for (int s = 0; s < US_COUNT; ++s) us[s] = w.range(harness::mountAngle((ultra_sensor_id_t)s));
    
    if (t > 20 && !requested && nav.state() == NavState::MOVING) {
      nav.requestPause();
      requested = true;
    }

    DriveCmd c = nav.step(us, w.yaw, w.odom_m);
    
    if (nav.isPaused()) {
      verified_paused = true;
      CHECK(c.lin == 0.0 && c.ang == 0.0);
      paused_ticks++;
      if (paused_ticks >= 10) {
        nav.resume();
        CHECK(!nav.isPaused());
      }
    } else {
      w.step(c.lin, c.ang);
    }
    if (nav.state() == NavState::IDLE) break;
  }
  CHECK(verified_paused);
  const int dx = std::abs(nav.cx() - 5), dy = std::abs(nav.cy() - 1);
  CHECK(std::max(dx, dy) <= (int)cfg.noise_tolerance_blocks);
  std::printf("        pause verified (paused_ticks=%d), final=(%d,%d) target=(5,1)\n",
              paused_ticks, nav.cx(), nav.cy());
}

/* ── Brick 14: full-coverage lawn-mower scan ──────────────────────────────────── */
static void testNavFullScan() {
  std::printf("[nav_scan] full-coverage scan visits the free cells and terminates\n");
  ultra_config_t cfg{};
  navFillCfg(cfg, 24);
  static uint8_t gbuf[UltraGrid::bytesFor(24, 24)];
  static uint8_t sbuf[UltraNavCore::navScratchBytes(24)];
  UltraNavCore nav;
  CHECK(nav.begin(cfg, gbuf, sizeof(gbuf)));
  CHECK(nav.bindNavScratch(sbuf, sizeof(sbuf)));

  const int cols = 7, rows = 5;
  harness::SimWorld w;
  navRectWorld(w, cols, rows, 1, 2, 1.5, 1.5, 0.30); /* start cell (1,2) at world (1.5,1.5) */
  navWarmup(nav, w, 3);

  /* Realistic map: the mapper leaves outer diagonal corners UNKNOWN (closeOpenWalls), so the
   * 4 interior corners are `?` here — nav never targets a true 2-wall corner (which the
   * ported diagonal corner-guard would treat as an obstacle). Start (1,2) is a wall edge. */
  const char *map = "#######\n#?...?#\n#.....#\n#?...?#\n#######\n";
  CHECK(nav.loadMapAscii(map));
  CHECK(nav.setPosition(1, 2, 0.0));
  CHECK(nav.startFullScan());

  bool seen[24 * 24] = {false};
  int t = 0;
  const int kMaxT = 40000;
  for (; t < kMaxT; ++t) {
    if (nav.cx() >= 0 && nav.cy() >= 0) seen[nav.cy() * cols + nav.cx()] = true;
    if (nav.state() == NavState::IDLE && t > 5) break;
    double us[US_COUNT];
    for (int s = 0; s < US_COUNT; ++s) us[s] = w.range(harness::mountAngle((ultra_sensor_id_t)s));
    DriveCmd c = nav.step(us, w.yaw, w.odom_m);
    w.step(c.lin, c.ang);
  }
  int total_free = 0, visited = 0;
  for (int y = 0; y < rows; ++y)
    for (int x = 0; x < cols; ++x)
      if (nav.grid().get(x, y) == CELL_FREE) {
        total_free++;
        if (seen[y * cols + x]) visited++;
      }
  CHECK(t < kMaxT);                       /* completed */
  CHECK(nav.state() == NavState::IDLE);   /* scan ended cleanly */
  CHECK(visited >= total_free - 1);       /* covered (essentially) every free cell */
  CHECK(nav.takeEvent() == 1);            /* scan-complete event latched */
  std::printf("        ticks=%d visited=%d/%d\n", t, visited, total_free);
}

/* ── Brick 15: dynamic obstacle — map says FREE, the world has a block ─────────── */
static void testNavObstacle() {
  std::printf("[nav_obstacle] surprise block on the path -> OBSTACLE/REPLAN -> arrive\n");
  ultra_config_t cfg{};
  navFillCfg(cfg, 24);
  static uint8_t gbuf[UltraGrid::bytesFor(24, 24)];
  static uint8_t sbuf[UltraNavCore::navScratchBytes(24)];
  UltraNavCore nav;
  CHECK(nav.begin(cfg, gbuf, sizeof(gbuf)));
  CHECK(nav.bindNavScratch(sbuf, sizeof(sbuf)));

  const double ob = 0.30, sx = 1.5, sy = 1.5;
  harness::SimWorld w;
  navRectWorld(w, 9, 7, 1, 3, sx, sy, ob); /* start cell (1,3) at world (1.5,1.5) */
  /* world block on cell (4,3): a 0.30 m box the map does NOT know about */
  const double bx = sx + (4 - 1) * ob, by = sy - (3 - 3) * ob; /* cell(4,3) world centre */
  w.addBlock(bx - 0.15, by - 0.15, bx + 0.15, by + 0.15);
  navWarmup(nav, w, 3);

  const char *map = "#########\n#.......#\n#.......#\n#.......#\n#.......#\n#.......#\n#########\n";
  CHECK(nav.loadMapAscii(map)); /* map is fully open — the block is a surprise */
  CHECK(nav.setPosition(1, 3, 0.0));
  CHECK(nav.setTarget(7, 3));

  bool saw_obstacle = false;
  int t = 0;
  const int kMaxT = 20000;
  for (; t < kMaxT; ++t) {
    if (nav.state() == NavState::IDLE && !nav.active()) break;
    double us[US_COUNT];
    for (int s = 0; s < US_COUNT; ++s) us[s] = w.range(harness::mountAngle((ultra_sensor_id_t)s));
    DriveCmd c = nav.step(us, w.yaw, w.odom_m);
    if (nav.state() == NavState::OBSTACLE_DETECTED || nav.state() == NavState::REPLANNING)
      saw_obstacle = true;
    w.step(c.lin, c.ang);
    if (nav.state() == NavState::IDLE) break;
  }
  CHECK(t < kMaxT);
  CHECK(saw_obstacle); /* the surprise block was detected + replanned around */
  const int dx = std::abs(nav.cx() - 7), dy = std::abs(nav.cy() - 3);
  CHECK(std::max(dx, dy) <= (int)cfg.noise_tolerance_blocks);
  std::printf("        ticks=%d final=(%d,%d) target=(7,3) obstacle=%d\n", t, nav.cx(), nav.cy(),
              (int)saw_obstacle);
}

/* ── Brick 16: map handoff — adopt an already-built grid (mapper -> nav), trimmed ── */
static void testNavMapHandoff() {
  std::printf("[nav_handoff] loadFromGrid trims a built map + nav plans on it\n");
  /* source grid: a 7x5 room placed at offset (8,6) inside a 24x24 arena (rest UNKNOWN) */
  static uint8_t srcbuf[UltraGrid::bytesFor(24, 24)];
  UltraGrid src;
  CHECK(src.init(24, 24, srcbuf, sizeof(srcbuf)));
  const int ox = 8, oy = 6, cols = 7, rows = 5;
  for (int y = 0; y < rows; ++y)
    for (int x = 0; x < cols; ++x) {
      const bool border = (x == 0 || x == cols - 1 || y == 0 || y == rows - 1);
      src.set(ox + x, oy + y, border ? CELL_WALL : CELL_FREE);
    }

  ultra_config_t cfg{};
  navFillCfg(cfg, 24);
  static uint8_t gbuf[UltraGrid::bytesFor(24, 24)];
  static uint8_t sbuf[UltraNavCore::navScratchBytes(24)];
  UltraNavCore nav;
  CHECK(nav.begin(cfg, gbuf, sizeof(gbuf)));
  CHECK(nav.bindNavScratch(sbuf, sizeof(sbuf)));

  CHECK(nav.loadFromGrid(src));                 /* trims to the 7x5 bounding box */
  CHECK(nav.grid().width() == cols && nav.grid().height() == rows);
  CHECK(nav.grid().get(0, 0) == CELL_WALL);     /* border preserved */
  CHECK(nav.grid().get(1, 1) == CELL_FREE);     /* interior preserved */
  CHECK(nav.planForTest(1, 1, 5, 3));           /* nav can plan on the adopted map */
  std::printf("        adopted %dx%d, plan len=%d\n", nav.grid().width(), nav.grid().height(),
              nav.pathLen());
}

/* ── Turn-timeout regression (Log 83): stalled turn within noise_tolerance_blocks must
 * NOT mark the next cell WALL or declare ARRIVED; also verify shipped wall_snap defaults. ─ */
static void testNavTurnTimeoutNoFalseArrive() {
  std::printf("[nav_turn_timeout] stalled turn near target aborts (event=2), never ARRIVED\n");
  ultra_config_t def{};
  CHECK(ultra_config_default(&def));
  CHECK(def.wall_snap_enable == false);
  CHECK(def.wall_snap_hard_mode == false);
  CHECK(def.wall_snap_front == false);

  ultra_config_t cfg{};
  navFillCfg(cfg, 16);
  cfg.turn_timeout_ticks = 20;
  cfg.noise_tolerance_blocks = 2;

  static uint8_t gbuf[UltraGrid::bytesFor(16, 16)];
  static uint8_t sbuf[UltraNavCore::navScratchBytes(16)];
  UltraNavCore nav;
  CHECK(nav.begin(cfg, gbuf, sizeof(gbuf)));
  CHECK(nav.bindNavScratch(sbuf, sizeof(sbuf)));

  const char *map = "#######\n#.....#\n#.....#\n#.....#\n#######\n";
  CHECK(nav.loadMapAscii(map));
  /* Start at (4,1) facing 0 deg; target (4,2) is 1 block away (<= noise_tolerance_blocks=2)
   * and requires a 90 deg turn. Feed constant yaw=0 so the turn stalls until timeout. */
  CHECK(nav.setPosition(4, 1, 0.0));
  CHECK(nav.setTarget(4, 2));

  double us[US_COUNT] = {1.0, 1.0, 1.0, 1.0, 1.0};
  for (int t = 0; t < 100; ++t) {
    nav.step(us, 0.0, 0.0);
    if (nav.state() == NavState::IDLE && !nav.active()) break;
  }
  CHECK(nav.state() == NavState::IDLE);
  CHECK(!nav.active());
  CHECK(nav.takeEvent() == 2);              /* halted/failed, NOT 1 (ARRIVED) */
  CHECK(nav.grid().get(4, 2) == CELL_FREE); /* next cell was NOT marked WALL */
  std::printf("        turn timeout -> event=2 (halted), cell (4,2) still FREE\n");
}

/* ── Nav wall-snap + US noise hardening regression (Log 85): asymmetric U corridor with
 * wall_snap_enable/hard_mode/front ON, CORNER_ALIGN outlier spike, mid-corridor US noise
 * pings, and a GYRO_RECAL pause right after a 90 deg turn. ───────────────────────────── */
static void testNavWallSnapHardening() {
  std::printf("[nav_wall_snap] U corridor + outlier spikes + post-turn pause -> reaches goal\n");
  using harness::mountAngle;
  using harness::SimWorld;

  const double ob = 0.30, sx = 1.0, sy = 1.0;
  SimWorld w;
  /* 9x7 U-corridor where grid +X = +x and grid +Y = +y:
   * outer walls: x in [0.85, 3.25], y in [0.85, 2.65]; inner block x in [1.45, 3.25], y in [1.15, 1.75]
   * Bottom corridor y=4 (wy=1.90): RIGHT wall (y=3 block) is 0.15m away, LEFT wall (y=6 outer) is 0.75m away. */
  w.initRect(sx - 0.5 * ob, sy - 0.5 * ob, sx + 7.5 * ob, sy + 5.5 * ob, sx, sy, 0.0);
  w.addBlock(sx + 1.5 * ob, sy + 0.5 * ob, sx + 7.5 * ob, sy + 2.5 * ob);

  ultra_config_t cfg{};
  navFillCfg(cfg, 24);
  cfg.corner_align_enable = true;
  cfg.corner_align_wall_conv_m = 0.15;
  cfg.corner_align_front_mount_m = 0.0;
  cfg.corner_align_settle_ticks = 5;
  cfg.wall_snap_enable = true;
  cfg.wall_snap_hard_mode = true;
  cfg.wall_snap_front = true;
  cfg.wall_snap_k = 0.5;
  cfg.wall_snap_min_m = 0.08;
  cfg.wall_snap_max_m = 0.90;
  cfg.wall_snap_gate_m = 0.50;
  cfg.wall_snap_max_corr_cells = 0.50;
  cfg.wall_snap_hard_k = 0.4;
  cfg.wall_snap_hard_max_gate_rad = 0.12;
  cfg.wall_snap_hard_max_corr_rad = 0.035;
  cfg.noise_tolerance_blocks = 0; /* require landing cleanly on the exact target cell */

  static uint8_t gbuf[UltraGrid::bytesFor(24, 24)];
  static uint8_t sbuf[UltraNavCore::navScratchBytes(24)];
  UltraNavCore nav;
  CHECK(nav.begin(cfg, gbuf, sizeof(gbuf)));
  CHECK(nav.bindNavScratch(sbuf, sizeof(sbuf)));

  navWarmup(nav, w, 3);

  const char *map =
      "#########\n"
      "#.......#\n"
      "#..######\n"
      "#..######\n"
      "#.......#\n"
      "#.......#\n"
      "#########\n";
  CHECK(nav.loadMapAscii(map));
  CHECK(nav.setPosition(1, 1, 0.0));

  /* Run CORNER_ALIGN with a single-ping front outlier spike (0.56 m) injected once */
  bool injected_ca_spike = false;
  for (int t = 0; t < 2000 && nav.state() == NavState::CORNER_ALIGN; ++t) {
    double us[US_COUNT];
    for (int s = 0; s < US_COUNT; ++s) us[s] = w.range(mountAngle((ultra_sensor_id_t)s));
    if (!injected_ca_spike && w.yaw < -1.4) {
      us[US_FRONT] = 0.56;
      injected_ca_spike = true;
    }
    DriveCmd c = nav.step(us, w.yaw, w.odom_m);
    w.step(c.lin, c.ang);
  }
  CHECK(nav.state() == NavState::IDLE);
  CHECK(nav.setTarget(6, 4));

  bool pause_tested = false;
  bool paused_once = false;
  int pause_ticks = 0;
  int turn_cx = -1, turn_cy = -1;
  int unexpected_turns_in_row = 0;
  int t = 0;
  const int kMaxT = 15000;
  for (; t < kMaxT; ++t) {
    if (nav.state() == NavState::IDLE && !nav.active()) break;
    double us[US_COUNT];
    for (int s = 0; s < US_COUNT; ++s) us[s] = w.range(mountAngle((ultra_sensor_id_t)s));
    /* Periodically inject single-ping ultrasonic outliers on R/L/F while driving */
    if (nav.state() == NavState::MOVING && (t % 17 == 0)) us[US_RIGHT] = 0.04;
    if (nav.state() == NavState::MOVING && (t % 23 == 0)) us[US_LEFT]  = 0.12;
    if (nav.state() == NavState::MOVING && (t % 29 == 0)) us[US_FRONT] = 0.35;

    if (!pause_tested && nav.state() == NavState::TURNING && (nav.cx() != 1 || nav.cy() != 1)) {
      nav.requestPause();
      pause_tested = true;
      turn_cx = nav.cx();
      turn_cy = nav.cy();
    }
    if (nav.isPaused()) {
      paused_once = true;
      if (++pause_ticks >= 5) nav.resume();
    }
    if (pause_tested && !nav.isPaused() &&
        nav.cx() == turn_cx && nav.cy() == turn_cy + 1 &&
        nav.state() == NavState::TURNING) {
      unexpected_turns_in_row++;
    }

    DriveCmd c = nav.step(us, w.yaw, w.odom_m);
    w.step(c.lin, c.ang);
    if (nav.state() == NavState::IDLE) break;
  }
  CHECK(t < kMaxT);
  CHECK(paused_once);
  CHECK(unexpected_turns_in_row == 0); /* GYRO_RECAL pause after corner turn never triggered false re-turn */
  CHECK(nav.cx() == 6 && nav.cy() == 4);
  CHECK(nav.takeEvent() == 1);
  std::printf("        ticks=%d final=(%d,%d) target=(6,4) paused=%d (at %d,%d)\n", t,
              nav.cx(), nav.cy(), (int)paused_once, turn_cx, turn_cy);
}

/* ══════════════════════════════════════════════════════════════════════════════
 * HYBRID bricks (docs/19): map a room through a small scrolling band + a mock server, and
 * prove the reconstructed global map byte-matches an offline single-buffer run.
 * ────────────────────────────────────────────────────────────────────────────── */

/* Trim a fixed grid to its non-UNKNOWN bounding box as ?/./# text. */
static std::string trimGridAscii(const UltraGrid &g) {
  int x0 = 1 << 30, y0 = 1 << 30, x1 = -1, y1 = -1;
  for (int y = 0; y < (int)g.height(); ++y)
    for (int x = 0; x < (int)g.width(); ++x)
      if (g.get(x, y) != CELL_UNKNOWN) {
        x0 = std::min(x0, x); x1 = std::max(x1, x);
        y0 = std::min(y0, y); y1 = std::max(y1, y);
      }
  if (x1 < 0) return "";
  std::string out;
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      const uint8_t v = g.get(x, y);
      out += (v == CELL_WALL ? '#' : (v == CELL_FREE ? '.' : '?'));
    }
    out += '\n';
  }
  return out;
}

/* Host-only mock hybrid server: accumulates flushed chunks into a sparse global map
 * (LAST_WRITE conflict policy — docs/19 §9), runs the whole-map closeOpenWalls the device no
 * longer does, and emits the trimmed ?/./# global map. */
struct MockServer {
  std::map<std::pair<int, int>, uint8_t> cells;
  void flush(int gx, int gy, bool horiz, int n, const uint8_t *vals) {
    for (int i = 0; i < n; ++i) {
      const int x = horiz ? gx + i : gx, y = horiz ? gy : gy + i;
      cells[{x, y}] = vals[i]; /* last write wins */
    }
  }
  /* region-fetch (docs/19 §5): serve a line's current values (UNKNOWN for never-seen cells) */
  void serveRegion(int gx, int gy, bool horiz, int n, uint8_t *out) {
    for (int i = 0; i < n; ++i) {
      const int x = horiz ? gx + i : gx, y = horiz ? gy : gy + i;
      auto it = cells.find({x, y});
      out[i] = (it == cells.end()) ? (uint8_t)CELL_UNKNOWN : it->second;
    }
  }
  std::string finalizeTrim() {
    int x0 = 1 << 30, y0 = 1 << 30, x1 = -1, y1 = -1;
    for (auto &kv : cells)
      if (kv.second != CELL_UNKNOWN) {
        x0 = std::min(x0, kv.first.first);  x1 = std::max(x1, kv.first.first);
        y0 = std::min(y0, kv.first.second); y1 = std::max(y1, kv.first.second);
      }
    if (x1 < 0) return "";
    const int ox = x0 - 1, oy = y0 - 1, W = x1 - x0 + 3, H = y1 - y0 + 3;
    std::vector<uint8_t> d(W * H, CELL_UNKNOWN);
    for (auto &kv : cells) {
      const int x = kv.first.first - ox, y = kv.first.second - oy;
      if (x >= 0 && x < W && y >= 0 && y < H) d[y * W + x] = kv.second;
    }
    /* closeOpenWalls fixpoint (4-dir, UNKNOWN adjacent to FREE -> WALL) — server-side finalize */
    const int dx[4] = {1, -1, 0, 0}, dy[4] = {0, 0, 1, -1};
    bool ch = true;
    while (ch) {
      ch = false;
      for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x) {
          if (d[y * W + x] != CELL_UNKNOWN) continue;
          for (int k = 0; k < 4; ++k) {
            const int nx = x + dx[k], ny = y + dy[k];
            if (nx < 0 || nx >= W || ny < 0 || ny >= H) continue;
            if (d[ny * W + nx] == CELL_FREE) { d[y * W + x] = CELL_WALL; ch = true; break; }
          }
        }
    }
    int tx0 = W, ty0 = H, tx1 = -1, ty1 = -1;
    for (int y = 0; y < H; ++y)
      for (int x = 0; x < W; ++x)
        if (d[y * W + x] != CELL_UNKNOWN) {
          tx0 = std::min(tx0, x); tx1 = std::max(tx1, x);
          ty0 = std::min(ty0, y); ty1 = std::max(ty1, y);
        }
    std::string out;
    for (int y = ty0; y <= ty1; ++y) {
      for (int x = tx0; x <= tx1; ++x) {
        const uint8_t v = d[y * W + x];
        out += (v == CELL_WALL ? '#' : (v == CELL_FREE ? '.' : '?'));
      }
      out += '\n';
    }
    return out;
  }
};
static void mockFlush(void *ctx, int gx, int gy, bool horiz, int n, const uint8_t *vals) {
  static_cast<MockServer *>(ctx)->flush(gx, gy, horiz, n, vals);
}
static bool mockFetch(void *ctx, int gx, int gy, bool horiz, int n, uint8_t *out) {
  static_cast<MockServer *>(ctx)->serveRegion(gx, gy, horiz, n, out);
  return true; /* synchronous mock: always ready (async pause is a firmware/browser concern) */
}

static void hybridCfg(ultra_config_t &cfg) {
  cfg.map_size = 24;
  cfg.oneblock_dist_m = 0.30; cfg.speed_mps = 0.5;
  cfg.min_safe_dist = 0.30; cfg.iterable_dist = 0.40; cfg.iterable_dist_find_space = 0.60;
  cfg.side_confirm_ticks = 3; cfg.min_safe_dist_front = 0.20; cfg.parallel_extra_margin = 0.20;
  cfg.forward_brake_margin_m = 0.0; cfg.step_down_brake_margin_m = 0.015; cfg.pose_anchored_blocks = true; cfg.lock_perp_axis = true;
  cfg.yaw_tolerance = 0.05; cfg.turn_stable_ticks = 3; cfg.turn_kp = 1.2; cfg.turn_max_vel = 1.0;
  cfg.turn_creep_zone = 0.15; cfg.turn_creep_vel = 0.05;
  cfg.explore_unknown_enabled = false; cfg.corner_align_enable = false;
}

/* Offline: map the world with a single big square buffer; return the trimmed ?/./# map. */
static std::string runOffline(harness::SimWorld w, const ultra_config_t &cfg, int mapsize) {
  std::vector<uint8_t> buf(UltraGrid::bytesFor(mapsize, mapsize));
  UltraMapperCore m;
  m.begin(cfg, buf.data(), buf.size());
  m.start();
  for (int t = 0; t < 40000 && m.state() != MapperState::STOPPED; ++t) {
    double us[US_COUNT];
    for (int i = 0; i < US_COUNT; ++i) us[i] = w.range(harness::mountAngle((ultra_sensor_id_t)i));
    DriveCmd c = m.step(us, w.yaw, w.odom_m);
    w.step(c.lin, c.ang);
  }
  return trimGridAscii(m.grid());
}

/* Hybrid: map the same world through a band_cols×band_rows scrolling band + a mock server. */
static std::string runHybrid(harness::SimWorld w, const ultra_config_t &cfg, int band_cols,
                             int band_rows, uint32_t *chunks_out, bool *stopped_out,
                             bool use_fetch = false) {
  std::vector<uint8_t> buf(UltraGrid::bytesFor(band_cols, band_rows));
  std::vector<uint8_t> scratch(HybridSession::scratchBytes(band_cols, band_rows));
  UltraMapperCore m;
  m.begin(cfg, buf.data(), buf.size(), (uint16_t)band_cols, (uint16_t)band_rows);
  m.start();
  MockServer srv;
  HybridSession hy;
  hy.begin(m, band_cols, band_rows, scratch.data(), mockFlush, &srv);
  if (use_fetch)
    hy.setFetch(mockFetch, &srv); /* region-fetch so a narrow band (Mode B) reconstructs correctly */
  int t = 0;
  for (; t < 40000 && m.state() != MapperState::STOPPED; ++t) {
    double us[US_COUNT];
    for (int i = 0; i < US_COUNT; ++i) us[i] = w.range(harness::mountAngle((ultra_sensor_id_t)i));
    DriveCmd c = m.step(us, w.yaw, w.odom_m);
    hy.pump(m);
    w.step(c.lin, c.ang);
  }
  hy.finish(m);
  if (chunks_out) *chunks_out = hy.chunksFlushed();
  if (stopped_out) *stopped_out = (m.state() == MapperState::STOPPED);
  return srv.finalizeTrim();
}

/* ── Brick 17: hybrid vertical scroll (band wider than the room → row-flush only) ── */
static void testHybridVertical() {
  std::printf("[hybrid_v] band (16x3) scrolls vertically; reconstructed map == offline\n");
  harness::SimWorld w;
  w.initRoom(1.5, 1.5, 0.45, 0.45, 0.0);
  ultra_config_t off{}, hyb{};
  hybridCfg(off); hybridCfg(hyb);

  const std::string offline = runOffline(w, off, 24);
  uint32_t chunks = 0; bool stopped = false;
  const std::string hybrid = runHybrid(w, hyb, 16, 3, &chunks, &stopped);

  CHECK(stopped);
  CHECK(!hybrid.empty());
  CHECK(hybrid == offline);       /* byte-parity: the band is transparent */
  const std::string baseline = "?###?\n#...#\n#...#\n#...#\n?###?\n";
  CHECK(offline == baseline);     /* and both match the known square-room map */
  std::printf("        chunks=%u  match=%d\n", chunks, (int)(hybrid == offline));
  if (hybrid != offline) {
    std::printf("        --- offline ---\n%s        --- hybrid ---\n%s", offline.c_str(),
                hybrid.c_str());
  }
}

/* ── Brick 18: hybrid on a larger room (more vertical scrolls, band still ≥ X-span) ──
 * v1 contract: band_cols must exceed the car's per-row X travel so the band never scrolls
 * HORIZONTALLY. (Horizontal scroll corrupts the map because markParallelWalls READS the
 * previous row's cells to gate its marks — see docs/19 §5; wider-than-band needs the v2
 * region-fetch, not the re-sense fallback.) With band_cols from free RAM this always holds. */
static void testHybridLargerRoom() {
  std::printf("[hybrid_l] taller/wider room (2.1x2.1), band 20x3 vertical scroll; map == offline\n");
  harness::SimWorld w;
  w.initRoom(2.1, 2.1, 0.45, 0.45, 0.0);
  ultra_config_t off{}, hyb{};
  hybridCfg(off); hybridCfg(hyb);
  off.map_size = 32; /* big enough to hold the room offline */

  const std::string offline = runOffline(w, off, 32);
  uint32_t chunks = 0; bool stopped = false;
  const std::string hybrid = runHybrid(w, hyb, 20, 3, &chunks, &stopped);

  CHECK(stopped);
  CHECK(!hybrid.empty());
  CHECK(hybrid == offline);       /* byte-parity across many vertical row-flushes */
  std::printf("        chunks=%u  match=%d\n", chunks, (int)(hybrid == offline));
  if (hybrid != offline) {
    std::printf("        --- offline ---\n%s        --- hybrid ---\n%s", offline.c_str(),
                hybrid.c_str());
  }
}

/* ── Brick 19: hybrid Mode B (narrow band) made CORRECT by region-fetch ──
 * A band NARROWER than the room forces horizontal scroll; with the fetch callback the re-entering
 * columns are repopulated from the server, so markParallelWalls' reads stay correct and the map
 * reconstructs byte-identically — the wider-than-band feature (docs/19 §5). */
static void testHybridModeBFetch() {
  std::printf("[hybrid_fetch] narrow band (4x3) + region-fetch on a 7-wide room; map == offline\n");
  harness::SimWorld w;
  w.initRoom(2.1, 1.5, 0.45, 0.45, 0.0); /* ~7 wide → horizontal scroll */
  ultra_config_t off{}, hyb{};
  hybridCfg(off); hybridCfg(hyb);

  const std::string offline = runOffline(w, off, 24);
  uint32_t chunks = 0; bool stopped = false;
  const std::string hybrid = runHybrid(w, hyb, 4, 3, &chunks, &stopped, /*use_fetch=*/true);

  CHECK(stopped);
  CHECK(!hybrid.empty());
  CHECK(hybrid == offline); /* region-fetch fixes the §5 corruption -> byte parity */
  std::printf("        chunks=%u match=%d\n", chunks, (int)(hybrid == offline));
  if (hybrid != offline)
    std::printf("        --- offline ---\n%s        --- hybrid ---\n%s", offline.c_str(),
                hybrid.c_str());
}

/* ── Brick 20: hybrid through the public C API (ultra_begin/ultra_hybrid_begin/ultra_update) ──
 * Drives the singleton's hybrid path with a fake HAL wired to the SimWorld + a mock server, and
 * checks the reconstructed map byte-matches offline — validates the map_chunk / back-pressure /
 * finish wiring the firmware relies on (P7.2 C-API half). */
namespace hyapi {
static harness::SimWorld *g_world = nullptr;
static MockServer *g_srv = nullptr;
static float g_lin = 0.0f, g_ang = 0.0f;
static float rd(void *, ultra_sensor_id_t s) { return (float)g_world->range(harness::mountAngle(s)); }
static float ry(void *) { return (float)g_world->yaw; }
static float ro(void *) { return (float)g_world->odom_m; }
static void sv(void *, float l, float a) { g_lin = l; g_ang = a; }
static void mc(void *u, int32_t gx, int32_t gy, bool h, int32_t n, const uint8_t *v) {
  static_cast<MockServer *>(u)->flush(gx, gy, h, (int)n, v);
}
static bool cs(void *) { return true; } /* always room to send (no back-pressure in this test) */
} // namespace hyapi

static void testHybridCApi() {
  std::printf("[hybrid_api] C API ultra_hybrid_begin + ultra_update stream; map == offline\n");
  harness::SimWorld w;
  w.initRoom(1.5, 1.5, 0.45, 0.45, 0.0);
  MockServer srv;
  hyapi::g_world = &w; hyapi::g_srv = &srv; hyapi::g_lin = 0; hyapi::g_ang = 0;

  ultra_config_t cfg{};
  hybridCfg(cfg); /* same tuning as the offline reference so a byte match is meaningful */

  /* offline reference on a FRESH world (the hybrid run below mutates w's pose) */
  harness::SimWorld woff;
  woff.initRoom(1.5, 1.5, 0.45, 0.45, 0.0);
  const std::string offline = runOffline(woff, cfg, 24);

  ultra_hal_t hal{};
  hal.user = &srv;
  hal.read_distance_m = hyapi::rd;
  hal.read_yaw_rad = hyapi::ry;
  hal.read_odom_m = hyapi::ro;
  hal.set_velocity = hyapi::sv;
  hal.map_chunk = hyapi::mc;
  hal.hybrid_can_send = hyapi::cs;

  CHECK(ultra_begin(&cfg, &hal));
  CHECK(ultra_map_alloc(cfg.map_size)); /* deferred alloc: must call before any mapping mode */
  CHECK(ultra_hybrid_begin(16));

  int t = 0;
  const int kMaxT = 40000;
  for (; t < kMaxT; ++t) {
    ultra_update();
    w.step(hyapi::g_lin, hyapi::g_ang);
    ultra_status_t st;
    if (ultra_get_status(&st) && !std::strcmp(ultra_state_name(st.state), "STOPPED")) break;
  }
  CHECK(t < kMaxT);
  CHECK(!ultra_hybrid_too_wide());
  CHECK(ultra_hybrid_chunks() > 0);

  const std::string hybrid = srv.finalizeTrim();
  CHECK(hybrid == offline);
  std::printf("        ticks=%d chunks=%u match=%d\n", t, ultra_hybrid_chunks(),
              (int)(hybrid == offline));
  if (hybrid != offline)
    std::printf("        --- offline ---\n%s        --- hybrid ---\n%s", offline.c_str(),
                hybrid.c_str());
}

int main(void) {
  std::printf("Ultrasonic-SLAM core self-check (Phase 1 extraction)\n");
  std::printf("  US_COUNT=%d  ULTRA_TIMER_MS=%d  range open/wall=%.2f/%.2f\n",
              (int)US_COUNT, ULTRA_TIMER_MS, (double)ULTRA_RANGE_OPEN_M,
              (double)ULTRA_RANGE_WALL_M);
  std::printf("  sizeof config/status/hal = %zu/%zu/%zu bytes\n",
              sizeof(ultra_config_t), sizeof(ultra_status_t), sizeof(ultra_hal_t));

  testGrid();
  testLattice();
  testSensor();
  testPose();
  testWorld();
  testDump();
  testBlockGate();
  testMapperRun();
  testUShape();
  testCornerAlign();
  testMapperNoiseAndStallHardening();
  testReEntry();
  testNavDijkstra();
  testNavP2P();
  testNavCooperativePause();
  testNavFullScan();
  testNavObstacle();
  testNavMapHandoff();
  testNavTurnTimeoutNoFalseArrive();
  testNavWallSnapHardening();
  testHybridVertical();
  testHybridLargerRoom();
  testHybridModeBFetch();
  testHybridCApi();

  if (g_fail == 0)
    std::printf("ALL PASS -- 20 bricks incl. mapper + nav + hybrid (band + region-fetch + C-API).\n");
  else
    std::printf("FAILED -- %d check(s) failed.\n", g_fail);
  return g_fail == 0 ? 0 : 1;
}
