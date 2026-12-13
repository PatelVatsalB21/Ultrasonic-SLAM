/* ultra_blockgate.h — pose-anchored block gate (C++ internal).
 *
 * The decision "has the robot advanced one grid block?" extracted from the MOVE_FORWARD
 * gate in ultra_mapper.hpp (the `poseProgress` / `blockDone` lambdas, docs/07 §6, docs/08
 * §4). This is the core of pose_anchored_blocks: a block commits when the ABSOLUTE pose
 * has advanced one oneblock along the drive heading since the last commit — which absorbs
 * the per-step skid-steer turn drift INTO the step instead of adding it on top.
 *
 * Pure (no state mutation); the caller owns pose/commit state. The contextual cell commit
 * itself (commitCellFromPose, with wall-snap + monitored lock + segment-fill) is NOT here —
 * it only has meaning inside the sweep FSM and is ported with it.
 *
 * Frame: forward progress is the displacement since the last commit projected onto
 * target_yaw (the intended heading). For MOVE_DOWN (`down=true`) or when pose-anchoring is
 * off / not yet valid, it falls back to the raw scalar encoder distance (enc_dist) exactly
 * as the sim does.
 */
#ifndef ULTRA_BLOCKGATE_H
#define ULTRA_BLOCKGATE_H

#include <math.h>

struct UltraBlockGate {
  double oneblock_m = 0.30;
  double forward_brake_margin_m = 0.0;
  double step_down_brake_margin_m = 0.015;
  double enc_block_target = 0.30;    /* fallback (encoder-gate) target */
  double pose_gate_enc_safety = 1.5; /* raw-wheel runaway bound = oneblock * this */
  bool pose_anchored_blocks = true;

  /* Forward progress since the last commit (or enc_dist fallback).
   * Matches ultra_mapper.hpp: MOVE_FORWARD uses pose integration, MOVE_DOWN uses enc_dist. */
  double progress(bool down, bool last_commit_valid, bool origin_set, double pose_x,
                  double pose_y, double last_commit_x, double last_commit_y,
                  double target_yaw, double enc_dist) const {
    if (!(pose_anchored_blocks && !down) || !last_commit_valid || !origin_set)
      return enc_dist; /* encoder gate for MOVE_DOWN / unanchored */
    return (pose_x - last_commit_x) * cos(target_yaw) +
           (pose_y - last_commit_y) * sin(target_yaw);
  }

  /* Stop threshold for this block (target minus the forward brake margin, clamped). */
  double stopThreshold(bool down) const {
    double margin = down ? step_down_brake_margin_m : forward_brake_margin_m;
    double s = ((pose_anchored_blocks && !down) ? oneblock_m : enc_block_target) - margin;
    return s < 0.0 ? 0.0 : s;
  }

  /* Has the block elapsed? Pose gate, OR the raw-wheel runaway safety (a block also
   * commits once enc_dist exceeds oneblock*pose_gate_enc_safety, so a signed-projection
   * mismatch can never let the robot drive forever — sim lines ~1252-1263). */
  bool blockDone(bool down, bool last_commit_valid, bool origin_set, double pose_x,
                 double pose_y, double last_commit_x, double last_commit_y,
                 double target_yaw, double enc_dist) const {
    const double prog =
        progress(down, last_commit_valid, origin_set, pose_x, pose_y, last_commit_x,
                 last_commit_y, target_yaw, enc_dist);
    const double enc_safety_stop = oneblock_m * pose_gate_enc_safety;
    return prog >= stopThreshold(down) ||
           ((pose_anchored_blocks && !down) && enc_dist >= enc_safety_stop);
  }
};

#endif /* ULTRA_BLOCKGATE_H */
