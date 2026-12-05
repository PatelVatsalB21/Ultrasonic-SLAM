/* ultra_pose.h — continuous pose integrator (C++ internal).
 *
 * The ESP32-portable dead-reckoning pose from ultra_mapper.hpp onOdom() (docs/08).
 * It integrates a SCALAR forward-distance increment along the fused IMU yaw. The sim
 * derives that scalar from Gazebo's 2-D /odom (ds = displacement . heading) precisely
 * to emulate what real slotted-disc + LM393 encoders give DIRECTLY — so here we feed it
 * the HAL's read_odom_m() straight (on hardware ds = d_ticks * metres_per_tick).
 *
 * Deliberately OMITS the sim-only drift injection (docs/09 §5.2) — on hardware drift is
 * real, so there is nothing to inject.
 *
 * Mirrors the sim's two-stage startup exactly: the 1st sample sets the encoder
 * reference, the 2nd sets the pose origin, the 3rd+ integrate (zero motion at boot =>
 * no observable difference).
 */
#ifndef ULTRA_POSE_H
#define ULTRA_POSE_H

#include <math.h>

struct UltraPoseIntegrator {
  /* Continuous integrated pose, in the odom/world frame (metres). Cells commit
   * against this via UltraLattice::poseToCell. */
  double pose_x = 0.0;
  double pose_y = 0.0;

  void reset() { *this = UltraPoseIntegrator{}; }

  /* Feed once per tick. odom_m = SIGNED accumulated forward metres from the HAL (forward +,
   * reverse -; the per-tick increment ds = odom_m - prev may be negative), yaw_rad = fused
   * IMU heading (-pi, pi]. */
  void update(double odom_m, double yaw_rad) {
    enc_last_ = odom_m;
    if (!enc_valid_) { /* 1st sample: set the scalar encoder reference */
      enc_ref_ = odom_m;
      enc_valid_ = true;
      enc_dist_ = 0.0;
      return;
    }
    enc_dist_ = odom_m - enc_ref_; /* scalar; == sim Euclidean for straight motion */
    if (!origin_set_) {            /* 2nd sample: set the pose origin */
      odom_prev_ = odom_m;
      pose_x = 0.0;
      pose_y = 0.0;
      origin_set_ = true;
    } else { /* 3rd+ : integrate the increment along the current heading */
      const double ds = odom_m - odom_prev_;
      pose_x += ds * cos(yaw_rad);
      pose_y += ds * sin(yaw_rad);
      odom_prev_ = odom_m;
    }
  }

  /* Block-boundary reset of the scalar encoder reference (resetEncoderBlock). */
  void resetEncoderBlock(double odom_m) {
    enc_ref_ = odom_m;
    enc_dist_ = 0.0;
    enc_valid_ = true;
  }

  double encDist() const { return enc_dist_; } /* forward metres since the last block */
  bool encValid() const { return enc_valid_; }
  double odomLast() const { return enc_last_; }

private:
  double odom_prev_ = 0.0;
  bool origin_set_ = false;
  double enc_ref_ = 0.0;
  bool enc_valid_ = false;
  double enc_dist_ = 0.0;
  double enc_last_ = 0.0;
};

#endif /* ULTRA_POSE_H */
