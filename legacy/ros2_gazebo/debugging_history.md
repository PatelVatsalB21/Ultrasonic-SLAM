# Autonomous Mapping System Debugging History

This document chronicles the extensive debugging and refinement process undertaken to stabilize the `ultra_map_sim` autonomous mapping logic. Over the course of the last several sessions, we investigated and resolved a series of interconnected issues spanning odometry drift, coordinate space misalignment, navigation control, and state machine transitions.

## 1. Initial Issue: Navigation Arcing and Yaw Drift

### Observation
The autonomous navigation (`ultra_nav.hpp`) exhibited persistent arcing and positional drift, particularly when executing multi-block straight trajectories (e.g., entering passages or returning to base). The robot failed to maintain straight-line fidelity, entering a "re-acquiring heading" oscillation that caused continuous arcing and eventual wall collisions.

### Root Cause
The 4-wheel skid-steer kinematics in Gazebo ODE were overconstrained, causing significant lateral slip during inline heading corrections. The proportional clamp controller for heading was ineffective, leading to feedback loops where continuous steering adjustments during forward travel exacerbated the arcing.

### Attempts & Fixes
- **Attempt 1:** Replaced the proportional clamp with a 3-zone IMU turn controller, mirroring the stable "stop-and-align" navigation pattern proven in the mapper. This ensured open-loop straight-line traversal.
- **Attempt 2:** Converted the physical chassis in the SDF from a 4-wheel drive to a standard 2-wheel differential drive with passive rear casters. This eliminated the overconstrained physics, stabilizing straight-line movement without relying on brittle inline corrections.

## 2. Issue: `EXPLORE_UNKNOWN` Distance Discrepancies

### Observation
During the mapping phase in the U-shaped environment, there was a persistent 1-cell mapping asymmetry. The `FIND_SPACE` and `EXPLORE_UNKNOWN` states were under-mapping the traversable space by exactly one block, creating an artificially shortened map relative to the physical dimensions.

### Root Cause
The wall-marking logic and grid cell commitments were heavily dependent on the robot's physical starting position and sensor offsets. Noise in the absolute coordinates caused the block-counting threshold to trigger prematurely.

### Attempts & Fixes
- **Fix:** Decoupled the cell commitment logic from physical offsets, ensuring that grid-cell commitments are invariant across both `FIND_SPACE` and `EXPLORE_UNKNOWN`. Validated the mathematical fittability of blocks within the vertical arms, ensuring perfect synchronization between the mapper's logical grid and the environment's physical dimensions.

## 3. Issue: Grid Mapping Drift and Erroneous Block Counting

### Observation
In the `h_shape_3x` environment, the grid map suffered from severe structural drift. The passage width was incorrectly recorded as 18 rows (instead of 16), and `FIND_SPACE` was committing an unauthorized "extra" block at the end of sweeps to artificially re-sync the stretched map to the physical wall.

### Root Cause Analysis & Iterative Fixes

This issue required a multi-layered investigation, revealing several cascading bugs. The core problem revolved around how lateral drift (skid occurring during 180-degree end-of-row turns) was calculated and physically compensated for during the `MOVE_DOWN` (step-down to the next row) phase.

#### Phase 1: Adaptive Target Origin Misalignment
- **Observation:** `getAdaptiveMoveDownTarget` was producing incorrect compensation values.
- **Cause:** The adaptive target calculation used an absolute `0.0` origin instead of the robot's actual spawn coordinates (e.g., `-5.5`).
- **Fix:** Introduced `odom_start_x/y_` to anchor the adaptive drift calculations to the true physical spawn location at the moment `startMapping` is called.

#### Phase 2: Adaptive Target Override in `moveForwardOneBlock`
- **Observation:** Even with correct adaptive targets, the 18-row anomaly persisted.
- **Cause:** `moveForwardOneBlock()` utilized a global `pose_anchored_blocks_` gate. This gate forced the robot to advance exactly `0.30m` based on dead-reckoning (`pose_x/y`), ignoring the computed `enc_block_target_` during `MOVE_DOWN`.
- **Fix:** Conditionally disabled the pose-anchored gating during `MOVE_DOWN` (`down=true`).

#### Phase 3: The `resetEncoderBlock` Erasure
- **Observation:** The robot was still under-traveling during step-downs, driving exactly `0.30m` despite the adaptive logic commanding values like `0.385m` (to compensate for backward turn drift).
- **Cause:** Inside `moveForwardOneBlock`, the heading-lock branch unconditionally called `resetEncoderBlock()`. This function reset `enc_block_target_` back to the default `0.30m` right before the movement gate, silently erasing the adaptive target.
- **Fix:** Bypassed `resetEncoderBlock` in the heading-lock branch when `down=true`, since `MOVE_DOWN` already performs the necessary baseline reset and target assignment.

#### Phase 4: Pose Accumulation and 2-Row Jumps
- **Observation:** The map began showing abrupt 2-row jumps along the Y-axis.
- **Discussion Context:** Why did a correctly driven adaptive target cause the map to jump two rows? The robot was driving the correct distance to land exactly on the next grid line. However, the cell commitment logic `commitCellFromPose(down=true)` was reading the *absolute running pose* to determine grid position. This absolute pose included `~0.16m` to `~0.22m` of lateral body translation that happened *during the 180-degree turn*, before the `MOVE_DOWN` forward drive even started. 
- **Cause:** Because `last_commit_pose_x_/y_` was set at the end of the previous forward row, the `prog` calculation for the step-down measured `turn_drift + drive_distance` (e.g., `0.163m + 0.299m = 0.462m`). Since `0.46m` is more than 1.5 blocks (`0.45m`), the system mathematically rounded this to a 2-cell jump.
- **Fix:** Reset `last_commit_pose_x_/y_` to the current pose at the exact moment `MOVE_DOWN` begins driving (`enc_reset_done_`). This ensures `prog` strictly measures the isolated displacement from the step-down drive itself, eliminating the turn-drift contamination while preserving adaptive pose tracking.

#### Phase 5: The Min-Clamp Overshoot Cascade (The Final Bottleneck)
- **Observation:** The passage row count inflated to 20 rows (instead of 16), characterized by an alternating pattern of normal and skipped grid updates.
- **Discussion Context:** If the adaptive math perfectly calculated the remaining distance to the next grid boundary, why did the robot still fail to align correctly in the narrow passages?
- **Cause:** The breakdown occurred when the robot landed very close to a grid boundary. 
  1. The adaptive target reads the current pose `p` (e.g., `p = 5.934`).
  2. The next grid boundary is `next_p = 6.0`.
  3. The remaining distance is `(6.0 - 5.934) * 0.30m = 0.020m`.
  4. The code had a safety hard-clamp preventing any drive shorter than `0.15m` to prevent stalling.
  5. **The Fatal Flaw:** The robot was forced to drive `0.15m`, which physically pushed it `0.13m` *past* row 6, landing roughly halfway into the row 7 interval (`p = 6.43`).
  6. On the next step-down, the robot at `p = 6.43` targets `next_p = 7.0`. The remaining distance is `(7.0 - 6.43) * 0.30m = 0.17m`. It drives `0.17m` and lands on row 7.
  7. **Result:** What should have been one clean step-down was fractured into two tiny, clamped steps, artificially doubling the row count in those segments.
- **Fix:** 
  1. Removed the `0.15m` minimum clamp entirely. 
  2. Modified the integer-snap guard threshold from `0.05` to `0.50` blocks. 
  3. **Logic:** If the remaining gap to the next grid line is less than half a block, the target intentionally skips to the *subsequent* integer boundary (`next_p += 1`). This mathematically guarantees the calculated travel distance is always `>= 0.15m`, eliminating the need for a hard clamp and ensuring the robot cleanly crosses grid boundaries without cascading overshoots.

## 4. Final State & Map Integrity
Following the culmination of these interconnected fixes:
1. Turn drift is accurately tracked via absolute odometry.
2. The `MOVE_DOWN` logic dynamically adjusts target step sizes to perfectly absorb that drift.
3. The `0.50` block guard ensures the robot always drives a meaningful distance (`>= 0.15m`) to land exactly on the next integer grid boundary without artificial clamping or overshoot cascades.
4. Cell commitments are strictly derived from the isolated drive phase, preventing phantom multi-row jumps caused by turn-phase body translation.
5. The map structural integrity is preserved, resolving the passage row-count inflation and naturally eliminating the `FIND_SPACE` over-travel error, as the grid is now perfectly synced with physical distances.
