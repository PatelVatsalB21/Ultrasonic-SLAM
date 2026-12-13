# Configuration Reference (`ultra_config_t`)

Complete field-by-field guide to [`core/include/ultra_config.h`](../core/include/ultra_config.h). Call `ultra_config_default(&cfg)` first to populate safe baseline values, override only what matches your robot and environment, then pass `cfg` to `ultra_begin(&cfg, &hal)` (or live-update via `ultra_apply_config(&cfg)`).

> **Note on Defaults:** Defaults shown below come from `ultra_config_default()` in [`core/src/ultra_api.cpp`](../core/src/ultra_api.cpp). Fields not explicitly assigned in `ultra_config_default()` default to `0` / `false` via `memset(cfg, 0, ...)`.

---

## 1. Geometry & Hardware Constants

| Field | Type | Default | Units | Description & Effect on FSM |
| --- | --- | --- | --- | --- |
| `car_width_m` | `float` | `0.29` | m | Physical chassis width. Used in safety clearance checks and side-wall offset geometry. |
| `car_length_m` | `float` | `0.30` | m | Physical chassis length. Guides block sizing and forward/rear clearance expectations. |
| `wheel_base_m` | `float` | `0.29` | m | Left-to-right wheel track width. Used by differential drive mixing / kinematics. |
| `oneblock_dist_m` | `float` | `0.30` | m | **Core lattice cell size.** Defines physical distance per grid step (`block`). Both mapper and nav must use the same value for a saved map. |
| `metres_per_tick` | `float` | `0.0` | m/tick | Adapter-side encoder scale (`distance_per_rev_m / encoder_ticks_per_rev`). Exposed in config for Web UI calibration persistence. |
| `encoder_ticks_per_rev` | `uint32_t` | `0` | ticks | Adapter-side encoder pulses per wheel revolution (calibration UI). |
| `distance_per_rev_m` | `float` | `0.0` | m | Measured wheel circumference (`π × diameter`) for calibration UI. |
| `corner_align_front_mount_m` | `float` | `0.15` | m | Forward offset of `US_FRONT` from robot center. Subtracts sensor mount offset during `CORNER_ALIGN` wall distance calculation. |
| `wall_snap_side_mount_m` | `float` | `0.0` | m | Lateral offset of `US_LEFT` / `US_RIGHT` from robot center. Used by `wall_snap` to compute expected wall distance. |
| `corner_detect_m` | `float` | `0.60` | m | Front ultrasonic threshold during `CORNER_ALIGN` to recognize a facing wall. |

---

## 2. Boot Calibration (`CORNER_ALIGN`)

| Field | Type | Default | Units | Description & Effect on FSM |
| --- | --- | --- | --- | --- |
| `corner_align_enable` | `bool` | `true` | — | If `true`, mapper/nav start in `CORNER_ALIGN` to square pose against nearby corner walls before sweeping. Set `false` to start immediately in `MOVE_FORWARD` / `IDLE`. |
| `corner_align_wall_conv_m` | `float` | `0.22` | m | Expected distance from free-cell center to wall face after alignment. **Must match** between mapping and navigation. |
| `corner_align_settle_ticks` | `uint16_t` | `5` | ticks | Ticks (50 ms each) to wait stationary for ultrasonic echoes to stabilize during `CORNER_ALIGN`. |

---

## 3. Run-Time Correction (`wall_snap_*`)

| Field | Type | Default | Units | Description & Effect on FSM |
| --- | --- | --- | --- | --- |
| `wall_snap_enable` | `bool` | `false` | — | Enables complementary-filter pose nudging from side walls at block commits. Recommended `true` on real hardware. |
| `wall_snap_k` | `float` | `0.5` | `0..1` | Complementary-filter gain. Higher values trust ultrasonic wall distance more strongly over odometry. |
| `wall_snap_min_m` | `float` | `0.10` | m | Minimum valid side-wall reading accepted by wall-snap (filters near-field blind zone). |
| `wall_snap_max_m` | `float` | `1.0` | m | Maximum side-wall distance used for snapping (far walls have wider ultrasonic beam spread). |
| `wall_snap_gate_m` | `float` | `0.5` | m | Innovation gate: rejects wall-snap corrections larger than this (prevents jumping across openings). |
| `wall_snap_max_corr_cells` | `float` | `0.5` | cells | Maximum pose correction applied in a single block commit. |
| `wall_snap_front` | `bool` | `false` | — | Also corrects along-track position from `US_FRONT` when approaching a wall. |
| `wall_snap_hard_mode` | `bool` | `false` | — | Enables active **heading squaring** via linear regression on side-wall samples taken every 2 cm (`tilt = -atan(slope)`). |
| `wall_snap_hard_k` | `float` | `0.4` | `0..1` | Gain applied to the fitted wall slope heading correction. |
| `wall_snap_hard_max_gate_rad` | `float` | `0.12` | rad | Rejects slope corrections exceeding `~6.9°` (filters corners/obstacles). |
| `wall_snap_hard_max_corr_rad` | `float` | `0.035` | rad | Per-block clamp (`~2.0°`) on heading squaring adjustment. |

---

## 4. Slip Feed-Forward & Perpendicular Axis Lock

| Field | Type | Default | Units | Description & Effect on FSM |
| --- | --- | --- | --- | --- |
| `slip_ff_enable` | `bool` | `false` | — | Enables learned lateral drift compensation in open space (when no walls are nearby). |
| `slip_ff_k` | `float` | `1.0` | gain | Multiplier applied to learned EWMA slip estimate. |
| `slip_ewma_alpha` | `float` | `0.3` | `0..1` | Exponential moving average smoothing factor for updating systematic slip. |
| `slip_min_samples` | `uint16_t` | `4` | samples | Minimum wall-observed blocks required before slip feed-forward engages. |
| `slip_max_per_m` | `float` | `0.10` | m/m | Clamps learned lateral slip rate per metre traveled. |
| `slip_skip_after_turn` | `uint16_t` | `1` | blocks | Blocks to skip after a turn before sampling slip (avoids turn transient). |
| `slip_ff_max_corr_cells` | `float` | `0.0` | cells | Nav per-block cap on slip feed-forward correction. |
| `turn_skid_comp_cw_m` | `float` | `0.0` | m | Nav forward/lateral offset compensation applied after CW 90° turns. |
| `turn_skid_comp_ccw_m` | `float` | `0.0` | m | Nav offset compensation applied after CCW 90° turns. |
| `lock_perp_axis` | `bool` | `true` | — | Locks perpendicular grid axis during straight mapper sweeps to prevent row drift. |
| `lock_perp_monitor_enable` | `bool` | `true` | — | Monitors side-wall agreement with the locked axis; unlocks if cross-track error exceeds budget. |
| `lock_perp_budget_m` | `float` | `0.15` | m | Disagreement threshold before `lock_perp_monitor` allows real cross-track drift. |

---

## 5. Motion & Heading Control

| Field | Type | Default | Units | Description & Effect on FSM |
| --- | --- | --- | --- | --- |
| `speed_mps` | `float` | `0.5` | m/s | Target linear forward speed emitted via `set_velocity()`. Lower on real hardware if ultrasonic pings blur. |
| `turn_kp` | `float` | `4.5` | rad/s per rad | Proportional gain for both in-place `TURNING` / `NEXT_ROW` and forward heading hold. |
| `heading_ki` | `float` | `1.2` | — | Integral gain in forward PI heading controller (cancels steady-state wheel pull across rows). |
| `turn_max_vel` | `float` | `0.5` | rad/s | Maximum angular velocity outside creep zone (`0.8 × turn_max_vel` caps straight steering). |
| `turn_creep_zone` | `float` | `0.75` | rad | Angle error (`~43°`) below which turns slow down to `turn_creep_vel` to avoid overshoot. |
| `turn_creep_vel` | `float` | `0.05` | rad/s | Minimum angular velocity inside the creep zone. |
| `turn_stable_ticks` | `uint16_t` | `3` | ticks | Consecutive ticks within `yaw_tolerance` required to declare a turn complete. |
| `turn_timeout_ticks` | `uint16_t` | `200` | ticks | Nav safety timeout (`~10 s` at 20 Hz) before aborting a stalled turn (`0` = never). |
| `yaw_tolerance` | `float` | `0.01` | rad | Angular alignment threshold (`~0.57°`) for completing turns and gating lattice moves. |
| `heading_correction_kp` | `float` | `0.0` | — | Legacy/optional heading correction gain. |
| `heading_max_correction` | `float` | `0.0` | rad/s | Clamp for optional heading correction. |
| `use_proportional_turn` | `bool` | `true` | — | Uses proportional control (`turn_kp`) during turns instead of fixed bang-bang velocity. |
| `pose_anchored_blocks` | `bool` | `true` | — | Snaps block start anchors to ideal lattice centers (`cellToIdealPose`). Core feature of Ultrasonic-SLAM. |
| `lattice_phase_clamp_m` | `float` | `0.05` | m | Bounds how much phase offset lattice snapping injects into the next block (`±5 cm`), preventing rapid-fire commits. |
| `realign_yaw_threshold_deg` | `float` | `2.0` | deg | Mapper yaw error threshold that triggers in-place re-alignment. |
| `reaim_yaw_threshold` | `float` | `0.087` | rad | Nav cross-track heading deadband (`~5°`) before re-aiming toward lookahead waypoint. |
| `reaim_lookahead_cells` | `uint16_t` | `3` | cells | Nav pure-pursuit lookahead distance along planned path. |

---

## 6. Safety, Wall Classification & Braking Margins

| Field | Type | Default | Units | Description & Effect on FSM |
| --- | --- | --- | --- | --- |
| `min_safe_dist` | `float` | `0.20` | m | General minimum safe clearance distance. |
| `min_safe_dist_side` | `float` | `0.10` | m | Side-sensor threshold below which lateral clearance is unsafe. |
| `min_safe_dist_front` | `float` | `0.20` | m | Front/diagonal threshold triggering stop / `CHECK_CORNER` / `OBSTACLE_DETECTED`. |
| `corner_front_block_max_m` | `float` | `0.50` | m | Max front wall distance within which diagonal (`±45°`) sensors participate in corner confirmation. |
| `iterable_dist` | `float` | `0.40` | m | Distance threshold separating open traversable space from a blocking wall. |
| `iterable_dist_find_space` | `float` | `0.60` | m | Side-sensor threshold required in `FIND_SPACE` to recognize an open corridor gap. |
| `side_confirm_ticks` | `uint16_t` | `40` | ticks | Legacy parameter (superseded by `find_space_overshoot_m`). |
| `find_space_overshoot_m` | `float` | `0.13` | m | Extra forward distance driven after first clear side ping in `FIND_SPACE` so the rear bumper clears the corner before pivoting 90°. |
| `reentry_hysteresis` | `float` | `0.10` | m | Extra clearance margin above `iterable_dist` used by `NEXT_ROW` re-entry checks. |
| `commit_roundoff` | `float` | `0.15` | m | Remainder threshold at stop/corner used to decide whether partial block travel commits a cell. |
| `commit_wobble_m` | `float` | `0.0` | m | Extra jitter margin added to `commit_roundoff` on noisy chassis. |
| `overshoot_ignore_ratio` | `float` | `0.05` | ratio | Fraction of a block ignored when checking overshoot on stop (`ultra_config_default` sets `0.05f` at end for nav). |
| `forward_brake_margin_m` | `float` | `0.0` | m | Distance subtracted from target forward block travel to account for mechanical braking coast. |
| `step_down_brake_margin_m` | `float` | `0.015` | m | Brake margin during `MOVE_DOWN` row transitions. |
| `reverse_brake_margin_m` | `float` | `0.015` | m | Brake margin during reverse moves. |
| `wall_near_dist` | `float` | `0.0` | m | Optional near-wall classification threshold. |
| `turn_front_margin` | `float` | `0.0` | m | Extra front clearance required before pivoting. |
| `free_max_side_dist` | `float` | `0.70` | m | Max side distance within which side observations mark cells `CELL_FREE`. |
| `parallel_extra_margin` | `float` | `0.05` | m | Side-wall marking margin (`oneblock_dist_m + parallel_extra_margin`, e.g. `0.35 m`) preventing false wall marks in wide corridors. |
| `corner_front_block_max` | `float` | `0.40` | m | Front threshold used during corner block evaluation. |

---

## 7. Hardware Motor & IMU Calibration (Adapter-Used)

These fields are carried inside `ultra_config_t` so the Web UI and `ultra_apply_config()` manage all tuning in one struct; `core/` stores and returns them while your vehicle HAL reads them:

| Field | Type | Default | Units | Purpose |
| --- | --- | --- | --- | --- |
| `motor_left_trim`, `motor_right_trim` | `float` | `0.0` | PWM | Additive side trim (`0–40`) to fix left/right pull. |
| `motor_left_start_delay_ms`, `motor_right_start_delay_ms` | `float` | `0.0` | ms | Side-level startup hold-off (`0–200 ms`). |
| `motor_{fl,rl,fr,rr}_start_delay_ms` | `float` | `50, 0, 50, 0` | ms | Per-motor startup hold-off so mismatched gearboxes break away together (`0–500 ms`). |
| `motor_{fl,rl,fr,rr}_stop_delay_ms` | `float` | `0.0` | ms | Per-motor early PWM cut before stop so high-inertia gearboxes don't coast (`0–500 ms`). |
| `motor_{fl,rl,fr,rr}_min_pwm` | `float` | `70, 50, 70, 50` | `0..255` | Minimum PWM floor where each wheel reliably starts spinning. |
| `motor_{fl,rl,fr,rr}_max_pwm` | `float` | `100, 200, 100, 200` | `0..255` | Full-speed PWM ceiling per motor (balances mixed RPM gearboxes). |
| `motor_{fl,rl,fr,rr}_trim` | `float` | `0.0` | PWM | Per-motor additive PWM trim (`-30..+30`). |
| `imu_gyro_bias_radps` | `float` | `0.0` | rad/s | Boot-calibrated gyro Z bias snapshot. |
| `imu_gyro_scale` | `float` | `1.0` | scale | Multiplicative gyro sensitivity factor (`actual_deg / gyro_deg`). |

---

## 8. Map, Exploration & Nav Planner

| Field | Type | Default | Units | Description & Effect on FSM |
| --- | --- | --- | --- | --- |
| `map_size` | `uint16_t` | `64` | cells | Bounded arena side length (`map_size × map_size`) for `ultra_map_alloc()`. Ignored by `ultra_apply_config()`. |
| `hybrid_band_cols` | `uint16_t` | `0` | cells | Band width for `ULTRA_MODE_MAP_HYBRID` (`0` = auto). |
| `mapping_mode` | `ultra_mode_t` | `MAP_OFFLINE` | enum | Preferred mapping mode (`ULTRA_MODE_MAP_OFFLINE` or `ULTRA_MODE_MAP_HYBRID`). |
| `initial_mapsize` | `uint16_t` | `10` | cells | Legacy initial size hint. |
| `explore_unknown_enabled` | `bool` | `false` | — | Enables `EXPLORE_UNKNOWN` frontier recovery after serpentine sweep finishes. Must be `true` for non-convex rooms (`U`, `H`, `+`). |
| `explore_pose_anchored` | `bool` | `true` | — | Keeps pose anchoring active while traversing frontier paths. |
| `explore_overwrite_walls` | `bool` | `true` | — | Allows `EXPLORE_UNKNOWN` to clear false adjacent wall cells if live sensors read clear space. |
| `explore_turn_penalty` | `int16_t` | `3` | cost | Turn penalty used by frontier exploration pathfinder. |
| `wait_scan_ticks` | `uint16_t` | `8` | ticks | Settle ticks (`8 × 50 ms = 400 ms`) before deciding/replanning so multi-sensor round-robin pings refresh. |
| `obstacle_confirm_ticks` | `uint16_t` | `8` | ticks | Consecutive front-obstacle confirmations before marking an unmapped wall and replanning. |
| `pose_gate_enc_safety` | `float` | `1.5` | `× oneblock` | Encoder runaway safety cap during pose-gated exploration steps. |
| `nav_inflate_cost` | `float` | `4.0` | cost | Soft Dijkstra cost penalty applied to cells adjacent to walls (keeps routes centered in corridors). |
| `nav_inflate_no_diag` | `bool` | `true` | — | Forbids diagonal transitions adjacent to walls (prevents corner clipping). |
| `turn_penalty` | `float` | `3.0` | cost | Dijkstra penalty per heading change (favors smooth straight paths). |
| `noise_tolerance_blocks` | `uint16_t` | `2` | cells | Allowed map-vs-reality slack before navigation declares `nav_blocked`. |

---

## Related Documentation

- **[Application Note & C API Reference →](api-reference.md)** (`ultra_api.h`, `ultra_hal.h`, `ultra_status.h`, `ultra_types.h`)
- **[Calibration Guide →](calibration.md)** (how to measure and tune these parameters on a real car)
- **[Mapping (`UltraMapperCore`) →](mapping.md)** | **[Navigation (`UltraNavCore`) →](navigation.md)**
- [Back to Main README](../README.md)
