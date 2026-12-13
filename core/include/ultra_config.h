/* ultra_config.h — every tunable for the Ultrasonic-SLAM core, as a flat struct.
 *
 * Mirrors src/ultra_map_sim/config/params.yaml (mapper) and nav_params.yaml (nav).
 * The authoritative per-parameter meaning / measure-how / ranges live in
 * docs/11_CALIBRATION.md and docs/05_PARAMETERS.md — keep this in sync with them.
 *
 * EXCLUDED on purpose (docs/09 §9): drift_inject_* (sim-only test harness — on
 * hardware drift is real), ROS file-IO params (replaced by the web layer), and the
 * legacy servo/wheel_radius params. Single-precision (float) per docs/09 §12.5.
 *
 * Use ultra_config_default() (ultra_api.h) to get a struct pre-filled with the
 * current sim values, then override what you calibrate.
 */
#ifndef ULTRA_CONFIG_H
#define ULTRA_CONFIG_H

#include "ultra_types.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ultra_config_s {
  /* ── Geometry / hardware constants (docs/11 Stage 1) ───────────────────────── */
  float car_width_m;
  float car_length_m;
  float wheel_base_m;
  float oneblock_dist_m;        /* metres per grid cell (e.g. 0.30) */
  float metres_per_tick;        /* ESP32-only: wheel circumference / ticks-per-rev */
  uint32_t encoder_ticks_per_rev;
  float distance_per_rev_m;     /* measured wheel circumference */
  float corner_align_front_mount_m; /* front US fwd mount offset (URDF x, e.g. 0.15) */
  float wall_snap_side_mount_m;     /* side US mount offset (~0 centre-mounted) */
  float corner_detect_m;            /* facing a cardinal, front < this = corner wall */

  /* ── Boot calibration: corner-align (docs/11 Stage 2) ──────────────────────── */
  bool corner_align_enable;
  float corner_align_wall_conv_m;   /* free-cell-centre to wall-face; MUST match nav */
  uint16_t corner_align_settle_ticks;

  /* ── Run-time correction: wall-snap (docs/11 Stage 3, docs/13) ─────────────── */
  bool wall_snap_enable;
  float wall_snap_k;                /* complementary-filter gain 0..1 */
  float wall_snap_min_m;
  float wall_snap_max_m;
  float wall_snap_gate_m;
  float wall_snap_max_corr_cells;
  bool wall_snap_front;             /* also correct along-track from the front wall */
  bool wall_snap_hard_mode;         /* Hard mode: active heading squaring from side walls */
  float wall_snap_hard_k;           /* heading trim gain (default ~0.4) */
  float wall_snap_hard_max_gate_rad;/* rejection gate for slope tilt (default ~0.12 rad / 6.9 deg) */
  float wall_snap_hard_max_corr_rad;/* clamp per block (default ~0.035 rad / 2.0 deg) */

  /* ── Slip feed-forward: open-space drift (docs/13 §2) ──────────────────────── */
  bool slip_ff_enable;
  float slip_ff_k;
  float slip_ewma_alpha;
  uint16_t slip_min_samples;
  float slip_max_per_m;
  uint16_t slip_skip_after_turn;
  float slip_ff_max_corr_cells;     /* nav per-block cap */

  /* ── Turn-skid compensation (nav; mapper deferred — docs/13 §3,§7) ─────────── */
  float turn_skid_comp_cw_m;
  float turn_skid_comp_ccw_m;

  /* ── Monitored lock_perp_axis (mapper cross-track — docs/13 §2) ────────────── */
  bool lock_perp_axis;
  bool lock_perp_monitor_enable;
  float lock_perp_budget_m;

  /* ── Motion / heading ──────────────────────────────────────────────────────── */
  float speed_mps;
  float turn_kp;
  float heading_ki;        /* Integral gain for forward heading PI controller (cancels steady-state left-pull) */
  float turn_max_vel;
  float turn_creep_zone;
  float turn_creep_vel;
  uint16_t turn_stable_ticks;
  uint16_t turn_timeout_ticks;       /* nav: abort a TURNING spin after N ticks (0 = never) */
  float yaw_tolerance;              /* tight lattice gate; keep in double if float trips it (docs/09 §12.5) */
  float heading_correction_kp;
  float heading_max_correction;
  bool use_proportional_turn;
  bool pose_anchored_blocks;
  float lattice_phase_clamp_m;      /* Mode B phase-error clamp: max forward offset lattice snap
                                     * injects into the next block's starting progress. 0 = pure
                                     * Mode B (full snap to ix); ~0.05m = best-of-both: maintains
                                     * lattice alignment while bounding minimum physical block travel
                                     * to (oneblock - clamp), preventing rapid-fire commits. */
  float realign_yaw_threshold_deg;  /* mapper */
  float reaim_yaw_threshold;        /* nav */
  uint16_t reaim_lookahead_cells;   /* nav */

  /* ── Safety / overshoot / brake margins ────────────────────────────────────── */
  float min_safe_dist;
  float min_safe_dist_side;
  float min_safe_dist_front;
  float corner_front_block_max_m;
  float iterable_dist;
  float iterable_dist_find_space;
  uint16_t side_confirm_ticks;   /* consecutive clear side reads to confirm an opening (legacy) */
  float find_space_overshoot_m;  /* FIND_SPACE: metres to drive past first clear side read before
                                  * turning; ensures rear bumper corner clears the wall corner.
                                  * ~0.13 m for a 0.30x0.29 m car; tune up if clipping persists. */
  float reentry_hysteresis;
  float commit_roundoff;
  float commit_wobble_m;         /* per-stop chassis/sensor jitter margin (m); added to roundoff */
  float overshoot_ignore_ratio;
  float forward_brake_margin_m;
  float step_down_brake_margin_m;
  float reverse_brake_margin_m;
  float wall_near_dist;
  float turn_front_margin;
  float free_max_side_dist;
  float parallel_extra_margin;
  float corner_front_block_max;

  /* ── Hardware-only calibration (docs/11 Stage 6; absent in sim) ────────────── */
  float motor_left_trim;
  float motor_right_trim;
  /* Per-side startup delay (ms): hold one side at 0 PWM for this many milliseconds after
   * a stop→run transition, then release it.  Use this to compensate for a motor that starts
   * faster than the other: delay the fast side so both physically break away together.
   * Example: if left motors start 30 ms before the stiff right rear motor, set
   *   motor_left_start_delay_ms = 30,  motor_right_start_delay_ms = 0
   * Applies equally to forward moves and turns (any 0→moving transition).
   * Range 0–200 ms.  Both sides default to 0 (no delay). */
  float motor_left_start_delay_ms;
  float motor_right_start_delay_ms;

  /* Per-motor start delay (ms): additional hold-off per individual motor on stop→run.
   * Effective enable time = max(per_side_delay, per_motor_delay).
   * Use to synchronise front and rear motor breakaway when gearbox stiffness differs.
   * Example: front motors (200 RPM) start faster than rear (60 RPM) — delay fronts:
   *   motor_fl_start_delay_ms = 60, motor_fr_start_delay_ms = 60
   * Range 0–500 ms. All default to 0 (no extra delay). */
  float motor_fl_start_delay_ms;  /* Front-Left:  extra startup hold-off (ms) */
  float motor_rl_start_delay_ms;  /* Rear-Left:   extra startup hold-off (ms) */
  float motor_fr_start_delay_ms;  /* Front-Right: extra startup hold-off (ms) */
  float motor_rr_start_delay_ms;  /* Rear-Right:  extra startup hold-off (ms) */

  /* Per-motor stop delay (ms): cut this motor's PWM N ms *early* on run→stop.
   * Use to compensate for high-inertia gearboxes that coast longer after PWM cut.
   * Example: rear 60 RPM gearbox coasts ~200 ms longer than front 200 RPM:
   *   motor_rl_stop_delay_ms = 200, motor_rr_stop_delay_ms = 200
   * The motor is silenced early; other motors run until the commanded stop time.
   * Range 0–500 ms. All default to 0 (no early cut). */
  float motor_fl_stop_delay_ms;   /* Front-Left:  cut PWM this many ms before stop */
  float motor_rl_stop_delay_ms;   /* Rear-Left:   cut PWM this many ms before stop */
  float motor_fr_stop_delay_ms;   /* Front-Right: cut PWM this many ms before stop */
  float motor_rr_stop_delay_ms;   /* Rear-Right:  cut PWM this many ms before stop */

  /* Per-motor PWM transfer curves (PCA9685 — docs/20 Phase 2).
   * Each motor has an independent min_pwm (pickup-from-idle floor) and max_pwm (full-speed
   * ceiling), both in the 8-bit PWM domain (0–255).  This lets you mix motors of different
   * RPM ratings on the same car and compensate unit-to-unit variation.
   * The algorithm issues commands in m/s; hal_set_velocity() maps that to a 0–255 magnitude
   * and then scales it through each motor's [min_pwm, max_pwm] window:
   *   pwm = min_pwm + (max_pwm - min_pwm) * magnitude
   * Default: min=MOTOR_MIN_PWM(200), max=255 for all four motors (legacy behaviour). */
  float motor_fl_min_pwm;   /* Front-Left  motor: pickup PWM floor  (0–255) */
  float motor_fl_max_pwm;   /* Front-Left  motor: full-speed PWM ceiling (0–255) */
  float motor_rl_min_pwm;   /* Rear-Left   motor: pickup PWM floor  */
  float motor_rl_max_pwm;   /* Rear-Left   motor: full-speed ceiling */
  float motor_fr_min_pwm;   /* Front-Right motor: pickup PWM floor  */
  float motor_fr_max_pwm;   /* Front-Right motor: full-speed ceiling */
  float motor_rr_min_pwm;   /* Rear-Right  motor: pickup PWM floor  */
  float motor_rr_max_pwm;   /* Rear-Right  motor: full-speed ceiling */

  /* Per-motor individual trim (additive, applied after curve scaling).
   * Use when two motors on the same side run at different speeds even after curve tuning.
   * Range suggestion: -30 to +30. */
  float motor_fl_trim;      /* Front-Left  individual PWM trim */
  float motor_rl_trim;      /* Rear-Left   individual PWM trim */
  float motor_fr_trim;      /* Front-Right individual PWM trim */
  float motor_rr_trim;      /* Rear-Right  individual PWM trim */

  float imu_gyro_bias_radps;
  float imu_gyro_scale;             /* Multiplicative gyro sensitivity scale factor (1.0 = nominal) */

  /* ── Map / mode / exploration ──────────────────────────────────────────────── */
  uint16_t map_size;               /* bounded fixed arena side (docs/09 §6.3) */
  uint16_t hybrid_band_cols;       /* HYBRID band width (docs/19); band height fixed at 3. 0=auto */
  ultra_mode_t mapping_mode;       /* OFFLINE / HYBRID */
  uint16_t initial_mapsize;
  bool explore_unknown_enabled;
  bool explore_pose_anchored;
  bool explore_overwrite_walls;
  int16_t explore_turn_penalty;
  uint16_t wait_scan_ticks;        /* EXPLORE P12/P3 scan-settle ticks before drive/replan */
  uint16_t obstacle_confirm_ticks; /* EXPLORE P2 final-wp wall confirmations before marking */
  float pose_gate_enc_safety;      /* EXPLORE P2 pose-gate encoder runaway bound (×oneblock) */

  /* ── Nav planner ───────────────────────────────────────────────────────────── */
  float nav_inflate_cost;
  bool nav_inflate_no_diag;
  float turn_penalty;
  uint16_t noise_tolerance_blocks;
} ultra_config_t;

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ULTRA_CONFIG_H */
