// src/ultra_mapper.cpp
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <queue>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

// ── Non-tuneable architectural constants (do not move to YAML)
// ────────────────
constexpr int TIMER_MS = 50; // timer period in ms — must match build (20 Hz)

constexpr double SERVO_RIGHT = -1.57079632679; // radians (-90°)
constexpr double SERVO_LEFT = 1.57079632679;   // radians (+90°)

// YAW_TOLERANCE moved to params.yaml (yaw_tolerance). Constexpr removed.
constexpr double IMU_LOG_YAW_DELTA =
    0.01; // only log IMU when yaw changes > this

constexpr int GRID_UNKNOWN = 0;
constexpr int GRID_FREE = 1;
constexpr int GRID_WALL = 2;

// Directions
constexpr int DIR_TOP = 0;
constexpr int DIR_RIGHT = 1;
constexpr int DIR_DOWN = 2;
constexpr int DIR_LEFT = 3;
// ──────────────────────────────────────────────────────────────────────────────
// All tuneable constants below are loaded from params.yaml at startup.
// Do NOT add new tuneable constexpr here — add them to params.yaml instead.

enum class MapperState {
  IDLE,
  CORNER_ALIGN, // boot: measure start-corner walls -> wall-accurate origin
  MOVE_FORWARD,
  CHECK_CORNER,
  FIND_SPACE,
  MOVE_DOWN,
  NEXT_ROW,
  RE_ENTRY_RECOVERY,
  EXPLORE_UNKNOWN, // post-sweep exploration of reachable unmapped areas
  STOPPED
};

using namespace std::chrono_literals;

class UltraMapper : public rclcpp::Node {
public:
  UltraMapper()
      : Node("ultra_mapper"), speed_(0.5), min_safe_dist_(0.20),
        min_safe_dist_side_(0.10), min_safe_dist_front_(0.25),
        iterable_dist_(0.30), iterable_dist_find_space_(0.60),
        reentry_hysteresis_(0.1), yaw_tolerance_(0.001),
        // oneblock_ticks_ and turn_ticks_ removed — encoder-only movement
        wait_scan_ticks_(7), side_confirm_ticks_(3),
        obstacle_confirm_ticks_(3), parallel_extra_margin_(0.10),
        free_max_side_dist_(0.60), wall_near_dist_(0.35),
        turn_front_margin_(0.15), heading_correction_kp_(1.2),
        heading_max_correction_(0.08), use_proportional_turn_(true),
        turn_kp_(1.2), turn_max_vel_(1.0),
        turn_creep_zone_(0.05), turn_creep_vel_(0.12), turn_stable_count_(0),
        mapsize_(10), ref_offset_(5), current_dist_(10.0), current_yaw_(0.0),
        last_logged_yaw_(NAN), target_yaw_(0.0),
        state_(MapperState::IDLE), prev_state_(MapperState::IDLE),
        direction_(DIR_RIGHT), prev_direction_(DIR_RIGHT), ticks_(0),
        blocks_moved_(0), backtracked_blocks_(0), recovery_blocks_(0),
        dist_check_(0.0f), front_dist_(10.0), left_dist_(10.0),
        right_dist_(10.0), active_(false), re_entry(false), last_scan_size_(0),
        last_scan_angle_min_(0.0), last_scan_angle_inc_(0.0),
        obstacle_confirm_count_(0), side_clear_count_(0),
        find_move_ticks_remaining_(0), find_backtracking_mode_(false),
        previous_iter_find_space(false), scan_wait_(0), enc_reset_done_(false) {
    // ── Logging Initialization
    // ─────────────────────────────────────────────────────────
    // We log the absolute path of the current working directory to help the
    // user find the log.
    char cwd[1024];
    if (getcwd(cwd, sizeof(cwd)) != NULL) {
      RCLCPP_INFO(this->get_logger(),
                  "Debug log will be generated in: %s/ultra_debug.log", cwd);
    } else {
      RCLCPP_INFO(this->get_logger(), "Debug log target: ultra_debug.log");
    }
    log_event("Node initialized. Map size=" + std::to_string(mapsize_));

    // ── Motion control
    // ─────────────────────────────────────────────────────────
    this->declare_parameter("speed", 0.5);
    this->declare_parameter("min_safe_dist", 0.30);
    this->declare_parameter("min_safe_dist_side", 0.10);
    this->declare_parameter("min_safe_dist_front", 0.20);
    this->declare_parameter("iterable_dist", 0.4);
    this->declare_parameter("iterable_dist_find_space", 0.60);
    this->declare_parameter("reentry_hysteresis", 0.1);
    this->declare_parameter("yaw_tolerance", 0.005);
    // Issue-1 fix: max front distance for a diagonal corner to halt the sweep.
    // If front_dist exceeds this, a front-diagonal hit is treated as a side edge
    // to drive past, not a row-end corner. Large value (e.g. 99) = old behavior.
    this->declare_parameter("corner_front_block_max", 1.0);
    // Issue (u_shape, 2026-06-13b): anchor EXPLORE_UNKNOWN forward blocks to the
    // absolute pose lattice (like MOVE_FORWARD) instead of the raw encoder gate.
    // The old encoder gate fired at oneblock-margin then fully stopped and
    // snap-reset the encoder, DISCARDING the post-gate coast → ~0.35 m physical
    // per cell vs the 0.30 m of normal mapping (~16% overtravel). true = pose
    // anchored (fix). false = legacy raw-encoder gate.
    this->declare_parameter("explore_pose_anchored", true);

    speed_ = this->get_parameter("speed").as_double();
    min_safe_dist_ = this->get_parameter("min_safe_dist").as_double();
    min_safe_dist_side_ = this->get_parameter("min_safe_dist_side").as_double();
    min_safe_dist_front_ =
        this->get_parameter("min_safe_dist_front").as_double();
    iterable_dist_ = this->get_parameter("iterable_dist").as_double();
    iterable_dist_find_space_ =
        this->get_parameter("iterable_dist_find_space").as_double();
    reentry_hysteresis_ = this->get_parameter("reentry_hysteresis").as_double();
    yaw_tolerance_ = this->get_parameter("yaw_tolerance").as_double();
    corner_front_block_max_ =
        this->get_parameter("corner_front_block_max").as_double();
    explore_pose_anchored_ =
        this->get_parameter("explore_pose_anchored").as_bool();

    // ── Corner-align boot calibration (analytic, mirrors ultra_nav) ──────────
    // At map start: detect which cardinal directions have a near wall (probe by
    // ranging), then DEFINE the metric origin (pose_start_) analytically from
    // the two perpendicular walls so the lattice is wall-referenced from tick 0.
    // No physical "fit into the corner" drive (rejected — no rear sensor + turn
    // skid), so the same code validates here and in nav. See docs/08 §3 + 06.
    this->declare_parameter("corner_align_enable", true);
    this->declare_parameter("corner_align_wall_conv_m", 0.35);
    this->declare_parameter("corner_align_front_mount_m", 0.15);
    this->declare_parameter("corner_align_settle_ticks", 8);
    this->declare_parameter("corner_detect_m", 0.60);
    mapper_corner_align_enable_ =
        this->get_parameter("corner_align_enable").as_bool();
    mapper_corner_align_wall_conv_m_ =
        this->get_parameter("corner_align_wall_conv_m").as_double();
    mapper_corner_align_front_mount_m_ =
        this->get_parameter("corner_align_front_mount_m").as_double();
    mapper_corner_align_settle_ticks_ =
        this->get_parameter("corner_align_settle_ticks").as_int();
    mapper_corner_detect_m_ =
        this->get_parameter("corner_detect_m").as_double();

    // ── Run-time wall-snap (drift bounding, KNOWN walls only) ────────────────
    // Same as nav, with the mapper-specific guard: only snap to a cell ALREADY
    // committed as GRID_WALL — never the in-progress frontier (GRID_UNKNOWN).
    this->declare_parameter("wall_snap_enable", false);
    this->declare_parameter("wall_snap_k", 0.5);
    this->declare_parameter("wall_snap_min_m", 0.10);
    this->declare_parameter("wall_snap_max_m", 1.0);
    this->declare_parameter("wall_snap_gate_m", 0.5);
    this->declare_parameter("wall_snap_max_corr_cells", 0.5);
    this->declare_parameter("wall_snap_front", false);
    this->declare_parameter("wall_snap_side_mount_m", 0.0);
    this->declare_parameter("drift_inject_m_per_m", 0.0);
    // Bias direction RELATIVE TO HEADING (body frame, ported from nav): +pi/2 =
    // body-left, -pi/2 = body-right. Body-fixed is the physical model.
    this->declare_parameter("drift_inject_dir_rad", 1.5707963);
    this->declare_parameter("drift_inject_sigma_per_m", 0.0); // random-walk lat
    // ── Systematic-slip feed-forward (open-space, ported from nav) ────────────
    this->declare_parameter("slip_ff_enable", false);
    this->declare_parameter("slip_ff_k", 1.0);
    this->declare_parameter("slip_ewma_alpha", 0.3);
    this->declare_parameter("slip_min_samples", 4);
    this->declare_parameter("slip_max_per_m", 0.10);
    this->declare_parameter("slip_skip_after_turn", 1);
    // ── Monitored lock_perp_axis (replaces the blind lock; see docs/12) ───────
    // Lock the perpendicular grid coord only while a CONFIRMED side wall agrees
    // with the locked row within the budget; otherwise commit the snap-corrected
    // pose cell (let real cross-track drift into the map). No wall in range =>
    // fall back to locking, tagged [LOCKMON] unmonitored.
    this->declare_parameter("lock_perp_monitor_enable", true);
    this->declare_parameter("lock_perp_budget_m", 0.15);
    mapper_slip_ff_enable_ = this->get_parameter("slip_ff_enable").as_bool();
    mapper_slip_ff_k_ = this->get_parameter("slip_ff_k").as_double();
    mapper_slip_ewma_alpha_ =
        this->get_parameter("slip_ewma_alpha").as_double();
    mapper_slip_min_samples_ =
        this->get_parameter("slip_min_samples").as_int();
    mapper_slip_max_per_m_ = this->get_parameter("slip_max_per_m").as_double();
    mapper_slip_skip_after_turn_ =
        this->get_parameter("slip_skip_after_turn").as_int();
    mapper_lock_perp_monitor_enable_ =
        this->get_parameter("lock_perp_monitor_enable").as_bool();
    mapper_lock_perp_budget_m_ =
        this->get_parameter("lock_perp_budget_m").as_double();
    drift_inject_sigma_per_m_ =
        this->get_parameter("drift_inject_sigma_per_m").as_double();
    mapper_wall_snap_enable_ =
        this->get_parameter("wall_snap_enable").as_bool();
    mapper_wall_snap_k_ = this->get_parameter("wall_snap_k").as_double();
    mapper_wall_snap_min_m_ = this->get_parameter("wall_snap_min_m").as_double();
    mapper_wall_snap_max_m_ = this->get_parameter("wall_snap_max_m").as_double();
    mapper_wall_snap_gate_m_ =
        this->get_parameter("wall_snap_gate_m").as_double();
    mapper_wall_snap_max_corr_cells_ =
        this->get_parameter("wall_snap_max_corr_cells").as_double();
    mapper_wall_snap_front_ =
        this->get_parameter("wall_snap_front").as_bool();
    mapper_wall_snap_side_mount_m_ =
        this->get_parameter("wall_snap_side_mount_m").as_double();
    drift_inject_m_per_m_ =
        this->get_parameter("drift_inject_m_per_m").as_double();
    drift_inject_dir_rad_ =
        this->get_parameter("drift_inject_dir_rad").as_double();

    // ── Block / tick timing
    // ──────────────────────────────────────────────────── oneblock_delay_ticks
    // and turn_delay_ticks removed — encoder-only movement
    this->declare_parameter("initial_mapsize", 10);
    this->declare_parameter("wait_scan_ticks", 7);
    this->declare_parameter("side_confirm_ticks", 3);
    this->declare_parameter("obstacle_confirm_ticks", 3);
    mapsize_ = this->get_parameter("initial_mapsize").as_int();
    wait_scan_ticks_ = this->get_parameter("wait_scan_ticks").as_int();
    side_confirm_ticks_ = this->get_parameter("side_confirm_ticks").as_int();
    obstacle_confirm_ticks_ =
        this->get_parameter("obstacle_confirm_ticks").as_int();

    // overshoot_tolerance: fraction of one block. If enc_dist >=
    // (1-tol)*oneblock_dist_m at wall-hit, count one extra block (same semantic
    // as old tick tolerance, RTF-independent).
    this->declare_parameter("overshoot_tolerance", 0.0);
    this->declare_parameter("overshoot_ignore_ratio", 0.00);
    this->declare_parameter("reverse_brake_margin_m",
                            0.025); // early-stop margin to absorb motor coast
    this->declare_parameter("forward_brake_margin_m",
                            0.010); // forward pre-stop margin: fire block
                                    // commit this early to absorb forward coast
    overshoot_tolerance_ =
        this->get_parameter("overshoot_tolerance").as_double();
    overshoot_ignore_ratio_ =
        this->get_parameter("overshoot_ignore_ratio").as_double();
    reverse_brake_margin_m_ =
        this->get_parameter("reverse_brake_margin_m").as_double();
    forward_brake_margin_m_ =
        this->get_parameter("forward_brake_margin_m").as_double();
    // Motion-granularity (BUG-2) fix: the sweep used to do a full IMU
    // re-alignment at EVERY block boundary, during which the skid-steer body
    // creeps ~0.10 m BEFORE the encoder is reset — so the car physically
    // advanced ~0.40 m per block while the gate counted only 0.30 m. We now
    // re-align only when the heading has drifted past this threshold; below it
    // the car keeps driving straight and the physical pitch stays ≈ oneblock.
    this->declare_parameter("realign_yaw_threshold_deg", 1.0);
    realign_yaw_threshold_rad_ =
        this->get_parameter("realign_yaw_threshold_deg").as_double() * M_PI /
        180.0;
    // Pose-anchored block gate (docs/07 §6): commit each grid cell when the
    // absolute pose has advanced one oneblock along the heading since the last
    // commit, absorbing the skid-steer turn drift into the step. Fixes the
    // u_shape vertical over-count (~0.51 m/step → stretched map). Disable to
    // revert to the per-block encoder gate.
    this->declare_parameter("pose_anchored_blocks", true);
    pose_anchored_blocks_ =
        this->get_parameter("pose_anchored_blocks").as_bool();
    // Lateral-shear / row-jump fix: on each commit hold the grid axis the
    // current sweep state does NOT drive (see commitCellFromPose).
    this->declare_parameter("lock_perp_axis", true);
    lock_perp_axis_ = this->get_parameter("lock_perp_axis").as_bool();
    // MOVE_DOWN adaptive-target skip-ahead guard (getAdaptiveMoveDownTarget): if
    // the gap to the next row boundary is below this many blocks, skip to the row
    // AFTER (the short drive is deemed unreliable). Pure safety guard; the startup
    // wall-vs-spawn offset that used to trip it is now removed by LATTICE_ALIGN.
    this->declare_parameter("move_down_skip_ahead_block", 0.50);
    move_down_skip_ahead_block_ =
        this->get_parameter("move_down_skip_ahead_block").as_double();

    // ── Encoder-based block distance
    // ──────────────────────────────────────────
    this->declare_parameter("oneblock_dist_m", 0.30);
    this->declare_parameter("wheel_radius_enc", 0.05); // kept for YAML compat
    oneblock_dist_m_ = this->get_parameter("oneblock_dist_m").as_double();
    wheel_radius_enc_ = this->get_parameter("wheel_radius_enc").as_double();
    this->declare_parameter("smart_map_expand", false);
    this->declare_parameter("map_grow_factor", 1.25);
    smart_map_expand_ = this->get_parameter("smart_map_expand").as_bool();
    map_grow_factor_ = this->get_parameter("map_grow_factor").as_double();
    if (map_grow_factor_ < 1.05)
      map_grow_factor_ = 1.05; // floor: at least 5% growth
    RCLCPP_INFO(
        this->get_logger(),
        "Encoder block distance: oneblock_dist_m=%.3f  wheel_radius=%.3f",
        oneblock_dist_m_, wheel_radius_enc_);
    if (mapsize_ < 4)
      mapsize_ = 10;
    ref_offset_ = mapsize_ / 2;

    // ── Heading hold / IMU turn
    // ────────────────────────────────────────────────
    this->declare_parameter("heading_correction_kp", 1.2);
    this->declare_parameter("heading_max_correction",
                            0.08); // rad/s clamp on inline correction
    this->declare_parameter("use_proportional_turn", true);
    this->declare_parameter("turn_kp", 1.2);
    this->declare_parameter("turn_max_vel", 1.0);

    heading_correction_kp_ =
        this->get_parameter("heading_correction_kp").as_double();
    heading_max_correction_ =
        this->get_parameter("heading_max_correction").as_double();
    use_proportional_turn_ =
        this->get_parameter("use_proportional_turn").as_bool();
    turn_kp_ = this->get_parameter("turn_kp").as_double();
    turn_max_vel_ = this->get_parameter("turn_max_vel").as_double();
    this->declare_parameter("turn_creep_zone", 0.05);
    this->declare_parameter("turn_creep_vel", 0.12);
    // turn_stable_ticks_: how many consecutive ticks within yaw_tolerance_
    // before the turn is declared complete. 2 = ~100ms at 20 Hz — enough to
    // let the Gazebo physics angular velocity decay without re-triggering.
    this->declare_parameter("turn_stable_ticks", 5);
    turn_creep_zone_ = this->get_parameter("turn_creep_zone").as_double();
    turn_creep_vel_ = this->get_parameter("turn_creep_vel").as_double();
    turn_stable_ticks_ = this->get_parameter("turn_stable_ticks").as_int();

    // ── Wall-marking thresholds
    // ────────────────────────────────────────────────
    this->declare_parameter("parallel_extra_margin", 0.20);
    this->declare_parameter("wall_near_dist", 0.35);
    this->declare_parameter("turn_front_margin", 0.15);
    this->declare_parameter("free_max_side_dist", 0.60);
    this->declare_parameter("explore_unknown_enabled", true);

    parallel_extra_margin_ =
        this->get_parameter("parallel_extra_margin").as_double();
    wall_near_dist_ = this->get_parameter("wall_near_dist").as_double();
    turn_front_margin_ = this->get_parameter("turn_front_margin").as_double();
    free_max_side_dist_ = this->get_parameter("free_max_side_dist").as_double();
    explore_unknown_enabled_ =
        this->get_parameter("explore_unknown_enabled").as_bool();

    // Publishers
    cmd_vel_pub_ =
        this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    // Subscribers
    control_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/start_mapping", 10,
        std::bind(&UltraMapper::onControl, this, std::placeholders::_1));

    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
    // 5 Sensor setup
    sub_front_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/us/front", qos,
        std::bind(&UltraMapper::onFrontScan, this, std::placeholders::_1));

    sub_front_left_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/us/front_left", qos,
        std::bind(&UltraMapper::onFrontLeftScan, this, std::placeholders::_1));

    sub_front_right_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/us/front_right", qos,
        std::bind(&UltraMapper::onFrontRightScan, this, std::placeholders::_1));

    sub_left_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/us/left", qos,
        std::bind(&UltraMapper::onLeftScan, this, std::placeholders::_1));

    sub_right_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/us/right", qos,
        std::bind(&UltraMapper::onRightScan, this, std::placeholders::_1));

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
        "/imu", qos,
        std::bind(&UltraMapper::onImu, this, std::placeholders::_1));

    // Odometry — RTF-independent distance tracking via /odom (published by
    // diff_drive plugin)
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
        std::bind(&UltraMapper::onOdom, this, std::placeholders::_1));

    // Timer fires every TIMER_MS of wall-clock time.
    timer_ = this->create_wall_timer(std::chrono::milliseconds(TIMER_MS),
                                     std::bind(&UltraMapper::onTimer, this));

    // Map init
    grid_map_.assign(mapsize_, std::vector<int>(mapsize_, GRID_UNKNOWN));
    curr_pos_ = {mapsize_ / 2, mapsize_ / 2};
    prev_pos_ = curr_pos_;
    ref_offset_ = mapsize_ / 2;

    RCLCPP_INFO(
        this->get_logger(),
        "UltraMapper (Option B - direct angles) initialized. Map size=%d",
        mapsize_);
    log_event("Node initialized. Map size=" + std::to_string(mapsize_));
    {
      std::ostringstream ps;
      ps << std::fixed << std::setprecision(3)
         << "PARAMS: min_safe=" << min_safe_dist_
         << " iterable_fs=" << iterable_dist_find_space_
         << " obsConf=" << obstacle_confirm_ticks_
         << " oneblock=" << oneblock_dist_m_
         << " overshoot_tol=" << overshoot_tolerance_
         << " hdg_kp=" << heading_correction_kp_
         << " hdg_max=" << heading_max_correction_
         << " explore=" << (explore_unknown_enabled_ ? "ON" : "OFF");
      log_event(ps.str());
    }
  }

  ~UltraMapper() {
    log_event("Node shutting down.");
    if (debug_log_.is_open()) {
      debug_log_.close();
    }
  }

private:
  // ---------------------------
  // Logging helper
  // ---------------------------
  std::string now_str() {
    using namespace std::chrono;
    auto t = system_clock::now();
    auto tt = system_clock::to_time_t(t);
    auto ms = duration_cast<milliseconds>(t.time_since_epoch()) % 1000;
    std::ostringstream ss;
    ss << std::put_time(std::localtime(&tt), "%Y-%m-%d %H:%M:%S");
    ss << "." << std::setw(3) << std::setfill('0') << ms.count();
    return ss.str();
  }

  void log_event(const std::string &line) {
    if (!debug_log_.is_open()) {
      debug_log_.open("ultra_debug.log", std::ios::app);
      if (!debug_log_.is_open()) {
        static bool warned = false;
        if (!warned) {
          RCLCPP_ERROR(this->get_logger(),
                       "CRITICAL: Could not open ultra_debug.log for writing!");
          warned = true;
        }
        return;
      }
    }
    debug_log_ << now_str() << " | " << line << "\n";
    debug_log_.flush();
  }

  inline void commitPrevPos() { prev_pos_ = curr_pos_; }

  // ── Step-1 diagnostic (docs/08 §6): at each row, compare how far south we
  // have travelled according to three independent estimators, all in units of
  // grid cells, so we can tell which root-cause hypothesis is real:
  //   counter_cells  — the dead-reckoned block counter (current behavior)
  //   pose_cells     — continuous encoder-Δdistance × IMU-heading integration
  //   us_cells       — the step-down ultrasonic range vs its start reading
  // If pose≈counter but us is larger  → Hypothesis B (skid slip, odom-blind):
  //     the grid MUST be anchored to the ultrasonic ranges.
  // If pose≈us and both exceed counter → Hypothesis A (counter discards turn
  //     motion that odom does see): a continuous-pose grid fixes it.
  void logStep1Compare(double us_south_now) {
    if (us_south_ref_ < 0.0) {
      us_south_ref_ = us_south_now; // first row: capture the reference reading
    }
    double inv_block =
        (oneblock_dist_m_ > 1e-6) ? (1.0 / oneblock_dist_m_) : 0.0;
    int counter_cells =
        std::abs(curr_pos_[1] - pose_grid_origin_y_); // rows descended
    double pose_dist =
        std::sqrt((pose_x_ - pose_start_x_) * (pose_x_ - pose_start_x_) +
                  (pose_y_ - pose_start_y_) * (pose_y_ - pose_start_y_));
    double pose_cells = pose_dist * inv_block;
    double us_cells = (us_south_ref_ - us_south_now) * inv_block;
    std::ostringstream s;
    s << std::fixed << std::setprecision(3)
      << "STEP1_COMPARE: counter_cells=" << counter_cells
      << " pose_cells=" << pose_cells << " us_cells=" << us_cells << " | pose=("
      << pose_x_ << "," << pose_y_ << ")"
      << " us_south=" << us_south_now << " us_ref=" << us_south_ref_;
    log_event(s.str());
  }

  // ═══════════════════════════════════════════════════════════════════════════
  // FIX B — grid cell from ABSOLUTE pose, both axes (docs/06 2026-06-04,
  // docs/08)
  // ───────────────────────────────────────────────────────────────────────────
  // The old block-COUNTER (and the per-block carry patch) could not represent a
  // room whose long axis isn't the step-over axis: the per-block carry only
  // reaches the immediately-next block, so the step-over coast (which happens a
  // whole row later) was lost → width compression in h_shape_3x (8 cells vs
  // ~11).
  //
  // Fix B maps MEASURED DISTANCE, not counted steps: cell =
  // round(pose/oneblock) on BOTH axes, transformed into the grid frame (grid +X
  // = initial_yaw_ forward sweep, grid +Y = 90° left). This fixes the sweep
  // axis, the step-over axis, AND lateral shear with one uniform rule,
  // room-orientation agnostic. The pose is the ESP32-portable encoder-Δ ×
  // IMU-heading integration (identical on the real car). The grid stays integer
  // cells → dashboard unchanged.
  //
  // CAVEAT (being measured): Fix B faithfully follows pose lateral drift. The
  // STEP1_COMPARE instrumentation logs pose-cell vs the old counter so we can
  // quantify that drift and decide whether ultrasonic wall-correction is needed
  // to bound it (esp. large rooms / real hardware). See docs/08 §3.
  void poseToCell(int &cx, int &cy) {
    double dwx = pose_x_ - pose_start_x_;
    double dwy = pose_y_ - pose_start_y_;
    double c = std::cos(initial_yaw_), s = std::sin(initial_yaw_);
    double fwd = dwx * c + dwy * s;   // along initial heading → grid +X (sweep)
    double left = -dwx * s + dwy * c; // 90° left of heading   → grid +Y (step)
    double inv = (oneblock_dist_m_ > 1e-6) ? (1.0 / oneblock_dist_m_) : 0.0;
    cx = pose_grid_origin_x_ + (int)std::lround(fwd * inv);
    cy = pose_grid_origin_y_ + (int)std::lround(left * inv);
  }

  // Inverse of poseToCell: calculates the mathematically perfect absolute
  // pose (ix, iy) of the center of grid cell (cx, cy).
  void cellToIdealPose(int cx, int cy, double &ix, double &iy) {
    double fwd = (cx - pose_grid_origin_x_) * oneblock_dist_m_;
    double left = (cy - pose_grid_origin_y_) * oneblock_dist_m_;
    double c = std::cos(initial_yaw_), s = std::sin(initial_yaw_);
    double dwx = fwd * c - left * s;
    double dwy = fwd * s + left * c;
    ix = pose_start_x_ + dwx;
    iy = pose_start_y_ + dwy;
  }

  // Set curr_pos_ from the true pose on BOTH axes when a block fires. A light
  // guard guarantees ≥1 cell of progress on the intended (primary) axis so a
  // fired block never stalls; the perpendicular axis is taken straight from
  // pose (this is what captures step-over distance and lateral drift). `down`
  // selects the primary axis: MOVE_DOWN advances grid Y (step-over), forward
  // advances X.
  void commitCellFromPose(bool down) {
    int oldx = curr_pos_[0], oldy = curr_pos_[1];
    // LATTICE_ALIGN (Option A) capture: on the FIRST forward commit — i.e. mid
    // first sweep, BEFORE any sweep-reversal turn — record the constant startup
    // step-axis phase offset `o` (robot's spawn vs the wall-referenced lattice).
    // The first MOVE_DOWN deducts it (getAdaptiveMoveDownTarget) so it doesn't
    // spuriously skip a row. Captured here (pre-turn) so it excludes turn skid.
    if (!down && pose_origin_set_ && !mapper_step_phase_set_) {
      double dwx = pose_x_ - pose_start_x_, dwy = pose_y_ - pose_start_y_;
      double cs = std::cos(initial_yaw_), sn = std::sin(initial_yaw_);
      double left_blocks =
          (-dwx * sn + dwy * cs) / (oneblock_dist_m_ > 1e-6 ? oneblock_dist_m_ : 1.0);
      mapper_step_phase_o_ = left_blocks - std::round(left_blocks);
      mapper_step_phase_set_ = true;
      log_event("[LATTICE_PHASE] captured startup step-axis offset o=" +
                std::to_string(mapper_step_phase_o_) +
                " block (deducted on 1st MOVE_DOWN)");
    }
    // Post-turn skid window for the slip estimator: if the drive heading changed
    // since the last commit (a real turn), reset so the first post-turn commit
    // is skipped (its snap correction carries the one-time turn skid, not slip).
    if (std::fabs(normalizeAngle(target_yaw_ - mapper_last_commit_yaw_)) > 0.2)
      mapper_blocks_since_turn_ = 0;
    mapper_last_commit_yaw_ = target_yaw_;
    // ABSOLUTE-pose primary + locked perpendicular (reverted the 2026-06-05(3)
    // RELATIVE experiment, which was WRONG — see below).
    // ───────────────────────────────────────────────────────────────────────
    // The PRIMARY (driven) axis is taken from the absolute pose lattice
    // (poseToCell), so it reflects the robot's TRUE displacement — including
    // the large perpendicular drift the robot accumulates over a long sweep. In
    // h_shape_3x the body drifts ~0.8 m EAST per row (step 0.30 + sweep-drift
    // 0.19 + turn translation ~0.30), so it crosses the 3.45 m leg in only ~4
    // sweeps; those 4 sweeps SPAN the full width and must be placed ~3 cells
    // apart (step-over "jumps" of 2-3 cells are REAL drift, not bugs —
    // verified: 4 step-overs reach pose_x=3.45 m = the true leg width ≈11
    // cells). The RELATIVE commit forced +1 cell/step-over and COLLAPSED the
    // leg to 4 cells
    // ("only 4 rows, unreal"). The perpendicular axis is still LOCKED to its
    // prior cell so WITHIN-sweep jitter can't shear the row or jump
    // RE_ENTRY_RECOVERY onto the next row. A ≥1 guard keeps a fired block from
    // stalling. (prog/dcells are logged for diagnostics only.)
    int pcx = oldx, pcy = oldy;
    if (pose_origin_set_)
      poseToCell(pcx, pcy);
    double dh_c = std::cos(target_yaw_), dh_s = std::sin(target_yaw_);
    double prog = (pose_x_ - last_commit_pose_x_) * dh_c +
                  (pose_y_ - last_commit_pose_y_) * dh_s;
    int dcells = (oneblock_dist_m_ > 1e-6)
                     ? (int)std::lround(prog / oneblock_dist_m_)
                     : 1;
    curr_pos_[0] = pcx;
    curr_pos_[1] = pcy;
    // Driven-axis advance guard (perp set tentatively from pose). The perpendicular
    // LOCK decision is DEFERRED until after wall-snap so it can use the confirmed
    // side wall (monitored lock, see below) — replacing the old blind lock.
    if (down) {
      bool adv = (sweep_vertical_dir_ > 0) ? (curr_pos_[1] > oldy)
                                           : (curr_pos_[1] < oldy);
      if (!adv)
        curr_pos_[1] = oldy + sweep_vertical_dir_;
    } else {
      int step = (direction_ == DIR_RIGHT) ? 1 : -1;
      bool adv = (step > 0) ? (curr_pos_[0] > oldx) : (curr_pos_[0] < oldx);
      if (!adv)
        curr_pos_[0] = oldx + step;
    }
    // ── Run-time wall-snap FIRST (doc 08 §3 / docs/12) ──────────────────────
    // Corrects pose_start_ against CONFIRMED walls and reports the perpendicular
    // believed-vs-wall error for the monitored lock. Must run before the anchor
    // recompute below (which reads the corrected lattice via cellToIdealPose).
    tryMapperWallSnap();
    // ── Monitored lock_perp_axis (docs/12) ──────────────────────────────────
    // Lock the perpendicular grid coord ONLY while a confirmed side wall agrees
    // with the locked row within budget; otherwise commit the snap-corrected
    // pose cell (option a — let REAL cross-track drift into the map instead of
    // hiding it). No confirmed wall in range => fall back to locking, tagged
    // [LOCKMON] unmonitored so the open-space residual is visible in the log.
    {
      int pcx2 = oldx, pcy2 = oldy;
      if (pose_origin_set_)
        poseToCell(pcx2, pcy2); // re-read with snap-corrected pose_start_
      int oldperp = down ? oldx : oldy;
      int posecell_perp = down ? pcx2 : pcy2;
      int perp;
      bool locked;
      std::string why;
      if (!lock_perp_axis_) {
        perp = posecell_perp;
        locked = false;
        why = "lock_off";
      } else if (mapper_lock_perp_monitor_enable_ && mapper_last_perp_wall_seen_) {
        if (std::fabs(mapper_last_perp_e_) <= mapper_lock_perp_budget_m_) {
          perp = oldperp;
          locked = true;
          why = "wall_confirms";
        } else {
          perp = posecell_perp; // real drift > budget: use the truth (option a)
          locked = false;
          why = "drift>budget";
        }
      } else {
        perp = oldperp;
        locked = true;
        why = mapper_lock_perp_monitor_enable_ ? "unmonitored" : "monitor_off";
      }
      if (down)
        curr_pos_[0] = perp;
      else
        curr_pos_[1] = perp;
      log_event("[LOCKMON] " + std::string(down ? "down" : "fwd") +
                " locked=" + std::to_string((int)locked) +
                " perp=" + std::to_string(perp) +
                " old=" + std::to_string(oldperp) +
                " posecell=" + std::to_string(posecell_perp) +
                " e=" + std::to_string(mapper_last_perp_e_) +
                " wall_seen=" + std::to_string((int)mapper_last_perp_wall_seen_) +
                " (" + why + ")");
    }
    // Robustness (Path A): mark skipped intermediate cells FREE along the primary
    // axis so a long coast leaves no gap (never overwrites a WALL).
    fillFreeSegment(oldx, oldy, curr_pos_[0], curr_pos_[1], down);
    int perp_drift = down ? (curr_pos_[0] - oldx) : (curr_pos_[1] - oldy);
    log_event("[FIXB] commit cell=(" + std::to_string(curr_pos_[0]) + "," +
              std::to_string(curr_pos_[1]) + ") from=(" + std::to_string(oldx) +
              "," + std::to_string(oldy) + ") perp_drift=" +
              std::to_string(perp_drift) + " dcells=" + std::to_string(dcells) +
              " prog=" + std::to_string(prog) + " pose=(" +
              std::to_string(pose_x_) + "," + std::to_string(pose_y_) + ")");
    // ── [TRUTH] drift visibility: believed (pose_x_/y_) vs TRUE displacement
    // from the pose origin (raw odom). offset = believed − true = the drift.
    {
      double tdx = enc_last_x_ - pose_origin_raw_x_;
      double tdy = enc_last_y_ - pose_origin_raw_y_;
      log_event("[TRUTH] cell=(" + std::to_string(curr_pos_[0]) + "," +
                std::to_string(curr_pos_[1]) + ") believed=(" +
                std::to_string(pose_x_) + "," + std::to_string(pose_y_) +
                ") raw=(" + std::to_string(tdx) + "," + std::to_string(tdy) +
                ") offset=(" + std::to_string(pose_x_ - tdx) + "," +
                std::to_string(pose_y_ - tdy) + ")");
    }
    mapper_blocks_since_turn_++; // age the post-turn skid window (slip estimator)
    // Anchor reference for the pose-anchored block gate: the next block
    // measures its forward progress from the MATHEMATICAL IDEAL center of this
    // cell, NOT the physically drifted pose. This adaptive drift correction
    // ensures that if the robot overshot or laterally drifted by 0.1m, the next
    // block will naturally drive 0.3m - 0.1m = 0.2m to pull it perfectly back
    // to the lattice.
    if (pose_anchored_blocks_ && pose_origin_set_) {
      cellToIdealPose(curr_pos_[0], curr_pos_[1], last_commit_pose_x_,
                      last_commit_pose_y_);
    } else {
      last_commit_pose_x_ = pose_x_;
      last_commit_pose_y_ = pose_y_;
    }
    last_commit_pose_valid_ = true;
  }

  // Fill the cells strictly between (x0,y0) and (x1,y1) FREE along the primary
  // axis (`down` => Y axis, else X). Used after a pose-derived commit so a
  // multi-cell jump (long coast) does not leave UNKNOWN holes in the swept
  // lane. Never overwrites a WALL; only promotes UNKNOWN -> FREE.
  void fillFreeSegment(int x0, int y0, int x1, int y1, bool down) {
    // Intermediate cells are strictly interior to the just-committed move, so
    // they are already inside the allocated grid — bounds-check rather than
    // expand (expandMap would shift every coordinate and invalidate the loop).
    int rows = (int)grid_map_.size();
    int cols = rows > 0 ? (int)grid_map_[0].size() : 0;
    if (down) {
      if (x0 != x1 || x0 < 0 || x0 >= cols)
        return; // lateral drift too — ambiguous, skip fill
      int step = (y1 > y0) ? 1 : -1;
      for (int y = y0 + step; y != y1; y += step) {
        if (y < 0 || y >= rows)
          continue;
        if (grid_map_[y][x0] == GRID_UNKNOWN)
          grid_map_[y][x0] = GRID_FREE;
      }
    } else {
      if (y0 != y1 || y0 < 0 || y0 >= rows)
        return;
      int step = (x1 > x0) ? 1 : -1;
      for (int x = x0 + step; x != x1; x += step) {
        if (x < 0 || x >= cols)
          continue;
        if (grid_map_[y0][x] == GRID_UNKNOWN)
          grid_map_[y0][x] = GRID_FREE;
      }
    }
  }

  // ---------------- Sensor helpers ----------------
  double medianRange(const sensor_msgs::msg::LaserScan &scan) {
    std::vector<double> vals;
    vals.reserve(scan.ranges.size());
    int close_count = 0;
    for (float r : scan.ranges) {
      if (!std::isfinite(r))
        continue;
      if (r <= 0.02) {
        close_count++;
      } else {
        vals.push_back(r);
      }
    }
    if (!vals.empty()) {
      size_t mid = vals.size() / 2;
      std::nth_element(vals.begin(), vals.begin() + mid, vals.end());
      return vals[mid];
    }
    if (close_count > 0) {
      return 0.01; // sensor clipping into wall
    }
    return 10.0; // out of range
  }

  // ---------------------------
  // Scan helpers (Option B)
  // store the last scan so we can compute distances for arbitrary angles
  // ---------------------------
  std::vector<float> last_scan_ranges_;
  int last_scan_size_;
  double last_scan_angle_min_;
  double last_scan_angle_inc_;

  void onFrontScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    front_dist_ = medianRange(*msg);
    static double prev = 0;
    if (std::fabs(front_dist_ - prev) > 0.02) {
      std::ostringstream s;
      s << "Scan processed: front_dist=" << front_dist_;
      log_event(s.str());
      prev = front_dist_;
    }
  }

  void onFrontLeftScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    front_left_dist_ = medianRange(*msg);
    static double prev = 0;
    if (std::fabs(front_left_dist_ - prev) > 0.02) {
      std::ostringstream s;
      s << "Scan processed: front_left_dist=" << front_left_dist_;
      log_event(s.str());
      prev = front_left_dist_;
    }
  }

  void onFrontRightScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    front_right_dist_ = medianRange(*msg);
    static double prev = 0;
    if (std::fabs(front_right_dist_ - prev) > 0.02) {
      std::ostringstream s;
      s << "Scan processed: front_right_dist=" << front_right_dist_;
      log_event(s.str());
      prev = front_right_dist_;
    }
  }

  void onLeftScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    left_dist_ = medianRange(*msg);
    static double prev = 0;
    if (std::fabs(left_dist_ - prev) > 0.02) {
      std::ostringstream s;
      s << "Scan processed: left_dist=" << left_dist_;
      log_event(s.str());
      prev = left_dist_;
    }
    // Emit SENSOR_SNAPSHOT only if any sensor changed > 0.02 m or every 20
    // ticks
    {
      double vals[5] = {front_dist_, front_left_dist_, front_right_dist_,
                        left_dist_, right_dist_};
      bool changed = (++snapshot_tick_ >= 20);
      for (int i = 0; i < 5 && !changed; ++i)
        changed = (std::fabs(vals[i] - snapshot_last_[i]) > 0.02);
      if (changed) {
        std::ostringstream s;
        s << std::fixed << std::setprecision(3)
          << "SENSOR_SNAPSHOT: F=" << front_dist_ << " FL=" << front_left_dist_
          << " FR=" << front_right_dist_ << " L=" << left_dist_
          << " R=" << right_dist_;
        log_event(s.str());
        for (int i = 0; i < 5; ++i)
          snapshot_last_[i] = vals[i];
        snapshot_tick_ = 0;
      }
    }
  }

  void onRightScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    right_dist_ = medianRange(*msg);
    static double prev = 0;
    if (std::fabs(right_dist_ - prev) > 0.02) {
      std::ostringstream s;
      s << "Scan processed: right_dist=" << right_dist_;
      log_event(s.str());
      prev = right_dist_;
    }
    // SENSOR_SNAPSHOT is emitted by onLeftScan; no duplicate needed here
  }

  inline double frontDist(int = 0) const {
    return front_dist_;
  }
  inline double leftDist(int = 0) const {
    return left_dist_;
  }
  inline double rightDist(int = 0) const {
    return right_dist_;
  }

  // ---------------------------
  // Odometry callback — tracks Euclidean distance for encoder-based block
  // counting /odom is published by libgazebo_ros_diff_drive.so (no extra nodes
  // needed)
  // ---------------------------
  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    double x = msg->pose.pose.position.x;
    double y = msg->pose.pose.position.y;

    // Always keep enc_last up to date — resetEncoderBlock() uses this even
    // before enc_valid_ is set (e.g. when called from heading-lock init path).
    enc_last_x_ = x;
    enc_last_y_ = y;

    if (!enc_valid_) {
      // First message: set reference point and mark valid
      enc_ref_x_ = x;
      enc_ref_y_ = y;
      odom_start_x_ = x;
      odom_start_y_ = y;
      enc_valid_ = true;
      enc_dist_ = 0.0;
      RCLCPP_INFO(this->get_logger(),
                  "[ENC] /odom received. Reference set at (%.4f, %.4f)", x, y);
      log_event("[ENC] /odom reference set at (" + std::to_string(x) + ", " +
                std::to_string(y) + ")");
      return;
    }

    double dx = x - enc_ref_x_;
    double dy = y - enc_ref_y_;
    enc_dist_ = std::sqrt(dx * dx + dy * dy);

    // ── ESP32-portable continuous pose (Step 1, additive — does NOT yet drive
    // control flow). See docs/08_REALWORLD_POSE_DESIGN.md.
    // We integrate a *scalar* distance increment (exactly what the real robot's
    // slotted-disc + LM393 encoders provide) along the *IMU* heading. In Gazebo
    // the scalar increment is the magnitude of the /odom position delta; on
    // ESP32 it would be (Δticks * metres_per_tick). Heading is always the IMU
    // yaw — we deliberately do NOT use /odom orientation, to mirror hardware.
    if (!pose_origin_set_) {
      pose_prev_ox_ = x;
      pose_prev_oy_ = y;
      pose_origin_raw_x_ = x; // TRUE odom at the pose origin (for [TRUTH] log)
      pose_origin_raw_y_ = y;
      pose_x_ = 0.0;
      pose_y_ = 0.0;
      pose_origin_set_ = true;
    } else {
      double odx = x - pose_prev_ox_;
      double ody = y - pose_prev_oy_;
      // True encoder-equivalent scalar: dot product of displacement with
      // heading. This correctly ignores lateral slip and rotational origin
      // swing, and naturally handles forward vs reverse without needing
      // last_lin_cmd_.
      double ds = odx * std::cos(current_yaw_) + ody * std::sin(current_yaw_);
      pose_x_ += ds * std::cos(current_yaw_);
      pose_y_ += ds * std::sin(current_yaw_);
      // ── Synthetic drift injection (SIM-ONLY test harness) ─────────────────
      // BODY-FIXED lateral model (ported from nav): the bias is perpendicular to
      // the CURRENT heading (current_yaw_ + dir, default +pi/2 = body-left), so a
      // repeatable chassis pull alternates world-direction per row and never adds
      // along-track over-travel — the physically faithful model. Optional random
      // term on the same axis = the irreducible part the feed-forward can't cancel.
      // All =0 (default) restores exact behaviour.
      if (drift_inject_m_per_m_ != 0.0 || drift_inject_sigma_per_m_ != 0.0) {
        double mag = std::fabs(ds);
        double lat = current_yaw_ + drift_inject_dir_rad_;
        double amt = drift_inject_m_per_m_ * mag;
        if (drift_inject_sigma_per_m_ != 0.0 && mag > 0.0) {
          std::normal_distribution<double> n(0.0, drift_inject_sigma_per_m_ *
                                                      std::sqrt(mag));
          amt += n(drift_rng_);
        }
        pose_x_ += amt * std::cos(lat);
        pose_y_ += amt * std::sin(lat);
      }
      pose_prev_ox_ = x;
      pose_prev_oy_ = y;
    }
  }

  double getAdaptiveMoveDownTarget() {
    if (!enc_valid_) return oneblock_dist_m_;

    // ── Reference the step-down boundaries to the SAME lattice the cell grid
    // uses (continuous pose vs pose_start_, in oneblock_dist_m_ units), NOT the
    // raw spawn odom. (2026-06-21f) Two reasons:
    //   1. corner-align shifts pose_start_ to the wall-derived origin but leaves
    //      odom_start_ at the spawn pose — so the old odom-referenced snap put
    //      the row boundaries on a DIFFERENT grid than cellToIdealPose/poseToCell,
    //      leaving a constant cross-row offset after calibration.
    //   2. pose_x_/y_ is the along-heading integrated pose (rejects lateral
    //      slip) — exactly what poseToCell commits cells against. The old raw
    //      odom delta included lateral drift, so move-down could snap to a row
    //      boundary the cell grid disagreed with. Using pose unifies them.
    // Falls back to spawn odom only before the pose origin exists (never during
    // an actual MOVE_DOWN).
    double dwx, dwy;
    if (pose_origin_set_) {
      dwx = pose_x_ - pose_start_x_;
      dwy = pose_y_ - pose_start_y_;
    } else {
      dwx = enc_last_x_ - odom_start_x_;
      dwy = enc_last_y_ - odom_start_y_;
    }
    double c = std::cos(initial_yaw_), s = std::sin(initial_yaw_);
    double fwd = dwx * c + dwy * s;
    double left = -dwx * s + dwy * c;

    double angle_diff = current_yaw_ - initial_yaw_;
    while (angle_diff > M_PI) angle_diff -= 2 * M_PI;
    while (angle_diff < -M_PI) angle_diff += 2 * M_PI;

    double inv = (oneblock_dist_m_ > 1e-6) ? (1.0 / oneblock_dist_m_) : 0.0;
    double p = 0.0;
    if (std::abs(angle_diff) < M_PI / 4.0) {
      p = fwd * inv;
    } else if (std::abs(angle_diff) > 3.0 * M_PI / 4.0) {
      p = -fwd * inv;
    } else if (angle_diff > 0) {
      p = left * inv;
    } else {
      p = -left * inv;
    }

    // ── LATTICE_ALIGN (Option A): deduct the one-time startup step-axis offset ──
    // corner-align anchors the lattice to the WALLS, not the spawn, so the robot's
    // FIRST sweep row sits ~o block off the wall-referenced lattice on the step axis
    // (spawn isn't exactly the convention distance from the walls). Without this,
    // the FIRST move-down sees p≈o(+turn) and the skip-ahead guard below drops a
    // whole row (verified clean-run log: o≈0.34, p=0.52 → skipped row 1). We deduct
    // the constant startup phase `o` (captured pre-turn on the first forward commit,
    // see commitCellFromPose) so the first step lands on a CONSECUTIVE row instead.
    // Only the constant offset is removed — real (h_shape) multi-cell drift is the
    // ACCUMULATED part and survives, so leg widths are preserved. Applied once, then
    // consumed; later move-downs are already re-anchored on the lattice. NOTE: the
    // commit still uses poseToCell (unshifted, wall-referenced) so nav parity holds:
    // with |o|<0.5, lround(o+k)=k, i.e. the robot drives to o+k but commits row k.
    if (mapper_step_phase_set_ && !mapper_first_movedown_done_) {
      p -= mapper_step_phase_o_;
    }
    mapper_first_movedown_done_ = true;

    // Snap p to the next integer grid boundary. Guard threshold =
    // move_down_skip_ahead_block (default 0.50): if the remaining gap to the next
    // integer is below it, the short drive is deemed unreliable so we skip to the
    // integer AFTER next. With the LATTICE_ALIGN deduction above the startup offset
    // no longer trips this, so it is back to a pure SAFETY guard (genuinely tiny
    // gaps only — e.g. a real multi-cell h_shape step landing just past a boundary).
    // Example: p=5.934 → gap=0.066 < 0.50 → skip to next_p=7 (dist=0.320m).
    double next_p = std::ceil(p);
    if (next_p - p < move_down_skip_ahead_block_) {
      next_p += 1.0;
    }

    double dist = (next_p - p) * oneblock_dist_m_;
    // Upper clamp only. Cap at 1.5 blocks to prevent skipping more than one grid
    // row in a single step (a too-large gap would otherwise jump 2+ rows).
    double dist_cap = 1.5 * oneblock_dist_m_;
    if (dist > dist_cap) dist = dist_cap;
    
    log_event("[ADAPTIVE] MOVE_DOWN target adjusted. p=" + std::to_string(p) +
              " next_p=" + std::to_string(next_p) +
              " dist=" + std::to_string(dist) + " startup_o=" +
              std::to_string(mapper_step_phase_o_));
    return dist;
  }

  // Reset the encoder distance accumulator at the start of each new block.
  // If snap_to_current is false, advance the reference point by exactly the
  // target block distance along the traveled vector, preserving any distance
  // overshot.
  void resetEncoderBlock(bool snap_to_current = true) {
    if (snap_to_current) {
      enc_ref_x_ = enc_last_x_;
      enc_ref_y_ = enc_last_y_;
      enc_dist_ = 0.0;
    } else {
      double dx = enc_last_x_ - enc_ref_x_;
      double dy = enc_last_y_ - enc_ref_y_;
      double dist = std::sqrt(dx * dx + dy * dy);
      if (dist >= enc_block_target_ && dist > 0.0) {
        enc_ref_x_ += (dx / dist) * enc_block_target_;
        enc_ref_y_ += (dy / dist) * enc_block_target_;
        double new_dx = enc_last_x_ - enc_ref_x_;
        double new_dy = enc_last_y_ - enc_ref_y_;
        enc_dist_ = std::sqrt(new_dx * new_dx + new_dy * new_dy);
      } else {
        enc_ref_x_ = enc_last_x_;
        enc_ref_y_ = enc_last_y_;
        enc_dist_ = 0.0;
      }
    }
    enc_block_target_ = oneblock_dist_m_; // full block by default
  }

  // ---------------------------
  // Callbacks
  // ---------------------------
  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg) {
    tf2::Quaternion q(msg->orientation.x, msg->orientation.y,
                      msg->orientation.z, msg->orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    yaw = normalizeAngle(yaw);
    if (std::isnan(last_logged_yaw_) ||
        std::fabs(yaw - last_logged_yaw_) > IMU_LOG_YAW_DELTA) {
      std::ostringstream s;
      s << "IMU yaw update: yaw=" << yaw;
      log_event(s.str());
      last_logged_yaw_ = yaw;
    }
    current_yaw_ = yaw;
  }

  void onControl(const std_msgs::msg::Bool::SharedPtr msg) {
    if (msg->data)
      startMapping();
    else
      stopMapping();
  }

  // ---------------------------
  // Public-like helpers (modular)
  // ---------------------------
  void startMapping() {
    active_ = true;
    state_ = MapperState::IDLE;
    ticks_ = 0;
    blocks_moved_ = 0;
    row_start_x_ = curr_pos_[0];
    row_start_y_ = curr_pos_[1];
    backtracked_blocks_ = 0;
    prev_pos_ = curr_pos_;
    re_entry = false;
    recovery_blocks_ = 0;
    find_move_ticks_remaining_ = 0;
    find_backtracking_mode_ = false;
    previous_iter_find_space = false;
    next_row_phase_ = 0;
    recovery_phase_ = 0;
    turn_complete_ = false;
    enc_reset_done_ = false;
    heading_locked_ =
        false; // always start fresh — prevents stale lock from prior state
    turn_stable_count_ = 0; // reset stability counter on restart
    initial_yaw_captured_ =
        false; // re-capture in IDLE so restart works correctly
    mapper_corner_align_done_ =
        false; // re-run boot corner-align on each (re)start
    // Mark the starting cell as FREE immediately — the car is physically there,
    // and updateMapSegment won't mark it until the first wall hit.
    grid_map_[curr_pos_[1]][curr_pos_[0]] = GRID_FREE;
    // Step-1 pose baseline: remember the continuous-pose value and the grid
    // cell at the moment mapping starts, so the pose-derived cell can be
    // compared to the counter-derived curr_pos_ on the same origin. (docs/08)
    pose_start_x_ = pose_x_;
    pose_start_y_ = pose_y_;
    odom_start_x_ = enc_last_x_;
    odom_start_y_ = enc_last_y_;
    pose_grid_origin_x_ = curr_pos_[0];
    pose_grid_origin_y_ = curr_pos_[1];
    // Pose-anchored block gate: the first block measures progress from the
    // spawn pose. Updated at every commit thereafter (commitCellFromPose).
    last_commit_pose_x_ = pose_x_;
    last_commit_pose_y_ = pose_y_;
    last_commit_pose_valid_ = true;
    us_south_ref_ = -1.0; // re-capture step-down US reference on this run
    pose_block_end_valid_ =
        false; // no inter-block carry until first block ends
    log_event("startMapping: marked starting cell (" +
              std::to_string(curr_pos_[0]) + "," +
              std::to_string(curr_pos_[1]) + ") as GRID_FREE");
    log_event("Mapping STARTED");
    RCLCPP_INFO(this->get_logger(), "Mapping STARTED");
  }

  void stopMapping() {
    // updateMapSegment is only meaningful during normal sweep states.
    // In EXPLORE_UNKNOWN, prev_pos_ is kept in sync with curr_pos_ per-step
    // via commitPrevPos(), so there is nothing to flush here. Calling it in
    // EXPLORE_UNKNOWN would create a phantom block from a stale prev_pos_.
    if (active_ && state_ != MapperState::EXPLORE_UNKNOWN)
      updateMapSegment(false);
    active_ = false;
    state_ = MapperState::STOPPED;
    moveRobot(0.0, 0.0);
    closeOpenWalls(); // seal UNKNOWN gaps adjacent to FREE space
    printMapToConsole();
    saveMapToFile();
    log_event("Mapping STOPPED - map saved");
    RCLCPP_INFO(this->get_logger(), "Mapping STOPPED and map saved");
  }

  // Transition into EXPLORE_UNKNOWN for physical frontier exploration.
  // Call this instead of stopMapping() when normal sweep ends — so the robot
  // physically visits reachable UNKNOWN areas before sealing the map.
  void startExploreUnknown() {
    if (!explore_unknown_enabled_) {
      log_event("startExploreUnknown: explore_unknown_enabled=false -> "
                "stopping directly");
      stopMapping();
      return;
    }
    log_event("startExploreUnknown: transitioning to EXPLORE_UNKNOWN for "
              "frontier exploration");
    RCLCPP_INFO(this->get_logger(),
                "startExploreUnknown: starting frontier exploration");
    explore_path_.clear();
    explore_path_index_ = 0;
    explore_phase_ = 0;
    explore_move_ticks_ = 0;
    explore_obs_confirm_ = 0;
    explore_visited_cells_.clear();
    scan_wait_ = 0;
    heading_locked_ = false;
    resetEncoderBlock(); // fresh encoder reference for explore moves
    state_ = MapperState::EXPLORE_UNKNOWN;
  }

  // Movement primitives
  void moveRobot(double lin, double ang) {
    geometry_msgs::msg::Twist t;
    t.linear.x = lin;
    t.angular.z = ang;
    cmd_vel_pub_->publish(t);
    last_lin_cmd_ =
        lin; // sign of drive dir for the encoder-equivalent Δdistance
    std::ostringstream s;
    s << "Motion command: linear=" << lin << " angular=" << ang;
    log_event(s.str());
  }

  void moveForwardOneBlock(bool down = false) {
    if (!heading_locked_) {
      // Use the robust 3-zone IMU controller for ALL heading corrections.
      // This breaks static friction for tiny errors (via turn_creep_vel)
      // and guarantees perfect alignment before driving.
      if (!performImuTurn(target_yaw_))
        return; // keep spinning until aligned

      heading_lock_yaw_ = current_yaw_;
      heading_locked_ = true;
      if (!down) {
        // For MOVE_FORWARD / FIND_SPACE: reset the encoder baseline here so
        // enc_dist measures from the heading-lock point.
        // For MOVE_DOWN (down=true): SKIP — MOVE_DOWN already called
        // resetEncoderBlock() and then set enc_block_target_ to the adaptive
        // value. Calling it again here overwrites that adaptive target back to
        // oneblock_dist_m_ (0.3m), making the adaptive logic a no-op.
        resetEncoderBlock();
      }
    }

    // Drive straight with NO angular command.
    // Skid-steer physics causes forward-slip if we try to apply differential
    // steering while moving fast. The original code drove open-loop and
    // re-aligned at the block boundaries, which is much more stable.
    moveRobot(speed_, 0.0);

    // ── Block completion gate — POSE-ANCHORED to the absolute lattice ──────
    // (docs/07 §6, docs/08 §4; root-caused 2026-06-04 from the u_shape run.)
    //
    // THE BUG it fixes: the per-block encoder gate (enc_dist_ >= 0.30) counts
    // only the forward drive AFTER each turn's encoder reset. But on the
    // 4-wheel skid-steer the body also creeps ~0.21 m during the 90°/180°
    // turns BEFORE that reset. So the robot physically advances ~0.51 m per
    // step (ultrasonic-confirmed: CHECK_CORNER south-clearance drops a steady
    // 0.51 m/cycle), while Fix B places the cell from the absolute pose →
    // ~1.7 cells per single intended step → the map STRETCHES (u_shape passage
    // mapped as ~12 cells where geometry says ~10, with 1↔2-cell jumps).
    //
    // THE FIX: gate on how far the ABSOLUTE POSE has advanced along the drive
    // heading SINCE THE LAST COMMIT, not on the per-block encoder. The turn
    // drift is then ABSORBED INTO the step (if the turn already carried the
    // body 0.21 m forward, only 0.09 m more is driven to reach the next
    // lattice line) instead of added on top. Each commit = exactly one
    // oneblock of NET lattice displacement → the map advances one clean cell
    // per step and the robot stops over-traveling. enc_dist_ is still
    // maintained (reverse / FIND_SPACE / wall-hit paths read it). Set
    // pose_anchored_blocks:=false to fall back to the old encoder gate.
    double drv_c = std::cos(target_yaw_), drv_s = std::sin(target_yaw_);
    auto poseProgress = [&]() -> double {
      if (!(pose_anchored_blocks_ && !down) || !last_commit_pose_valid_ ||
          !pose_origin_set_)
        return enc_dist_; // fallback: behave like the old encoder gate
      return (pose_x_ - last_commit_pose_x_) * drv_c +
             (pose_y_ - last_commit_pose_y_) * drv_s;
    };
    double fwd_stop =
        ((pose_anchored_blocks_ && !down) ? oneblock_dist_m_ : enc_block_target_) -
        forward_brake_margin_m_;
    if (fwd_stop < 0.0)
      fwd_stop = 0.0;
    // SAFETY: the pose gate uses a *signed* projection, which (unlike the old
    // always-positive encoder distance) could in principle never reach the
    // threshold if the heading/projection disagree with the drive direction —
    // letting the robot drive forever out of the room. Bound it: a block ALSO
    // commits once the raw wheel distance for this block exceeds
    // oneblock * pose_gate_enc_safety_ (default 1.5). In normal operation
    // enc_dist_ per pose-anchored block is small (drift is absorbed), so this
    // never triggers — it only catches a runaway.
    double enc_safety_stop = oneblock_dist_m_ * pose_gate_enc_safety_;
    auto blockDone = [&]() {
      return poseProgress() >= fwd_stop ||
             ((pose_anchored_blocks_ && !down) && enc_dist_ >= enc_safety_stop);
    };
    while (enc_valid_ && blockDone()) {
      log_event(
          "[POSEGATE] block complete: prog=" + std::to_string(poseProgress()) +
          " enc_dist=" + std::to_string(enc_dist_) +
          " stop_at=" + std::to_string(fwd_stop) +
          " enc_safety=" + std::to_string(enc_safety_stop) +
          " oneblock=" + std::to_string(oneblock_dist_m_));

      resetEncoderBlock(
          false); // preserve overshoot to maintain exact physical block grid
      fwd_stop =
          ((pose_anchored_blocks_ && !down) ? oneblock_dist_m_ : enc_block_target_) -
          forward_brake_margin_m_;
      if (fwd_stop < 0.0)
        fwd_stop = 0.0;
      // Re-align gate: a full IMU re-alignment used to fire on EVERY block,
      // adding turn creep. Now re-align only when the heading has actually
      // drifted past realign_yaw_threshold_rad_; below it keep driving
      // straight. (With the pose-anchored gate any residual drift is absorbed
      // into the next step anyway, so this is purely an efficiency win.)
      double yaw_err = std::fabs(normalizeAngle(current_yaw_ - target_yaw_));
      if (yaw_err > realign_yaw_threshold_rad_) {
        heading_locked_ = false; // drifted too far — re-align next block
        turn_complete_ = false;  // Reset IMU turn latch
        turn_stable_count_ = 0;
        log_event("[REALIGN] yaw_err=" + std::to_string(yaw_err) +
                  " rad > thr=" + std::to_string(realign_yaw_threshold_rad_) +
                  " -> re-align before next block");
      }
      blocks_moved_++;
      // Fix B: cell from absolute pose (both axes), not a blind ++.
      commitCellFromPose(down);
      // Expand the map BEFORE accessing it (prevents heap OOB in
      // markParallelWalls)
      ensureMapCapacityFor(curr_pos_[0], curr_pos_[1]);
      RCLCPP_INFO(this->get_logger(),
                  "Position committed: curr_pos=(%d,%d) direction=%s",
                  curr_pos_[0], curr_pos_[1],
                  (direction_ == DIR_RIGHT ? "RIGHT" : "LEFT"));
      std::ostringstream s;
      s << "Position committed: curr_pos=(" << curr_pos_[0] << ","
        << curr_pos_[1]
        << ") direction=" << (direction_ == DIR_RIGHT ? "RIGHT" : "LEFT");
      log_event(s.str());
      RCLCPP_INFO(this->get_logger(),
                  "Moved forward one block. Total blocks moved: %d",
                  blocks_moved_);
      std::ostringstream s2;
      s2 << "Moved forward one block. Total blocks moved: " << blocks_moved_;
      log_event(s2.str());
      if (!down && front_dist_ > min_safe_dist_front_) // newly_added
        markParallelWalls();
      if (re_entry) {
        recovery_blocks_++;
        std::ostringstream s3;
        s3 << "re_entry active -> recovery_blocks incremented to "
           << recovery_blocks_;
        log_event(s3.str());
      }
      if (re_entry_recovery) {
        recovery_blocks_--;
        std::ostringstream s4;
        s4 << "RE_ENTRY_RECOVERY: moved one block; remaining recovery_blocks="
           << recovery_blocks_;
        log_event(s4.str());
      }
    }
  }

  // Map functions
  void ensureMapCapacityFor(int x, int y) {
    while (x <= 1 || x >= mapsize_ - 2 || y <= 1 || y >= mapsize_ - 2) {
      expandMap();
    }
  }

  void expandMap() {
    int old = mapsize_;
    int n;
    int offset;
    if (smart_map_expand_) {
      // Smart expansion: grow by map_grow_factor_ (e.g. 1.25 = 25%), minimum +4
      // cells. Keep square to avoid touching every bound check in the codebase.
      n = std::max(old + 4, static_cast<int>(old * map_grow_factor_));
      offset = (n - old) / 2; // centre the old data in the new grid
    } else {
      // Original 2× scheme
      n = old * 2;
      offset = n / 4;
    }
    std::vector<std::vector<int>> newmap(n, std::vector<int>(n, GRID_UNKNOWN));
    for (int i = 0; i < old; ++i)
      for (int j = 0; j < old; ++j)
        newmap[i + offset][j + offset] = grid_map_[i][j];
    grid_map_.swap(newmap);
    mapsize_ = n;
    curr_pos_[0] += offset;
    curr_pos_[1] += offset;
    prev_pos_[0] += offset;
    prev_pos_[1] += offset;
    // Keep the Step-1 diagnostic origin aligned after the grid grows.
    pose_grid_origin_x_ += offset;
    pose_grid_origin_y_ += offset;
    // BUG FIX (2026-06-25): row_start_x_/y_ were NOT remapped here. If a row
    // begins before an expansion and ends after, the stale (old-scale)
    // row_start_x_ made the "Marked START wall" (MOVE_FORWARD wall-hit) land far
    // OUTSIDE the room — e.g. row started at X=5 (size 10), after 3 expansions the
    // far wall is at X~77 but start_x = row_start_x_-1 = 4 → stray wall at (4,40).
    // Remap them with the grid (guard the -1 "unset" sentinel).
    if (row_start_x_ >= 0)
      row_start_x_ += offset;
    if (row_start_y_ >= 0)
      row_start_y_ += offset;
    ref_offset_ = mapsize_ / 2;

    // Remap explore state if expansion occurs during post-sweep exploration
    for (auto &wp : explore_path_) {
      if (wp.size() >= 2) {
        wp[0] += offset;
        wp[1] += offset;
      }
    }
    if (!explore_visited_cells_.empty()) {
      std::set<std::pair<int, int>> shifted_visited;
      for (const auto &cell : explore_visited_cells_) {
        shifted_visited.insert({cell.first + offset, cell.second + offset});
      }
      explore_visited_cells_.swap(shifted_visited);
    }

    RCLCPP_INFO(this->get_logger(), "New curr_pos=(%d,%d)", curr_pos_[0],
                curr_pos_[1]);
    RCLCPP_INFO(this->get_logger(), "New prev_pos=(%d,%d)", prev_pos_[0],
                prev_pos_[1]);
    log_event("New curr_pos=(" + std::to_string(curr_pos_[0]) + "," +
              std::to_string(curr_pos_[1]) + ")");
    log_event("New prev_pos=(" + std::to_string(prev_pos_[0]) + "," +
              std::to_string(prev_pos_[1]) + ")");
    RCLCPP_WARN(this->get_logger(),
                "Map expanded to size=%d (smart=%d grow=%.2f)", mapsize_,
                (int)smart_map_expand_, map_grow_factor_);
    log_event("Map expanded to size=" + std::to_string(mapsize_));
  }

  void updateMapSegment(bool hit_wall = false) {
    int diffx = curr_pos_[0] - prev_pos_[0];
    int diffy = curr_pos_[1] - prev_pos_[1];

    // Fix 3: guard against zero-length segments (curr_pos == prev_pos)
    if (diffx == 0 && diffy == 0) {
      log_event("[updateMapSegment] WARN: zero-length segment at (" +
                std::to_string(curr_pos_[0]) + "," +
                std::to_string(curr_pos_[1]) + ") — skipped");
      return;
    }

    std::ostringstream s;
    std::string state_str = stateToString(state_);
    RCLCPP_INFO(this->get_logger(),
                "updateMapSegment: prev_pos=(%d,%d) curr_pos=(%d,%d) "
                "hit_wall=%d State=%s",
                prev_pos_[0], prev_pos_[1], curr_pos_[0], curr_pos_[1],
                hit_wall, state_str.c_str());
    s << "updateMapSegment: prev_pos=(" << prev_pos_[0] << "," << prev_pos_[1]
      << ") curr_pos=(" << curr_pos_[0] << "," << curr_pos_[1]
      << ") hit_wall=" << hit_wall << " State=" << state_str;
    log_event(s.str());

    ensureMapCapacityFor(curr_pos_[0], curr_pos_[1]);

    int blocks_added = 0;
    std::string axis = "NONE";

    if (diffx != 0) {
      axis = "X";
      blocks_added = std::abs(diffx);
      if (diffx > 0) {
        for (int i = prev_pos_[0]; i <= curr_pos_[0]; ++i)
          grid_map_[curr_pos_[1]][i] = GRID_FREE;
      } else {
        for (int i = prev_pos_[0]; i >= curr_pos_[0]; --i)
          grid_map_[curr_pos_[1]][i] = GRID_FREE;
      }
      if (hit_wall) {
        // Mark wall at the END of travel (in front of curr_pos)
        if (diffx > 0) {
          if (curr_pos_[0] + 1 < mapsize_) {
            grid_map_[curr_pos_[1]][curr_pos_[0] + 1] = GRID_WALL;
            logWallWrite(curr_pos_[0] + 1, curr_pos_[1], "X_end");
          }
        } else {
          if (curr_pos_[0] - 1 >= 0) {
            grid_map_[curr_pos_[1]][curr_pos_[0] - 1] = GRID_WALL;
            logWallWrite(curr_pos_[0] - 1, curr_pos_[1], "X_end");
          }
        }
      }
      // Fix 2a: Mark wall at the START of the row (behind prev_pos)
      // This catches walls that are never hit because the robot starts at them
      // e.g., on the first row, the wall behind the spawn point is never
      // traversed
      if (hit_wall and re_entry == false) {
        if (diffx > 0 && prev_pos_[0] - 1 >= 0) {
          if (grid_map_[curr_pos_[1]][prev_pos_[0] - 1] == GRID_UNKNOWN) {
            grid_map_[curr_pos_[1]][prev_pos_[0] - 1] = GRID_WALL;
            logWallWrite(prev_pos_[0] - 1, curr_pos_[1], "X_start");
          }
        } else if (diffx < 0 && prev_pos_[0] + 1 < mapsize_) {
          if (grid_map_[curr_pos_[1]][prev_pos_[0] + 1] == GRID_UNKNOWN) {
            grid_map_[curr_pos_[1]][prev_pos_[0] + 1] = GRID_WALL;
            logWallWrite(prev_pos_[0] + 1, curr_pos_[1], "X_start");
          }
        }
      }
    }

    if (diffy != 0) {
      axis = "Y";
      blocks_added = std::abs(diffy);
      if (diffy > 0) {
        for (int i = prev_pos_[1]; i <= curr_pos_[1]; ++i)
          grid_map_[i][curr_pos_[0]] = GRID_FREE;
      } else {
        for (int i = prev_pos_[1]; i >= curr_pos_[1]; --i)
          grid_map_[i][curr_pos_[0]] = GRID_FREE;
      }
      // Although we primarily scan X, if we hit a wall moving Y? (Less likely
      // in this specific logic but good to handle)
      if (hit_wall) {
        if (diffy > 0) {
          if (curr_pos_[1] + 1 < mapsize_) {
            grid_map_[curr_pos_[1] + 1][curr_pos_[0]] = GRID_WALL;
            logWallWrite(curr_pos_[0], curr_pos_[1] + 1, "Y_end");
          }
        } else {
          if (curr_pos_[1] - 1 >= 0) {
            grid_map_[curr_pos_[1] - 1][curr_pos_[0]] = GRID_WALL;
            logWallWrite(curr_pos_[0], curr_pos_[1] - 1, "Y_end");
          }
        }
      }
    }

    if (blocks_added > 0 || hit_wall) {
      std::ostringstream log_msg;
      log_msg << "MAP UPDATE: Added " << blocks_added << " blocks along "
              << axis << " axis. State: " << state_str;
      log_event(log_msg.str());
      printMapToConsole();
    }
  }

  // Diagnostic: log every silent GRID_WALL write (end/start walls in
  // updateMapSegment) with cell, source tag, state and CURRENT mapsize so a
  // stray far wall can be traced to the exact write + expansion scale it was made
  // at. Pairs with the [PRUNE] log in saveMapToFile (which reports the FINAL coord
  // of each isolated speck removed). Added 2026-06-25 to disambiguate the stray.
  void logWallWrite(int x, int y, const char *tag) {
    log_event("[WALLWRITE] " + std::string(tag) + " at (" + std::to_string(x) +
              "," + std::to_string(y) + ") state=" + stateToString(state_) +
              " mapsize=" + std::to_string(mapsize_) + " re_entry=" +
              std::to_string((int)re_entry));
  }

  void markCustomCoordinate(int x, int y, int type) {
    grid_map_[y][x] = type;
    std::ostringstream s;
    s << "markCustomCoordinate at y=" << y << " x=" << x << " type=" << type;
    log_event(s.str());
  }

  /**
   * Mark walls adjacent and parallel to the car's travel path.
   * During lateral movement (FIND_SPACE, re_entry, RE_ENTRY_RECOVERY),
   * the car travels along a row with walls above (y-1) and/or below (y+1).
   * Uses side sensor readings to determine if wall is present.
   *
   * Physical sensor-to-cell mapping (absolute, independent of sweep direction):
   *   step_is_cw_=true,  DIR_RIGHT → right sensor=y+1, left sensor=y-1
   *   step_is_cw_=true,  DIR_LEFT  → left sensor=y+1,  right sensor=y-1
   *   step_is_cw_=false, DIR_RIGHT → left sensor=y+1,  right sensor=y-1
   *   step_is_cw_=false, DIR_LEFT  → right sensor=y+1, left sensor=y-1
   */
  void markParallelWalls() {
    int x = curr_pos_[0];
    int y = curr_pos_[1];

    // Safety: never access grid outside current bounds
    if (x < 0 || x >= mapsize_ || y < 0 || y >= mapsize_) {
      RCLCPP_WARN(
          this->get_logger(),
          "[markParallelWalls] curr_pos (%d,%d) out of map bounds %d — skipped",
          x, y, mapsize_);
      return;
    }

    // The grid +y axis ALWAYS corresponds to the physical direction
    // (initial_yaw_ + M_PI_2), which is the LEFT side of the robot when it is
    // facing initial_yaw_ (DIR_RIGHT). The grid -y axis ALWAYS corresponds to
    // (initial_yaw_ - M_PI_2), which is the RIGHT side. This physical-to-grid
    // mapping is invariant and does NOT depend on the sweep direction
    // (step_is_cw_).
    double dist_yplus1, dist_yminus1; // physical sensor distances for y+1, y-1
    if (direction_ == DIR_RIGHT) {
      // Facing initial_yaw_. +y is left, -y is right.
      dist_yplus1 = left_dist_;
      dist_yminus1 = right_dist_;
    } else {
      // direction_ == DIR_LEFT. Facing initial_yaw_ + M_PI.
      // +y is right, -y is left.
      dist_yplus1 = right_dist_;
      dist_yminus1 = left_dist_;
    }

    // Only mark the immediately adjacent cell as WALL when the sensor reads
    // clearly within parallel_threshold (< ~0.40m). Farther readings are left
    // UNKNOWN; EXPLORE_UNKNOWN will resolve them physically.
    double parallel_threshold = iterable_dist_ + parallel_extra_margin_;

    // Log with sweep-direction labels retained for backward log compatibility,
    // but now computed from the correct physical mapping.
    double dist_in_sweep_dir =
        (sweep_vertical_dir_ > 0) ? dist_yplus1 : dist_yminus1;
    double dist_in_opp_dir =
        (sweep_vertical_dir_ > 0) ? dist_yminus1 : dist_yplus1;
    {
      std::ostringstream s;
      s << "Distance sweep_dir " << dist_in_sweep_dir << " opposite_dir "
        << dist_in_opp_dir << " X " << x << " Y " << y << " threshold "
        << parallel_threshold;
      log_event(s.str());
    }

    // Mark y+1
    if (y + 1 < mapsize_) {
      if (dist_yplus1 < parallel_threshold) {
        if (grid_map_[y + 1][x] == GRID_UNKNOWN) {
          grid_map_[y + 1][x] = GRID_WALL;
          std::ostringstream s;
          s << "markParallelWalls WALL at " << x << "," << (y + 1)
            << " direction " << direction_
            << ((y + 1 == y + sweep_vertical_dir_) ? " sweep_dir"
                                                   : " opposite_dir");
          log_event(s.str());
        }
      } else {
        std::ostringstream s;
        s << "markParallelWalls suppressed (no FREE mark) at " << x << ","
          << (y + 1) << " (dist_yplus1=" << dist_yplus1 << ")";
        log_event(s.str());
      }
    }

    // Mark y-1
    if (y - 1 >= 0) {
      if (dist_yminus1 < parallel_threshold) {
        if (grid_map_[y - 1][x] == GRID_UNKNOWN) {
          grid_map_[y - 1][x] = GRID_WALL;
          std::ostringstream s;
          s << "markParallelWalls WALL at " << x << "," << (y - 1)
            << " direction " << direction_
            << ((y - 1 == y + sweep_vertical_dir_) ? " sweep_dir"
                                                   : " opposite_dir");
          log_event(s.str());
        }
      } else {
        std::ostringstream s;
        s << "markParallelWalls suppressed (no FREE mark) at " << x << ","
          << (y - 1) << " (dist_yminus1=" << dist_yminus1 << ")";
        log_event(s.str());
      }
    }
  }

  // Used during zero-block re-entries in MOVE_FORWARD to map the front wall
  // and back wall (since updateMapSegment ignores 0-length segments).
  void markZeroBlockWalls() {
    int x = curr_pos_[0];
    int y = curr_pos_[1];
    if (x < 0 || x >= mapsize_ || y < 0 || y >= mapsize_)
      return;

    // Which cell is directly in front and behind the robot according to current
    // direction_?
    int front_x = x;
    int front_y = y;
    int back_x = x;
    int back_y = y;

    if (direction_ == DIR_RIGHT) {
      front_x += 1;
      back_x -= 1;
    } else if (direction_ == DIR_LEFT) {
      front_x -= 1;
      back_x += 1;
    } else if (direction_ == DIR_DOWN) {
      front_y += 1;
      back_y -= 1;
    } else if (direction_ == DIR_TOP) {
      front_y -= 1;
      back_y += 1;
    }

    // Front wall (using sensor logic safely)
    if (front_x >= 0 && front_x < mapsize_ && front_y >= 0 &&
        front_y < mapsize_) {
      if (front_dist_ <= min_safe_dist_ + 0.10 ||
          front_left_dist_ <= 2 * min_safe_dist_ ||
          front_right_dist_ <= 2 * min_safe_dist_) {
        if (grid_map_[front_y][front_x] == GRID_UNKNOWN ||
            grid_map_[front_y][front_x] == GRID_FREE) {
          grid_map_[front_y][front_x] = GRID_WALL;
          log_event("markZeroBlockWalls: FRONT WALL marked at " +
                    std::to_string(front_x) + "," + std::to_string(front_y) +
                    " (dist=" + std::to_string(front_dist_) + ")");
        }
      }
    }

    // Back wall
    // If we've moved 0 blocks and hit a front wall, it means we are (normally)
    // trapped between the wall behind us and the front wall.
    // FIX: During a re-entry the robot entered from the opposite end — the cell
    // directly behind it is interior traversable space (the gap it came
    // through), NOT a wall. Marking it as WALL was creating a phantom inner
    // wall at the start of every re-entry row in curved rooms.
    if (!re_entry) {
      if (back_x >= 0 && back_x < mapsize_ && back_y >= 0 &&
          back_y < mapsize_) {
        if (grid_map_[back_y][back_x] == GRID_UNKNOWN) {
          grid_map_[back_y][back_x] = GRID_WALL;
          log_event("markZeroBlockWalls: BACK WALL marked at " +
                    std::to_string(back_x) + "," + std::to_string(back_y));
        }
      }
    } else {
      log_event("markZeroBlockWalls: BACK WALL skip (re_entry=true) at " +
                std::to_string(back_x) + "," + std::to_string(back_y));
    }
  }

  void printMapToConsole() {
    std::ostringstream ss;
    ss << "\n=== MAP [" << curr_pos_[0] << "," << curr_pos_[1] << "] ===\n";
    // Print rows in sweep direction so the map reads top=start, bottom=far end
    // regardless of which physical direction the car sweeps.
    int y_start = (sweep_vertical_dir_ >= 0) ? 0 : mapsize_ - 1;
    int y_end = (sweep_vertical_dir_ >= 0) ? mapsize_ : -1;
    for (int y = y_start; y != y_end; y += sweep_vertical_dir_) {
      for (int x = 0; x < mapsize_; ++x) {
        if (y == curr_pos_[1] && x == curr_pos_[0])
          ss << "R ";
        else {
          int v = grid_map_[y][x];
          if (v == GRID_UNKNOWN)
            ss << "? ";
          else if (v == GRID_FREE)
            ss << ". ";
          else if (v == GRID_WALL)
            ss << "# ";
        }
      }
      ss << "\n";
    }
    log_event(ss.str());
  }

  // ---------------------------
  // Mapper JSON Status Output (for web dashboard)
  // ---------------------------
  void writeMapperStatusJson() {
    std::ofstream f("mapper_status.json");
    if (!f.is_open())
      return;

    // Timestamp (seconds since epoch) for connection-liveness check
    auto now_sec = std::chrono::duration_cast<std::chrono::seconds>(
                       std::chrono::system_clock::now().time_since_epoch())
                       .count();

    // Count free and wall cells
    int free_cells = 0, wall_cells = 0, unknown_cells = 0;
    for (int y = 0; y < mapsize_; ++y)
      for (int x = 0; x < mapsize_; ++x) {
        if (grid_map_[y][x] == GRID_FREE)
          free_cells++;
        else if (grid_map_[y][x] == GRID_WALL)
          wall_cells++;
        else
          unknown_cells++;
      }

    static const char *dir_names[] = {"TOP", "RIGHT", "DOWN", "LEFT"};
    const char *dir_str = (direction_ >= 0 && direction_ <= 3)
                              ? dir_names[direction_]
                              : "UNKNOWN";

    f << "{\n";
    f << "  \"timestamp\": " << now_sec << ",\n";
    f << "  \"state\": \"" << stateToString(state_) << "\",\n";
    f << "  \"active\": " << (active_ ? "true" : "false") << ",\n";
    f << "  \"direction\": \"" << dir_str << "\",\n";
    f << "  \"blocks_moved\": " << blocks_moved_ << ",\n";
    f << "  \"backtracked_blocks\": " << backtracked_blocks_ << ",\n";
    f << "  \"curr_x\": " << curr_pos_[0] << ",\n";
    f << "  \"curr_y\": " << curr_pos_[1] << ",\n";
    f << "  \"ref_offset\": " << ref_offset_ << ",\n";
    f << "  \"map_size\": " << mapsize_ << ",\n";
    f << "  \"free_cells\": " << free_cells << ",\n";
    f << "  \"wall_cells\": " << wall_cells << ",\n";
    f << "  \"unknown_cells\": " << unknown_cells << ",\n";
    f << "  \"front_dist\": " << std::fixed << std::setprecision(3)
      << front_dist_ << ",\n";
    f << "  \"left_dist\": " << std::fixed << std::setprecision(3) << left_dist_
      << ",\n";
    f << "  \"right_dist\": " << std::fixed << std::setprecision(3)
      << right_dist_ << ",\n";
    f << "  \"yaw\": " << std::fixed << std::setprecision(3) << current_yaw_
      << ",\n";
    f << "  \"mapper_initial_yaw\": " << std::fixed << std::setprecision(3)
      << initial_yaw_ << ",\n";
    f << "  \"step_down_yaw\": " << std::fixed << std::setprecision(3)
      << step_down_yaw_ << ",\n";
    f << "  \"sweep_vertical_dir\": " << sweep_vertical_dir_ << ",\n";
    f << "  \"map\": [\n";
    // Emit rows in sweep direction so dashboard top = robot start, bottom = far
    // end.
    int y_start = (sweep_vertical_dir_ >= 0) ? 0 : mapsize_ - 1;
    int y_end = (sweep_vertical_dir_ >= 0) ? mapsize_ : -1;
    bool first_row = true;
    for (int y = y_start; y != y_end; y += sweep_vertical_dir_) {
      if (!first_row)
        f << ",\n";
      first_row = false;
      f << "    [";
      for (int x = 0; x < mapsize_; ++x) {
        f << grid_map_[y][x];
        if (x < mapsize_ - 1)
          f << ",";
      }
      f << "]";
    }
    f << "\n  ]\n}\n";
    f.close();
  }

  /**
   * Post-mapping wall closure pass.
   * Any GRID_UNKNOWN cell that is a 4-connected neighbour of a GRID_FREE cell
   * is promoted to GRID_WALL.  This seals open perimeter gaps that arise when
   * the robot only partially traversed a row (e.g. during FIND_SPACE), leaving
   * some boundary cells as UNKNOWN instead of WALL.
   *
   * The pass is intentionally conservative: it only touches UNKNOWN cells, so
   * previously confirmed FREE or WALL cells are never overwritten.
   */
  void closeOpenWalls() {
    int sealed = 0;
    const int dx[] = {1, -1, 0, 0};
    const int dy[] = {0, 0, 1, -1};
    // Iterate until stable (handles multi-cell-thick unknown borders)
    bool changed = true;
    while (changed) {
      changed = false;
      for (int y = 0; y < mapsize_; ++y) {
        for (int x = 0; x < mapsize_; ++x) {
          if (grid_map_[y][x] != GRID_UNKNOWN)
            continue;
          // Check 4 neighbours for any FREE cell
          for (int d = 0; d < 4; ++d) {
            int nx = x + dx[d];
            int ny = y + dy[d];
            if (nx < 0 || nx >= mapsize_ || ny < 0 || ny >= mapsize_)
              continue;
            if (grid_map_[ny][nx] == GRID_FREE) {
              grid_map_[y][x] = GRID_WALL;
              sealed++;
              changed = true;
              break;
            }
          }
        }
      }
    }
    log_event("closeOpenWalls: sealed " + std::to_string(sealed) +
              " open-boundary cells");
    RCLCPP_INFO(
        this->get_logger(),
        "closeOpenWalls: sealed %d unknown cells adjacent to free space",
        sealed);
  }

  void saveMapToFile() {
    std::ofstream f("map_output.txt");
    if (!f.is_open()) {
      RCLCPP_WARN(this->get_logger(),
                  "Unable to open map_output.txt for writing");
      log_event("Unable to open map_output.txt for writing");
      return;
    }
    // ── Prune isolated stray WALL specks ────────────────────────────────────
    // A real boundary wall always borders explored space, so it has at least one
    // non-UNKNOWN among its 8 neighbours. A wall cell whose ENTIRE 8-neighbourhood
    // is UNKNOWN is a spurious speck — e.g. a first-sweep corner mark made while
    // the map was still tiny, then carried far outside the room by the expansion
    // remap (verified 2026-06-25: a lone wall ~one expand-offset left of the room
    // that inflated the saved bounding box). Conservative: only fully-isolated
    // cells are removed, so no connected wall can ever be touched.
    {
      int pruned = 0;
      for (int y = 0; y < mapsize_; ++y)
        for (int x = 0; x < mapsize_; ++x) {
          if (grid_map_[y][x] != GRID_WALL)
            continue;
          bool has_explored_neighbor = false;
          for (int dy = -1; dy <= 1 && !has_explored_neighbor; ++dy)
            for (int dx = -1; dx <= 1; ++dx) {
              if (dx == 0 && dy == 0)
                continue;
              int ny = y + dy, nx = x + dx;
              if (ny < 0 || ny >= mapsize_ || nx < 0 || nx >= mapsize_)
                continue;
              if (grid_map_[ny][nx] != GRID_UNKNOWN) {
                has_explored_neighbor = true;
                break;
              }
            }
          if (!has_explored_neighbor) {
            grid_map_[y][x] = GRID_UNKNOWN;
            ++pruned;
            log_event("[PRUNE] isolated stray wall at (" + std::to_string(x) +
                      "," + std::to_string(y) + ")");
          }
        }
      if (pruned > 0)
        log_event("saveMapToFile: pruned " + std::to_string(pruned) +
                  " isolated stray wall cell(s)");
    }
    // Compute bounding box of non-UNKNOWN (explored) cells
    int min_y = mapsize_, max_y = -1, min_x = mapsize_, max_x = -1;
    for (int y = 0; y < mapsize_; ++y)
      for (int x = 0; x < mapsize_; ++x)
        if (grid_map_[y][x] != GRID_UNKNOWN) {
          if (y < min_y)
            min_y = y;
          if (y > max_y)
            max_y = y;
          if (x < min_x)
            min_x = x;
          if (x > max_x)
            max_x = x;
        }
    if (min_y > max_y) {
      f << "(empty map)\n";
    } else {
      // 1-cell border of context around explored area
      min_y = std::max(0, min_y - 1);
      max_y = std::min(mapsize_ - 1, max_y + 1);
      min_x = std::max(0, min_x - 1);
      max_x = std::min(mapsize_ - 1, max_x + 1);
      int y_start = (sweep_vertical_dir_ >= 0) ? min_y : max_y;
      int y_end_v = (sweep_vertical_dir_ >= 0) ? max_y + 1 : min_y - 1;
      for (int y = y_start; y != y_end_v; y += sweep_vertical_dir_) {
        for (int x = min_x; x <= max_x; ++x) {
          int v = grid_map_[y][x];
          if (v == GRID_FREE)
            f << ". ";
          else if (v == GRID_WALL)
            f << "# ";
          else
            f << "? ";
        }
        f << "\n";
      }
    }
    f.close();
    RCLCPP_INFO(this->get_logger(), "Saved map_output.txt");
    log_event("Saved map_output.txt");
  }

  // ---------------------------
  // FSM
  // ---------------------------
  std::string stateToString(MapperState s) {
    switch (s) {
    case MapperState::IDLE:
      return "IDLE";
    case MapperState::CORNER_ALIGN:
      return "CORNER_ALIGN";
    case MapperState::MOVE_FORWARD:
      return "MOVE_FORWARD";
    case MapperState::CHECK_CORNER:
      return "CHECK_CORNER";
    case MapperState::FIND_SPACE:
      return "FIND_SPACE";
    case MapperState::RE_ENTRY_RECOVERY:
      return "RE_ENTRY_RECOVERY";
    case MapperState::MOVE_DOWN:
      return "MOVE_DOWN";
    case MapperState::NEXT_ROW:
      return "NEXT_ROW";
    case MapperState::EXPLORE_UNKNOWN:
      return "EXPLORE_UNKNOWN";
    case MapperState::STOPPED:
      return "STOPPED";
    default:
      return "UNKNOWN";
    }
  }

  // ═══════════════════════════════════════════════════════════════════════════
  // Boot corner-align + run-time wall-snap (real-world pose, doc 08 §3)
  // ═══════════════════════════════════════════════════════════════════════════
  // These mirror ultra_nav. Two mapper-specific differences (by design):
  //  1. CORNER: nav LOOKS UP the start corner's walls from the loaded map; the
  //     mapper has no map yet, so it DETECTS the corner by ranging each cardinal
  //     and treating a near reading as a wall. The compensation for "fit into
  //     the corner" is the SAME analytic trick used in nav — measure the two
  //     perpendicular walls and DEFINE the metric origin from them. We never
  //     physically drive into the corner (no rear sensor + ~0.18 m turn skid
  //     make physical seating unreliable; the analytic origin is immune to both
  //     placement error and skid, exactly as in nav). The robot just needs to
  //     start roughly inside its start cell.
  //  2. WALL-SNAP: only snap to a cell ALREADY committed as GRID_WALL — never
  //     the in-progress frontier (GRID_UNKNOWN), which would chase a guess.

  // The 4 grid cardinals in the mapper's lattice frame (grid +X = initial_yaw_
  // forward, grid +Y = 90° left). idx: 0=+X 1=+Y 2=-X 3=-Y.
  static constexpr int MCARD_DX[4] = {1, 0, -1, 0};
  static constexpr int MCARD_DY[4] = {0, 1, 0, -1};
  double mcardYaw(int c) const {
    static const double off[4] = {0.0, M_PI_2, M_PI, -M_PI_2};
    return initial_yaw_ + off[c];
  }

  bool mapInBounds(int x, int y) const {
    return x >= 0 && y >= 0 && x < mapsize_ && y < mapsize_;
  }

  // Boot calibration phase machine. Probe each cardinal (turn to face, settle,
  // average the front range); any reading below corner_detect_m is a corner
  // wall. Then define the origin analytically and return to the start heading.
  void runMapperCornerAlign() {
    switch (mapper_corner_align_phase_) {
    case 0: { // setup
      mapper_corner_return_yaw_ = initial_yaw_;
      mapper_corner_meas_.clear();
      mapper_corner_card_idx_ = 0;
      turn_complete_ = false;
      turn_stable_count_ = 0;
      mapper_corner_align_phase_ = 1;
      break;
    }
    case 1: { // face the current cardinal (or, when all probed, turn back)
      if (mapper_corner_card_idx_ >= 4) {
        turn_complete_ = false;
        turn_stable_count_ = 0;
        mapper_corner_align_phase_ = 3;
        break;
      }
      double yaw_face = normalizeTarget(mcardYaw(mapper_corner_card_idx_));
      if (performImuTurn(yaw_face)) {
        mapper_corner_settle_count_ = 0;
        mapper_corner_front_sum_ = 0.0;
        mapper_corner_align_phase_ = 2;
      }
      break;
    }
    case 2: { // settle + average the front reading, record if it's a wall
      moveRobot(0.0, 0.0);
      mapper_corner_front_sum_ += front_dist_;
      mapper_corner_settle_count_++;
      if (mapper_corner_settle_count_ >= mapper_corner_align_settle_ticks_) {
        double fd = mapper_corner_front_sum_ / mapper_corner_settle_count_;
        int c = mapper_corner_card_idx_;
        bool is_wall = (fd < mapper_corner_detect_m_);
        if (is_wall)
          mapper_corner_meas_.push_back({c, fd, pose_x_, pose_y_});
        log_event("[CORNER_ALIGN] probe card=" + std::to_string(c) +
                  " front=" + std::to_string(fd) +
                  (is_wall ? " -> WALL" : " -> open"));
        mapper_corner_card_idx_++;
        turn_complete_ = false;
        turn_stable_count_ = 0;
        mapper_corner_align_phase_ = 1;
      }
      break;
    }
    case 3: { // turn back to the start (forward) heading
      if (performImuTurn(normalizeTarget(mapper_corner_return_yaw_)))
        mapper_corner_align_phase_ = 4;
      break;
    }
    case 4: { // compute the wall-referenced origin and finish
      computeMapperCornerOrigin();
      // Anchor the FIRST block's gate to the wall-referenced lattice. Without
      // this, last_commit_pose_ is still the spawn pose (set in startMapping,
      // before corner-align), so the first MOVE_FORWARD would gate a full block
      // off the spawn point and the cell index would have to jump to reconcile
      // the placement offset. By re-pointing it at the origin cell's ideal
      // centre, the first forward block instead drives only the RESIDUAL
      // (placement + measurement-turn skid) to land on the lattice line —
      // exactly like every subsequent commit.
      if (pose_anchored_blocks_ && pose_origin_set_) {
        cellToIdealPose(pose_grid_origin_x_, pose_grid_origin_y_,
                        last_commit_pose_x_, last_commit_pose_y_);
        last_commit_pose_valid_ = true;
      }
      mapper_corner_align_done_ = true;
      moveRobot(0.0, 0.0);
      target_yaw_ = normalizeTarget(initial_yaw_);
      turn_complete_ = false;
      turn_stable_count_ = 0;
      state_ = MapperState::IDLE;
      log_event("[CORNER_ALIGN] complete -> IDLE, origin wall-referenced");
      break;
    }
    }
  }

  // Set pose_start_ (the metric origin = ideal pose of pose_grid_origin) to the
  // start cell's TRUE centre derived from the corner walls. For a wall in grid
  // cardinal c, measured front fd at believed pose (px,py): the cell centre's
  // projection on the cardinal unit vector u_c is (px,py)·u_c + (mount+fd-conv).
  // Two perpendicular walls form an orthonormal basis ⇒ full 2-D centre; one
  // wall fixes its axis (perpendicular axis falls back to the current pose).
  // No measurement ⇒ keep the spawn-pose origin (legacy). Identical math to
  // ultra_nav::computeAnalyticAnchor, written into pose_start_ instead.
  void computeMapperCornerOrigin() {
    auto uOf = [&](int c) {
      double y = mcardYaw(c);
      return std::pair<double, double>(std::cos(y), std::sin(y));
    };
    const double mount = mapper_corner_align_front_mount_m_;
    const double conv = mapper_corner_align_wall_conv_m_;

    if (mapper_corner_meas_.empty()) {
      log_event("[CORNER_ALIGN] no corner walls detected — keeping spawn-pose "
                "origin");
      return;
    }
    MapperCornerMeas a = mapper_corner_meas_[0];
    auto ua = uOf(a.card);
    double sa = (a.px * ua.first + a.py * ua.second) + (mount + a.fd - conv);
    int bi = -1;
    for (int i = 1; i < static_cast<int>(mapper_corner_meas_.size()); i++) {
      auto ub = uOf(mapper_corner_meas_[i].card);
      if (std::fabs(ua.first * ub.first + ua.second * ub.second) < 0.2) {
        bi = i; // ~perpendicular
        break;
      }
    }
    double cx, cy;
    if (bi >= 0) {
      MapperCornerMeas b = mapper_corner_meas_[bi];
      auto ub = uOf(b.card);
      double sb = (b.px * ub.first + b.py * ub.second) + (mount + b.fd - conv);
      cx = sa * ua.first + sb * ub.first;
      cy = sa * ua.second + sb * ub.second;
    } else {
      double upx = -ua.second, upy = ua.first; // perpendicular axis
      double sp = pose_x_ * upx + pose_y_ * upy;
      cx = sa * ua.first + sp * upx;
      cy = sa * ua.second + sp * upy;
    }
    pose_start_x_ = cx;
    pose_start_y_ = cy;
    // The grid origin cell stays where mapping started; its ideal pose is now
    // the wall-derived centre, so the whole lattice is pinned to the real room.
    log_event("[CORNER_ALIGN] origin set: cell=(" +
              std::to_string(pose_grid_origin_x_) + "," +
              std::to_string(pose_grid_origin_y_) + ") pose_start=(" +
              std::to_string(pose_start_x_) + "," +
              std::to_string(pose_start_y_) + ") from " +
              std::to_string(mapper_corner_meas_.size()) +
              " wall measurement(s)");
  }

  // Near wall-face distance (m) from cell (fx,fy) along grid cardinal c, by
  // scanning grid_map_. KNOWN walls only: returns false if a GRID_UNKNOWN (the
  // frontier) or out-of-bounds cell is hit before a committed GRID_WALL.
  bool predictMapperWallFace(int fx, int fy, int c, int max_cells,
                             double &pred_dist, int &wx, int &wy) {
    int cx = fx, cy = fy;
    for (int k = 1; k <= max_cells; k++) {
      cx += MCARD_DX[c];
      cy += MCARD_DY[c];
      if (!mapInBounds(cx, cy))
        return false; // off the (still-growing) map ⇒ no confirmed wall
      int v = grid_map_[cy][cx];
      if (v == GRID_WALL) {
        wx = cx;
        wy = cy;
        pred_dist = (k - 1) * oneblock_dist_m_ + mapper_corner_align_wall_conv_m_;
        return true;
      }
      if (v != GRID_FREE)
        return false; // GRID_UNKNOWN frontier ⇒ uncertain, don't snap
    }
    return false;
  }

  // Run at a block commit (curr_pos_ just updated, heading axis-aligned). Trims
  // dead-reckoning drift by nudging pose_start_ so the lattice re-references a
  // KNOWN wall. Cross-track from the nearer side wall; along-track from the
  // front wall (opt-in). No-op in sim unless drift is injected.
  void tryMapperWallSnap() {
    if (!mapper_wall_snap_enable_ || !pose_origin_set_)
      return;
    // Which grid cardinal did we just drive?
    int d_drive = -1;
    for (int c = 0; c < 4; c++) {
      if (std::fabs(normalizeAngle(mcardYaw(c) - target_yaw_)) < 0.2) {
        d_drive = c;
        break;
      }
    }
    if (d_drive < 0)
      return; // diagonal/odd heading — skip

    int max_cells =
        static_cast<int>(mapper_wall_snap_max_m_ / oneblock_dist_m_) + 1;
    auto uOf = [&](int c) {
      double y = mcardYaw(c);
      return std::pair<double, double>(std::cos(y), std::sin(y));
    };
    double ix, iy;
    cellToIdealPose(curr_pos_[0], curr_pos_[1], ix, iy);
    mapper_last_perp_wall_seen_ = false; // armed by an accepted cross-track snap
    mapper_slip_cross_fired_ = false;

    // cross_sign: +1 if `c` is robot-LEFT side wall, -1 if robot-RIGHT, 0 if
    // along-track (front). Non-zero feeds the slip estimator + monitored-lock.
    auto attempt = [&](int c, double r, double mount, int cross_sign) {
      if (r < mapper_wall_snap_min_m_ || r > mapper_wall_snap_max_m_)
        return;
      double pred;
      int wx, wy;
      if (!predictMapperWallFace(curr_pos_[0], curr_pos_[1], c, max_cells, pred,
                                 wx, wy))
        return;
      auto u = uOf(c);
      double measured = (pose_x_ * u.first + pose_y_ * u.second) + mount + r;
      double predicted = (ix * u.first + iy * u.second) + pred;
      double e = measured - predicted;
      if (std::fabs(e) > mapper_wall_snap_gate_m_) {
        log_event("[WALLSNAP] reject card=" + std::to_string(c) +
                  " r=" + std::to_string(r) + " e=" + std::to_string(e) +
                  " > gate " + std::to_string(mapper_wall_snap_gate_m_));
        return;
      }
      double corr = mapper_wall_snap_k_ * e;
      double mx = mapper_wall_snap_max_corr_cells_ * oneblock_dist_m_;
      if (corr > mx)
        corr = mx;
      else if (corr < -mx)
        corr = -mx;
      pose_start_x_ += corr * u.first;
      pose_start_y_ += corr * u.second;
      log_event("[WALLSNAP] card=" + std::to_string(c) + " wall=(" +
                std::to_string(wx) + "," + std::to_string(wy) +
                ") r=" + std::to_string(r) + " pred=" + std::to_string(pred) +
                " e=" + std::to_string(e) + " corr=" + std::to_string(corr) +
                " -> pose_start=(" + std::to_string(pose_start_x_) + "," +
                std::to_string(pose_start_y_) + ")");
      if (cross_sign != 0) {
        // Record the perpendicular believed-vs-wall error for the monitored
        // lock decision (an ACCEPTED, |e|<=gate side wall = a reliable ruler).
        mapper_last_perp_wall_seen_ = true;
        mapper_last_perp_e_ = e;
        mapper_slip_cross_fired_ = true;
        // Systematic-slip estimator (per-block, body-left): the correction we
        // just applied IS the per-block drift; EWMA it, skipping the first block
        // after a turn (turn-skid transient). Mirrors nav.
        double rate = (cross_sign * corr) / oneblock_dist_m_;
        if (mapper_blocks_since_turn_ < mapper_slip_skip_after_turn_) {
          log_event("[SLIP] skip post-turn bst=" +
                    std::to_string(mapper_blocks_since_turn_));
        } else if (std::fabs(rate) <= mapper_slip_max_per_m_) {
          if (mapper_slip_samples_ == 0)
            mapper_slip_bodyleft_per_m_ = rate;
          else
            mapper_slip_bodyleft_per_m_ =
                (1.0 - mapper_slip_ewma_alpha_) * mapper_slip_bodyleft_per_m_ +
                mapper_slip_ewma_alpha_ * rate;
          mapper_slip_samples_++;
          log_event("[SLIP] corr_bl=" + std::to_string(cross_sign * corr) +
                    " rate=" + std::to_string(rate) + " est=" +
                    std::to_string(mapper_slip_bodyleft_per_m_) +
                    " n=" + std::to_string(mapper_slip_samples_));
        } else {
          log_event("[SLIP] reject rate=" + std::to_string(rate));
        }
      }
    };

    // Cross-track: the nearer valid side wall. Left = +90° = (d_drive+1)%4,
    // right = -90° = (d_drive+3)%4.
    int c_left = (d_drive + 1) % 4;
    int c_right = (d_drive + 3) % 4;
    bool lok = left_dist_ >= mapper_wall_snap_min_m_ &&
               left_dist_ <= mapper_wall_snap_max_m_;
    bool rok = right_dist_ >= mapper_wall_snap_min_m_ &&
               right_dist_ <= mapper_wall_snap_max_m_;
    if (lok && (!rok || left_dist_ <= right_dist_))
      attempt(c_left, left_dist_, mapper_wall_snap_side_mount_m_, +1);
    else if (rok)
      attempt(c_right, right_dist_, mapper_wall_snap_side_mount_m_, -1);

    // Along-track: front wall (opt-in — the axis we drive on).
    if (mapper_wall_snap_front_)
      attempt(d_drive, front_dist_, mapper_corner_align_front_mount_m_, 0);

    // Open-space feed-forward: no cross-track snap this commit -> replay the
    // learned systematic slip so dead-reckoning can't run free between walls.
    if (!mapper_slip_cross_fired_)
      applyMapperSlipFeedforward(d_drive);
  }

  // Replay the learned body-left slip as a pose_start_ nudge on a commit where
  // no side wall was available. "wall-snap from memory." No-op until converged.
  void applyMapperSlipFeedforward(int d_drive) {
    if (!mapper_slip_ff_enable_ || mapper_slip_samples_ < mapper_slip_min_samples_)
      return;
    int c_left = (d_drive + 1) % 4; // robot-left cardinal
    double yl = mcardYaw(c_left);
    double ulx = std::cos(yl), uly = std::sin(yl);
    double corr = mapper_slip_ff_k_ * mapper_slip_bodyleft_per_m_ * oneblock_dist_m_;
    double mx = mapper_wall_snap_max_corr_cells_ * oneblock_dist_m_;
    if (corr > mx)
      corr = mx;
    else if (corr < -mx)
      corr = -mx;
    if (std::fabs(corr) < 1e-6)
      return;
    pose_start_x_ += corr * ulx;
    pose_start_y_ += corr * uly;
    log_event("[SLIP_FF] est=" + std::to_string(mapper_slip_bodyleft_per_m_) +
              " corr=" + std::to_string(corr) + " -> pose_start=(" +
              std::to_string(pose_start_x_) + "," +
              std::to_string(pose_start_y_) + ")");
  }

  void stateMachineStep() {
    if (state_ != prev_state_) {
      std::ostringstream s;
      s << "FSM TRANSITION: " << stateToString(prev_state_) << " -> "
        << stateToString(state_);
      log_event(s.str());
      RCLCPP_INFO(this->get_logger(), "FSM TRANSITION: %s -> %s",
                  stateToString(prev_state_).c_str(),
                  stateToString(state_).c_str());
      prev_state_ = state_;
    }

    // ── Pending reverse movement (axis-projected, monotonic) ───────────────
    // Projects displacement onto the backward heading axis so the measured
    // distance is always monotonically increasing even with lateral drift.
    // Euclidean distance was non-monotonic when the car drifted sideways.
    if (reverse_active_) {
      if (reverse_enc_armed_) {
        reverse_ref_x_ = enc_last_x_;
        reverse_ref_y_ = enc_last_y_;
        reverse_ref_yaw_ = current_yaw_; // capture actual physical heading
        reverse_enc_armed_ = false;
        reverse_front_dist_start_ = front_dist_;
        log_event(
            "[REVERSE] Started: target=" + std::to_string(reverse_dist_m_) +
            "m  brake_margin=" + std::to_string(reverse_brake_margin_m_) +
            "m  stop_at=" +
            std::to_string(reverse_dist_m_ - reverse_brake_margin_m_) +
            "m  front_start=" + std::to_string(front_dist_) + "m");
      }

      // Signed projection onto physical heading — negative because we drive
      // backward
      double cos_h = std::cos(reverse_ref_yaw_);
      double sin_h = std::sin(reverse_ref_yaw_);
      double dx = enc_last_x_ - reverse_ref_x_;
      double dy = enc_last_y_ - reverse_ref_y_;
      double rev_dist = -(dx * cos_h + dy * sin_h); // positive when reversing
      if (rev_dist < 0.0)
        rev_dist = 0.0;

      double stop_at = reverse_dist_m_ - reverse_brake_margin_m_;
      if (stop_at < 0.0)
        stop_at = 0.0;

      log_event("[REVERSE] tick: axis_dist=" + std::to_string(rev_dist) +
                "m  stop_at=" + std::to_string(stop_at) +
                "m  rem=" + std::to_string(stop_at - rev_dist) +
                "m  front=" + std::to_string(front_dist_) + "m");

      if (rev_dist >= stop_at) {
        moveRobot(0.0, 0.0);
        reverse_active_ = false;
        log_event(
            "[REVERSE] Completed: axis_dist=" + std::to_string(rev_dist) +
            "m  target=" + std::to_string(reverse_dist_m_) +
            "m  stop_at=" + std::to_string(stop_at) +
            "m  coast_err=" + std::to_string(rev_dist - stop_at) +
            "m  front_start=" + std::to_string(reverse_front_dist_start_) +
            "m  front_end=" + std::to_string(front_dist_) + "m  delta_front=" +
            std::to_string(front_dist_ - reverse_front_dist_start_) + "m");
        resetEncoderBlock();
      } else {
        moveRobot(-speed_ / 2.0, 0.0);
      }
      return;
    }

    switch (state_) {
    case MapperState::IDLE: {
      // ── Direction-independent startup ─────────────────────────────
      // Capture initial_yaw_ once from IMU. All hardcoded yaw targets
      // (0, ±π, ±π/2) are offset by this value so the serpentine pattern
      // works at any spawn orientation.

      // One-time initial_yaw_ capture
      if (!initial_yaw_captured_) {
        // Snap initial yaw to the nearest orthogonal world axis (0, 90, 180,
        // 270) if it is within a small threshold (e.g. 5 degrees) of it. This
        // eliminates physics-engine spawn-settle drift and makes orthogonal
        // turns mathematically perfect.
        //For Sim only
        double nearest_orthogonal =
            std::round(current_yaw_ / (M_PI / 2.0)) * (M_PI / 2.0);
        if (std::fabs(normalizeAngle(current_yaw_ - nearest_orthogonal)) <
            (5.0 * M_PI / 180.0)) {
          initial_yaw_ = nearest_orthogonal;
          log_event("IDLE: initial_yaw_ SNAPPED to absolute world grid");
        } else {
          initial_yaw_ = current_yaw_;
        }
        initial_yaw_captured_ = true;
        log_event("IDLE: initial_yaw_ captured = " +
                  std::to_string(initial_yaw_));
      }

      // ── Boot corner-align (before any sweep motion) ─────────────────────────
      // Define the metric origin from the real corner walls so the whole map is
      // built wall-referenced. Runs once; corner_align_enable:false skips it
      // (origin = spawn pose, old behaviour). Needs pose_origin_set_ so the
      // measurements have a pose to reference.
      if (mapper_corner_align_enable_ && !mapper_corner_align_done_ &&
          pose_origin_set_) {
        mapper_corner_align_phase_ = 0;
        turn_complete_ = false;
        turn_stable_count_ = 0;
        state_ = MapperState::CORNER_ALIGN;
        log_event("[CORNER_ALIGN] starting boot calibration at cell=(" +
                  std::to_string(curr_pos_[0]) + "," +
                  std::to_string(curr_pos_[1]) + ")");
        break;
      }

      bool left_wall = left_dist_ < iterable_dist_;
      bool right_wall = right_dist_ < iterable_dist_;

      // Compute step-down yaw: perpendicular to initial heading, AWAY from
      // detected wall. Right wall detected → step LEFT  (initial_yaw_ + π/2) —
      // step is CCW of forward Left  wall detected → step RIGHT (initial_yaw_ -
      // π/2) — step is CW  of forward
      //
      // step_is_cw_: true when step is CW (right of forward), false when CCW
      // (left of forward). Controls sensor left/right swap in
      // markParallelWalls, CHECK_CORNER, FIND_SPACE, NEXT_ROW.
      if (right_wall && !left_wall) {
        step_down_yaw_ = normalizeAngle(initial_yaw_ + M_PI_2);
        step_is_cw_ = false;
        sweep_vertical_dir_ = 1; // step is CCW (left of forward) → +y direction
      } else {
        step_down_yaw_ = normalizeAngle(initial_yaw_ - M_PI_2);
        step_is_cw_ = true;
        sweep_vertical_dir_ =
            -1; // step is CW (right of forward) → -y direction
      }
      log_event("IDLE: step_down_yaw_=" + std::to_string(step_down_yaw_) +
                " step_is_cw_=" + std::to_string(step_is_cw_));

      // ALWAYS start forward (initial_yaw_) — no 180° turn at startup.
      // normalizeAngle(±π) is ambiguous at exactly half-turn: a 1ms IMU drift
      // can flip its sign, spinning the robot CW into the wall instead of CCW.
      // By going forward first, no rotation is needed; the 0-block hit pattern
      // moves from the near wall to the far-end wall, which is perfectly valid.
      direction_ = DIR_RIGHT;
      target_yaw_ = normalizeTarget(initial_yaw_);
      log_event("IDLE: start FORWARD (DIR_RIGHT), target_yaw_=" +
                std::to_string(target_yaw_));
      prev_direction_ = direction_;

      // Sensor-confirm the back wall before marking it.
      // The back wall is in the direction OPPOSITE to sweep (back_y).
      // The sensor facing that direction depends on step_is_cw_ and direction_:
      //   step_is_cw_=true,  DIR_RIGHT → back = left  sensor
      //   step_is_cw_=false, DIR_RIGHT → back = right sensor
      // We always start DIR_RIGHT, so:
      double back_sensor_dist = step_is_cw_ ? left_dist_ : right_dist_;

      // Compute wall position using the actual sensor reading.
      // The side sensor is mounted on the robot body (offset from center), so
      // its reading is slightly less than the true center-to-wall distance.
      // Using ceil(dist/block) instead of a hardcoded 1-block offset ensures
      // the wall is placed at the correct grid row, matching where MOVE_FORWARD
      // places it when the robot physically reaches the same wall from inside.
      int back_blocks =
          std::max(1, (int)std::ceil(back_sensor_dist / oneblock_dist_m_));
      // anti-sweep direction: opposite of sweep_vertical_dir_
      int back_y = curr_pos_[1] + back_blocks * (-sweep_vertical_dir_);

      if (back_y >= 0 && back_y < mapsize_) {
        int back_type =
            (back_sensor_dist < iterable_dist_) ? GRID_WALL : GRID_FREE;
        markCustomCoordinate(curr_pos_[0], back_y, back_type);
        log_event(std::string("[IDLE] back_wall y=") + std::to_string(back_y) +
                  " back_sensor=" + std::to_string(back_sensor_dist) +
                  " back_blocks=" + std::to_string(back_blocks) +
                  " marked=" + (back_type == GRID_WALL ? "WALL" : "FREE"));
      }
      state_ = MapperState::MOVE_FORWARD;
      break;
    }

    case MapperState::CORNER_ALIGN: {
      runMapperCornerAlign();
      break;
    }

    case MapperState::MOVE_FORWARD: {
      // Obstacle detection:
      //
      //  1. FRONT (primary): front_dist <= min_safe_dist_ → always stop.
      //
      //  2. DIAGONAL CORNER: diagonal is low AND the perpendicular side sensor
      //     reads FAR (side is clear) → wall is diagonally ahead, not beside
      //     us. e.g. car going north, front_right sees NE corner: right_dist is
      //     large.
      //
      //  3. DIAGONAL EMERGENCY: diagonal < threshold/2 (~0.12m) → always stop,
      //     regardless of side geometry (imminent edge collision).
      //
      //  IGNORED (corridor false trigger): diagonal is low but the
      //  perpendicular side sensor is also close (~same wall seen from two
      //  angles). A parallel corridor wall projects to front_right ≈
      //  right_dist/sin(45°) ≈ right_dist*1.4. If right_dist >=
      //  3×front_right_dist the wall cannot be the side wall.

      bool front_blocked = front_dist_ <= min_safe_dist_;

      double diag_hard_limit = min_safe_dist_front_ * 0.5; // ~0.12m emergency
      double corner_safe_dist = 0.40; // Safer distance for diagonal corners to avoid hitting wall during rotation
      // ── Issue-1 fix: a diagonal "corner" only blocks the sweep if a wall is
      // actually within reach STRAIGHT AHEAD. Without this guard, the corner
      // logic fires whenever the front-diagonal sensor clips an obstacle EDGE
      // off to the side — even when front is wide open (e.g. front=2.14 m while
      // front_right=0.39 m grazing the H-passage obstacle's corner). That false
      // stop made the robot turn into "passage mode" ~0.4 m (≈2 grid rows)
      // BEFORE it physically reached the obstacle face, inflating the narrow
      // passage from 16 rows to 18. A real row-end corner always has the front
      // wall close too (front_right<=0.40 ⇒ front<~0.7 for a flush corner), so
      // this guard preserves genuine corner stops while ignoring side edges the
      // robot can safely drive straight past (front-stop / diag_emergency below
      // still protect against an actual collision). Set corner_front_block_max_
      // very large (e.g. 99) to restore the old always-stop behavior.
      bool front_in_reach = front_dist_ <= corner_front_block_max_;
      bool right_corner = front_in_reach &&
                          front_right_dist_ <= corner_safe_dist &&
                          front_dist_ > front_right_dist_ &&
                          right_dist_ >= front_right_dist_ * 2.0;
      bool left_corner = front_in_reach &&
                         front_left_dist_ <= corner_safe_dist &&
                         front_dist_ > front_left_dist_ &&
                         left_dist_ >= front_left_dist_ * 2.0;
      // diag_emergency: imminent diagonal collision, BUT suppress when the
      // perpendicular side sensor is also very close — that means front_right
      // (or front_left) is seeing the *side* corridor wall at an oblique angle,
      // not a real corner ahead.  Ratio < 2× indicates a side-wall shadow
      // (e.g. right_dist=0.030m, front_right=0.083m after a NEXT_ROW 90° turn).
      bool right_diag_emerg = front_right_dist_ <= diag_hard_limit &&
                              right_dist_ >= front_right_dist_ * 2.0;
      bool left_diag_emerg = front_left_dist_ <= diag_hard_limit &&
                             left_dist_ >= front_left_dist_ * 2.0;
      bool diag_emergency = right_diag_emerg || left_diag_emerg;
      bool diag_blocked = right_corner || left_corner || diag_emergency;

      if (!front_blocked && !diag_blocked) {
        moveForwardOneBlock();
        // TODO: Re-evalute necessity of this section
        // if (enc_row_carry_ > 0.0) { //Carry forward from previous row last
        // block
        //   if (heading_locked_ and re_entry) {
        //     enc_block_target_ = enc_block_target_ - enc_row_carry_;
        //     log_event(
        //         "NEXT_ROW[COMMIT]: carry=" + std::to_string(enc_row_carry_) +
        //         " -> enc_block_target_=" +
        //         std::to_string(enc_block_target_));
        //     enc_row_carry_ = 0.0;
        //   }
        // }
        obstacle_confirm_count_ = 0;
      } else {
        // Obstacle detected - reconfirm
        moveRobot(0.0, 0.0);
        obstacle_confirm_count_++;
        if (obstacle_confirm_count_ >= obstacle_confirm_ticks_) {
          // ── Block boundary sweep at wall-hit time ─────────────────────
          // The obstacle confirmation phase stops moveForwardOneBlock().
          // During coast enc_dist can cross block boundaries without the normal
          // while-loop seeing it. Use the same forward_brake_margin_m so blocks
          // missed during coast are caught here consistently.
          {
            double cs = enc_block_target_ - forward_brake_margin_m_;
            if (cs < 0.0)
              cs = 0.0;
            while (enc_valid_ && enc_dist_ >= cs) {
              log_event("[MOVE_FORWARD][COAST_BLOCK] enc_dist=" +
                        std::to_string(enc_dist_) +
                        " >= stop_at=" + std::to_string(cs) +
                        " -> committing block during confirm coast");
              resetEncoderBlock(false);
              cs = enc_block_target_ -
                   forward_brake_margin_m_; // recalc after reset
              if (cs < 0.0)
                cs = 0.0;
              blocks_moved_++;
              if (direction_ == DIR_RIGHT)
                curr_pos_[0]++;
              else
                curr_pos_[0]--;
              ensureMapCapacityFor(curr_pos_[0], curr_pos_[1]);
              updateMapSegment(false); // mark traveled cells FREE
              commitPrevPos();         // advance prev_pos for next iteration
              markParallelWalls();
              if (re_entry) {
                recovery_blocks_++;
                log_event("re_entry active -> recovery_blocks incremented to " +
                          std::to_string(recovery_blocks_) + " (coast)");
              }
            }
          }

          // ── Overshoot tolerance (round-up final partial block) ────────────
          // Commit the partial block if enc_dist >= (1-tol)*oneblock AND a
          // real nearby wall is confirmed (front < 1.5 * min_safe_dist).
          // Previously the guard was `front_dist_ <= oneblock_dist_m_` which
          // failed for sensor readings just above 0.3m (e.g. 0.311m).
          double overshoot_threshold_m =
              oneblock_dist_m_ * (1.0 - overshoot_tolerance_);
          if (overshoot_tolerance_ > 0.0 && enc_valid_ &&
              enc_dist_ >= overshoot_threshold_m &&
              front_dist_ <= min_safe_dist_ * 1.5) { // real wall confirmed
            blocks_moved_++;
            if (direction_ == DIR_RIGHT)
              curr_pos_[0]++;
            else
              curr_pos_[0]--;
            ensureMapCapacityFor(curr_pos_[0], curr_pos_[1]);
            updateMapSegment(false);
            commitPrevPos();
            if (re_entry) {
              recovery_blocks_++;
              log_event("re_entry active -> recovery_blocks incremented to " +
                        std::to_string(recovery_blocks_) + " (overshoot)");
            }
            std::ostringstream sr;
            sr << "[OVERSHOOT_TOLERANCE] enc_dist=" << enc_dist_
               << " m >= threshold " << overshoot_threshold_m
               << " m -> extra block committed. curr_pos=(" << curr_pos_[0]
               << "," << curr_pos_[1] << ")"
               << " blocks_moved=" << blocks_moved_;
            log_event(sr.str());
            RCLCPP_INFO(this->get_logger(),
                        "[OVERSHOOT_TOLERANCE] enc_dist=%.3f >= %.3f -> extra "
                        "block. pos=(%d,%d)",
                        enc_dist_, overshoot_threshold_m, curr_pos_[0],
                        curr_pos_[1]);
            markParallelWalls();
            resetEncoderBlock();
          }
          // Encoder ref snaps to current pos on heading-lock of next row,
          // so no partial distance needs to be carried forward explicitly.
          {
            std::ostringstream s;
            s << "[MOVE_FORWARD] Wall hit confirmed (dist=" << front_dist_
              << ") after " << blocks_moved_
              << " blocks. enc_dist=" << enc_dist_;
            log_event(s.str());
          }
          RCLCPP_INFO(this->get_logger(),
                      "[MOVE_FORWARD] Wall hit confirmed (dist=%.3f) after %d "
                      "blocks. enc_dist=%.3f",
                      front_dist_, blocks_moved_, enc_dist_);
          updateMapSegment(true);
          commitPrevPos();

          // Explicitly mark the START wall of the row and the FAR wall.
          // This prevents missing walls when COAST_BLOCK splits the row into pieces.
          int start_x = row_start_x_ + ((direction_ == DIR_RIGHT) ? -1 : 1);
          int far_x = curr_pos_[0] + ((direction_ == DIR_RIGHT) ? 1 : -1);
          
          if (start_x >= 0 && start_x < mapsize_) {
            if (grid_map_[curr_pos_[1]][start_x] == GRID_UNKNOWN) {
              grid_map_[curr_pos_[1]][start_x] = GRID_WALL;
              log_event("[MOVE_FORWARD] Marked START wall at (" + std::to_string(start_x) + "," + std::to_string(curr_pos_[1]) + ")");
            }
          }
          if (far_x >= 0 && far_x < mapsize_) {
            grid_map_[curr_pos_[1]][far_x] = GRID_WALL;
            log_event("[MOVE_FORWARD] Marked FAR wall at (" + std::to_string(far_x) + "," + std::to_string(curr_pos_[1]) + ")");
          }

          // Fix ZB-1: skip markObstacle + RE_ENTRY_RECOVERY on zero-blocks
          // re-entry. If the robot entered the row and immediately hit the far
          // wall (0 blocks), it was already positioned at that wall — stale
          // sensor data would produce unreliable corner marks, and
          // RE_ENTRY_RECOVERY would just waste time. Treat it as a normal
          // wall-hit so CHECK_CORNER decides the next direction.
          if (blocks_moved_ == 0) {
            log_event("[MOVE_FORWARD] Zero-blocks hit");
          }

          MapperState next_st;
          if (re_entry) {
            next_st = MapperState::RE_ENTRY_RECOVERY;
            recovery_phase_ = 0;
            turn_complete_ = false;
            turn_stable_count_ = 0;
          } else {
            next_st = MapperState::CHECK_CORNER;
          }

          // ── Overshoot reversal before direction change ──────────────────
          // If the car traveled >= ignore_ratio of a block before hitting
          // the wall, the map and reality are now out of sync by that amount.
          // Drive backward the exact enc_dist_ before turning to next row.
          if (!(overshoot_tolerance_ > 0.0 && enc_valid_ &&
                enc_dist_ >= overshoot_threshold_m &&
                front_dist_ <= oneblock_dist_m_)) {
            double ignore_threshold =
                oneblock_dist_m_ * overshoot_ignore_ratio_;
            if (enc_valid_ && enc_dist_ >= ignore_threshold) {
              reverse_dist_m_ = enc_dist_;
              reverse_active_ = true;
              reverse_enc_armed_ = true;
              enc_row_carry_ = 0.0;
              enc_row_carry_direction_ = -1;
              log_event("[MOVE_FORWARD] Reversing " +
                        std::to_string(enc_dist_) +
                        "m before direction change");
            } else {
              reverse_active_ = false;
              // Small partial block — carry to next row, tagged with current
              // direction so NEXT_ROW can decide to apply or discard it.
              enc_row_carry_ = enc_dist_;
              enc_row_carry_direction_ = direction_;
              if (enc_valid_ && enc_dist_ > 0.02) {
                log_event("[MOVE_FORWARD] Partial enc " +
                          std::to_string(enc_dist_) +
                          "m captured as carry (dir=" +
                          (direction_ == DIR_RIGHT ? "RIGHT" : "LEFT") + ")");
              }
            }
          }

          state_ = next_st;
          enc_reset_done_ = false;
          turn_complete_ = false; // ensure next turn starts with clean latch
          turn_stable_count_ = 0;
          obstacle_confirm_count_ = 0;
        } else {
          // Waiting for confirmation
          log_event("[MOVE_FORWARD] Potential obstacle (dist=" +
                    std::to_string(front_dist_) + "), confirming... " +
                    std::to_string(obstacle_confirm_count_));
        }
      }
      break;
    }

    case MapperState::CHECK_CORNER: {
      double side_dist;
      if (step_is_cw_) {
        side_dist = (direction_ == DIR_RIGHT) ? right_dist_ : left_dist_;
      } else {
        side_dist = (direction_ == DIR_RIGHT) ? left_dist_ : right_dist_;
      }
      dist_check_ = side_dist;
      std::ostringstream s;
      s << "CHECK_CORNER: sampled side_dist=" << side_dist
        << " (left=" << left_dist_ << ", right=" << right_dist_ << ")";
      log_event(s.str());

      if (dist_check_ < iterable_dist_) {
        RCLCPP_WARN(
            this->get_logger(),
            "[CHECK_CORNER] Blocked (dist=%.3f < %.3f) -> Finding space...",
            dist_check_, iterable_dist_);
        log_event(
            "[CHECK_CORNER] Blocked (dist=" + std::to_string(dist_check_) +
            " < " + std::to_string(iterable_dist_) + ") -> FIND_SPACE");
        log_event("Direction= " + std::to_string(direction_));
        log_event("prev_direction= " + std::to_string(prev_direction_));
        log_event("front_dist= " + std::to_string(front_dist_));
        log_event("front_left_dist= " + std::to_string(front_left_dist_));
        log_event("front_right_dist= " + std::to_string(front_right_dist_));
        log_event("right_dist= " + std::to_string(right_dist_));
        log_event("left_dist= " + std::to_string(left_dist_));
        // Properly reverse heading: if we were sweeping right (South) and hit a
        // corner, we must turn around to face left (North) to backtrack in
        // FIND_SPACE.
        if (direction_ == DIR_RIGHT)
          target_yaw_ = shortestWestYaw();
        else
          target_yaw_ = normalizeTarget(initial_yaw_);
        prev_direction_ = direction_;
        direction_ = (direction_ == DIR_RIGHT) ? DIR_LEFT : DIR_RIGHT;
        MapperState next_st = MapperState::FIND_SPACE;
        state_ = next_st;
        enc_reset_done_ = false;
        side_clear_count_ = 0;
        ticks_ = 0;
        backtracked_blocks_ = 0;
        turn_complete_ = false;
        turn_stable_count_ = 0;
        find_move_ticks_remaining_ = 0;
        find_backtracking_mode_ = false;
      } else {
        ticks_ = 0;
        heading_locked_ = false;
        enc_reset_done_ = false; // arm the one-shot encoder reset for MOVE_DOWN
        RCLCPP_INFO(this->get_logger(),
                    "[CHECK_CORNER] Clear (dist=%.3f >= %.3f) -> MOVE_DOWN",
                    dist_check_, iterable_dist_);
        log_event("[CHECK_CORNER] Clear (dist=" + std::to_string(dist_check_) +
                  " >= " + std::to_string(iterable_dist_) + ") -> MOVE_DOWN");
        logStep1Compare(
            dist_check_); // diagnostic: counter vs pose vs ultrasonic
        target_yaw_ = normalizeTarget(step_down_yaw_);
        state_ = MapperState::MOVE_DOWN;
        turn_complete_ = false;
        turn_stable_count_ = 0;
      }
      break;
    }

    case MapperState::FIND_SPACE: {
      if (!enc_reset_done_) {
        /* 1. Finish the turn — latch on first confirmation to prevent
         * re-calling performImuTurn during the scan_wait phase.
         * Same pattern as MOVE_DOWN phase 1. */
        if (!turn_complete_) {
          if (!performImuTurn(target_yaw_)) {
            scan_wait_ = 0;
            return;
          }
          // performImuTurn returned true — latch and start scan wait
          turn_complete_ = true;
          scan_wait_ = 0;
        }

        /* 1b. Wait for sensor to update (stale data prevention) */
        scan_wait_++;
        if (scan_wait_ < wait_scan_ticks_) {
          moveRobot(0.0, 0.0);
          return;
        }

        resetEncoderBlock();
        heading_locked_ = false;
        enc_reset_done_ = true;
        log_event(
            "[FIND_SPACE] Post-turn+scan encoder reset. enc_dist zeroed.");
      }

      /* 2. Safety check — require obstacle_confirm_ticks_ consecutive
       * below-threshold readings before exiting, preventing a single
       * coasting/stale tick from triggering premature transition to
       * EXPLORE_UNKNOWN. */
      // ── Issue (u_shape obs #2, 2026-06-13b): use min_safe_dist_ (0.30, the
      // STRAIGHT-FRONT wall threshold) here, NOT min_safe_dist_front_ (0.20,
      // the front-DIAGONAL threshold). FIND_SPACE backtracks a row that
      // MOVE_FORWARD already swept; MOVE_FORWARD stops its front wall at
      // min_safe_dist_ (0.30). FIND_SPACE was stopping 0.10 m closer to the
      // wall (1/3 of a cell), and the encoder COAST_BLOCK below then dumped
      // that slop as an extra cell — so every backtracked row ended up ~1 cell
      // LONGER than the forward sweep of the same physical row ("find_space
      // overtravels, hits the wall"). Matching the threshold makes the
      // backtrack row length equal the forward row length.
      if (front_dist_ <= min_safe_dist_) {
        // ── Issue-2 fix: STOP the robot the instant a front wall is detected,
        // before the multi-tick confirmation. MOVE_FORWARD already does this
        // (see the moveRobot(0,0) in its obstacle-reconfirm branch), but
        // FIND_SPACE used to just increment the confirm counter and `return`,
        // leaving the previous forward velocity latched. The robot therefore
        // coasted ~0.25 m into the wall during the 3-tick confirm, pushing
        // enc_dist past the overshoot-tolerance threshold (0.85*oneblock) and
        // committing ONE spurious extra cell at the end of the final FIND_SPACE
        // sweep (the bottom corridor's last row stuck out 1 cell further than
        // every other row). Stopping here keeps enc_dist below the threshold so
        // the terminal row aligns with the rest of the corridor.
        moveRobot(0.0, 0.0);
        obstacle_confirm_count_++;
        if (obstacle_confirm_count_ >= obstacle_confirm_ticks_) {
          // ── Block boundary sweep at wall-hit time ─────────────────────
          {
            double cs = enc_block_target_ - forward_brake_margin_m_;
            if (cs < 0.0)
              cs = 0.0;
            while (enc_valid_ && enc_dist_ >= cs) {
              log_event("[FIND_SPACE][COAST_BLOCK] enc_dist=" +
                        std::to_string(enc_dist_) +
                        " >= stop_at=" + std::to_string(cs) +
                        " -> committing block during confirm coast");
              resetEncoderBlock(false);
              cs = enc_block_target_ - forward_brake_margin_m_;
              if (cs < 0.0)
                cs = 0.0;
              blocks_moved_++;
              if (direction_ == DIR_RIGHT)
                curr_pos_[0]++;
              else
                curr_pos_[0]--;
              ensureMapCapacityFor(curr_pos_[0], curr_pos_[1]);
              updateMapSegment(false); // mark traveled cells FREE
              commitPrevPos();         // advance prev_pos for next iteration
              markParallelWalls();
            }
          }

          // ── Overshoot-tolerance: commit the final partial block if the
          // encoder has already accumulated >= (1 - tolerance) *
          // oneblock_dist_m AND a real wall is visibly close ahead.  Mirrors
          // MOVE_FORWARD logic.
          double overshoot_threshold_m =
              oneblock_dist_m_ * (1.0 - overshoot_tolerance_);
          if (overshoot_tolerance_ > 0.0 && enc_valid_ &&
              enc_dist_ >= overshoot_threshold_m &&
              front_dist_ <= min_safe_dist_ * 1.5) { // real wall confirmed
            blocks_moved_++;
            if (direction_ == DIR_RIGHT)
              curr_pos_[0]++;
            else
              curr_pos_[0]--;
            ensureMapCapacityFor(curr_pos_[0], curr_pos_[1]);
            updateMapSegment(false);
            commitPrevPos();
            markParallelWalls();
            resetEncoderBlock();
            std::ostringstream _sr;
            _sr << "[FIND_SPACE][OVERSHOOT] enc_dist=" << enc_dist_
                << " >= " << overshoot_threshold_m
                << " -> final block committed. curr_pos=(" << curr_pos_[0]
                << "," << curr_pos_[1] << ")";
            log_event(_sr.str());
          }
          obstacle_confirm_count_ = 0;
          side_clear_count_ = 0;
          log_event("FIND_SPACE: front blocked (confirmed x" +
                    std::to_string(obstacle_confirm_ticks_) +
                    ") -> starting unknown-area exploration, enc_dist=" +
                    std::to_string(enc_dist_));

          int forward_x = curr_pos_[0] + ((direction_ == DIR_RIGHT) ? 1 : -1);
          if (forward_x >= 0 && forward_x < mapsize_) {
            if (grid_map_[curr_pos_[1]][forward_x] == GRID_UNKNOWN) {
              grid_map_[curr_pos_[1]][forward_x] = GRID_WALL;
            }
          }

          // ── Overshoot reversal before transitioning to EXPLORE_UNKNOWN ──
          // If the car traveled >= ignore_ratio of a block before hitting
          // the wall, reverse the exact enc_dist_ before starting unknown-area
          // exploration.
          double ignore_threshold = oneblock_dist_m_ * overshoot_ignore_ratio_;
          if (enc_valid_ && enc_dist_ >= ignore_threshold) {
            reverse_dist_m_ = enc_dist_;
            reverse_active_ = true;
            reverse_enc_armed_ = true;
            log_event("[FIND_SPACE] Reversing " + std::to_string(enc_dist_) +
                      "m before EXPLORE_UNKNOWN");
          } else {
            reverse_active_ = false;
          }

          // No carry needed for EXPLORE_UNKNOWN — starts fresh from current
          // pos.
          startExploreUnknown();
        }
        return;
      }
      obstacle_confirm_count_ = 0; // clear on any non-blocked reading

      /* 3. Move forward ONE block (only when not waiting for side confirmation)
       */
      if (side_clear_count_ == 0) {
        int fs_blocks_before = blocks_moved_;
        moveForwardOneBlock();

        if (blocks_moved_ == fs_blocks_before)
          return; // block not completed yet

        /* 4. Commit grid position */
        updateMapSegment(false);
        commitPrevPos();
        markParallelWalls(); // Mark walls adjacent to FIND_SPACE travel path
        scan_wait_ =
            0; // Fix: enforce fresh sensor settle before next safety check
        obstacle_confirm_count_ = 0; // reset confirm count at each block commit

        log_event("FIND_SPACE: moved block → curr_pos=(" +
                  std::to_string(curr_pos_[0]) + "," +
                  std::to_string(curr_pos_[1]) + ")");
      }

      /* 5. Measure side distance */
      double side_dist;
      if (step_is_cw_) {
        side_dist = (direction_ == DIR_RIGHT) ? right_dist_ : left_dist_;
      } else {
        side_dist = (direction_ == DIR_RIGHT) ? left_dist_ : right_dist_;
      }

      log_event("FIND_SPACE: side_dist=" + std::to_string(side_dist) +
                " (left=" + std::to_string(left_dist_) +
                " right=" + std::to_string(right_dist_) + ")");

      if (side_dist > iterable_dist_find_space_) {
        side_clear_count_++;
        log_event("FIND_SPACE: side_clear_count=" +
                  std::to_string(side_clear_count_));
      } else {
        side_clear_count_ = 0;
      }

      /* 6. Opening confirmed */
      if (side_clear_count_ >= side_confirm_ticks_) {

        // Pre-validate: check diagonal sensor toward the step-down direction.
        // When the step-down diagonal is blocked (< min_safe_dist_front_),
        // the car is at an inner corner where the side opened up but there is
        // no room to actually step down. Suppress the transition and reset
        // side_clear_count_ so the car keeps scanning for a genuine opening.
        //
        // Diagonal sensor toward step-down direction:
        //   step_is_cw_ && DIR_RIGHT  -> front_right_dist_ (stepping right,
        //   moving right) step_is_cw_ && DIR_LEFT   -> front_left_dist_
        //   (stepping right, moving left) !step_is_cw_ && DIR_RIGHT ->
        //   front_left_dist_  (stepping left, moving right) !step_is_cw_ &&
        //   DIR_LEFT  -> front_right_dist_ (stepping left, moving left)
        double diag_step_dist = (step_is_cw_ == (direction_ == DIR_RIGHT))
                                    ? front_right_dist_
                                    : front_left_dist_;
        if (diag_step_dist < min_safe_dist_front_) {
          // Step-down diagonal is blocked — not a real opening yet.
          side_clear_count_ = 0;
          log_event("FIND_SPACE: side open but step-down diagonal blocked ("
                    "diag=" +
                    std::to_string(diag_step_dist) + " < " +
                    std::to_string(min_safe_dist_front_) +
                    ") - resetting side_clear_count");
          break;
        }

        log_event("FIND_SPACE: opening confirmed -> turning down");

        // Carry the partial horizontal distance forward.
        // NEXT_ROW will apply it only if the new row goes in the SAME
        // direction (enc_row_carry_direction_ matches direction_). Since
        // NEXT_ROW normally flips direction after FIND_SPACE, the carry will
        // usually be discarded — but re-entry or rare same-direction
        // continuation paths will benefit from it.
        if (enc_valid_ &&
            enc_dist_ >= oneblock_dist_m_ * overshoot_ignore_ratio_ &&
            enc_dist_ < oneblock_dist_m_) {
          enc_row_carry_ = enc_dist_;
          enc_row_carry_direction_ = direction_;
          log_event(
              "[FIND_SPACE] Carry captured: " + std::to_string(enc_row_carry_) +
              "m dir=" + (direction_ == DIR_RIGHT ? "RIGHT" : "LEFT"));
        } else {
          enc_row_carry_ = 0.0;
          enc_row_carry_direction_ = -1;
        }

        side_clear_count_ = 0;
        previous_iter_find_space = true;
        target_yaw_ = normalizeTarget(step_down_yaw_);
        ticks_ = 0;
        heading_locked_ = false;
        enc_reset_done_ = false; // arm the one-shot encoder reset for MOVE_DOWN
        turn_complete_ = false;
        turn_stable_count_ = 0;
        state_ = MapperState::MOVE_DOWN;
        return;
      }

      break;
    }

    case MapperState::MOVE_DOWN: {
      if (!enc_reset_done_) {
        // ── Phase 1: turn settle + scan stabilization ─────────────────
        // performImuTurn is only called until it first returns true (turn
        // confirmed). After that, turn_complete_ is latched and we move
        // into the scan_wait phase without re-calling performImuTurn.
        // Re-calling it would reset turn_stable_count_ on the next tick
        // (the yaw is still within tolerance but the counter starts at 0)
        // which would return false and reset scan_wait_, causing a deadlock.
        if (!turn_complete_) {
          if (!performImuTurn(target_yaw_)) {
            scan_wait_ = 0;
            return;
          }
          // performImuTurn returned true — latch and start scan wait
          turn_complete_ = true;
          scan_wait_ = 0;
        }

        // Wait for scan to stabilize after turn
        scan_wait_++;
        if (scan_wait_ < wait_scan_ticks_) {
          moveRobot(0.0, 0.0);
          return;
        }

        // First tick past settle window: snap encoder and arm heading lock.
        // Apply partial-block carry if a previous MOVE_DOWN ended mid-block
        // (obstacle -> FIND_SPACE -> back to MOVE_DOWN). Subtracting the carry
        // from enc_block_target_ means the first Y-block fires sooner by that
        // amount, keeping grid alignment consistent.
        resetEncoderBlock(); // resets enc_dist_=0,
                             // enc_block_target_=oneblock_dist_m_
        // Adjust MOVE_DOWN target dynamically to compensate for lateral skid
        // incurred during the 180-degree turn.
        enc_block_target_ = getAdaptiveMoveDownTarget();
        enc_down_carry_ = 0.0;
        heading_locked_ = false;
        enc_reset_done_ = true;
        // ── KEY: anchor last_commit_pose to the CURRENT pose (post-turn,
        // pre-drive). This ensures commitCellFromPose measures displacement
        // ONLY from this step-down drive, not from the previous row's last
        // commit (which would include 0.15-0.22m of turn-phase body translation
        // baked into the running pose, causing the 2-row jump: prog~0.46m).
        last_commit_pose_x_ = pose_x_;
        last_commit_pose_y_ = pose_y_;
        last_commit_pose_valid_ = true;
        log_event("[MOVE_DOWN] Post-turn+scan encoder reset. enc_dist zeroed.");
      }
      // ── Phase 2: drive 1 block forward ────────────────────────────────
      // performImuTurn is NOT called here. The heading is already settled;
      // any small drift is corrected inline by moveForwardOneBlock's
      // angular component. This guarantees enc_dist reflects true forward
      // Y-displacement, not arc distance from heading corrections.

      // Safety check: if blocked, don't just stop, but return to FIND_SPACE
      // UPDATED: Use separate thresholds
      if (front_dist_ <= min_safe_dist_ ||
          front_left_dist_ <= min_safe_dist_side_ ||
          front_right_dist_ <= min_safe_dist_side_) {
        obstacle_confirm_count_++;
        if (obstacle_confirm_count_ >= obstacle_confirm_ticks_) {
          int blocks_before = blocks_moved_;
          // ── Block boundary sweep at wall-hit time ─────────────────────
          {
            double cs = enc_block_target_ - forward_brake_margin_m_;
            if (cs < 0.0)
              cs = 0.0;
            while (enc_valid_ && enc_dist_ >= cs) {
              log_event("[MOVE_DOWN][COAST_BLOCK] enc_dist=" +
                        std::to_string(enc_dist_) +
                        " >= stop_at=" + std::to_string(cs) +
                        " -> committing block during confirm coast");
              resetEncoderBlock(false);
              cs = enc_block_target_ - forward_brake_margin_m_;
              if (cs < 0.0)
                cs = 0.0;
              blocks_moved_++;
              commitCellFromPose(true); // Fix B: cell from pose at wall-hit
              ensureMapCapacityFor(curr_pos_[0], curr_pos_[1]);
              updateMapSegment(true);
              commitPrevPos(); // advance prev_pos for next iteration
            }
          }

          // ── Overshoot-tolerance: commit the final partial Y-block if encoder
          // has accumulated enough and a real front wall is close.  Mirrors
          // MOVE_FORWARD / FIND_SPACE overshoot logic.
          double overshoot_threshold_m =
              oneblock_dist_m_ * (1.0 - overshoot_tolerance_);
          if (overshoot_tolerance_ > 0.0 && enc_valid_ &&
              enc_dist_ >= overshoot_threshold_m &&
              front_dist_ <= min_safe_dist_ * 1.5) { // real wall confirmed
            blocks_moved_++;
            commitCellFromPose(true); // Fix B: cell from pose at wall-hit
            ensureMapCapacityFor(curr_pos_[0], curr_pos_[1]);
            updateMapSegment(true);
            commitPrevPos();
            resetEncoderBlock();
            std::ostringstream _sr;
            _sr << "[MOVE_DOWN][OVERSHOOT] enc_dist=" << enc_dist_
                << " >= " << overshoot_threshold_m
                << " -> final block committed. curr_pos=(" << curr_pos_[0]
                << "," << curr_pos_[1] << ")";
            log_event(_sr.str());
          }

          if (blocks_moved_ > blocks_before) {
            // Block successfully completed during coast, we are now in the next
            // row.
            moveRobot(0.0, 0.0);
            prev_direction_ = direction_;
            direction_ = (sweep_vertical_dir_ > 0) ? DIR_DOWN : DIR_TOP;
            state_ = MapperState::NEXT_ROW;
            next_row_phase_ = 0;
            turn_complete_ = false;
            turn_stable_count_ = 0;
            obstacle_confirm_count_ = 0;
            RCLCPP_INFO(this->get_logger(),
                        "[MOVE_DOWN] Block completed during blockage confirm. "
                        "Switching to NEXT_ROW.");
            log_event("[MOVE_DOWN] Block completed -> NEXT_ROW");
            if (backtracked_blocks_ > 0) {
              backtracked_blocks_ = 0;
            }
            return;
          }
          RCLCPP_WARN(this->get_logger(),
                      "[MOVE_DOWN] Blocked confirmed (f=%.2f l=%.2f r=%.2f). "
                      "Switching to FIND_SPACE.",
                      front_dist_, front_left_dist_, front_right_dist_);
          log_event("[MOVE_DOWN] Blocked confirmed -> FIND_SPACE");

          // Properly reverse heading to backtrack in FIND_SPACE.
          if (direction_ == DIR_RIGHT)
            target_yaw_ = shortestWestYaw();
          else
            target_yaw_ = normalizeTarget(initial_yaw_);
          prev_direction_ = direction_;
          direction_ = (direction_ == DIR_RIGHT) ? DIR_LEFT : DIR_RIGHT;
          side_clear_count_ = 0;

          if (curr_pos_[1] + sweep_vertical_dir_ >= 0 &&
              curr_pos_[1] + sweep_vertical_dir_ < mapsize_) {
            if (grid_map_[curr_pos_[1] + sweep_vertical_dir_][curr_pos_[0]] ==
                GRID_UNKNOWN) {
              grid_map_[curr_pos_[1] + sweep_vertical_dir_][curr_pos_[0]] =
                  GRID_WALL;
              log_event("[MOVE_DOWN] Marked front wall at Y=" +
                        std::to_string(curr_pos_[1] + sweep_vertical_dir_));
            }
          }

          // ── Overshoot reversal before returning to FIND_SPACE ─────────────
          // Drive backward the exact enc_dist_ before the 90° turn.
          double ignore_threshold_down =
              oneblock_dist_m_ * overshoot_ignore_ratio_;
          if (enc_valid_ && enc_dist_ >= ignore_threshold_down) {
            reverse_dist_m_ = enc_dist_;
            reverse_active_ = true;
            reverse_enc_armed_ = true;
            enc_down_carry_ = 0.0;
            log_event("[MOVE_DOWN] Reversing " + std::to_string(enc_dist_) +
                      "m before FIND_SPACE");
          } else {
            reverse_active_ = false;
            // Only carry tiny residuals (below threshold, too small to reverse)
            if (enc_valid_ && enc_dist_ > 0.02 &&
                enc_dist_ < oneblock_dist_m_ * (1.0 - overshoot_tolerance_)) {
              enc_down_carry_ = enc_dist_;
              log_event("[MOVE_DOWN] Carrying partial enc: " +
                        std::to_string(enc_down_carry_) +
                        "m (below reverse threshold)");
            } else {
              enc_down_carry_ = 0.0;
            }
          }

          if (obstacle_confirm_count_ > 0) {
            state_ = MapperState::FIND_SPACE;
            enc_reset_done_ = false;
            ticks_ = 0;
            backtracked_blocks_ = 0;
            obstacle_confirm_count_ = 0;
            turn_complete_ = false;
            turn_stable_count_ = 0;
            // ensure any pending find movement is reset
            find_move_ticks_remaining_ = 0;
            find_backtracking_mode_ = false;
            return;
          }
        } else {
          moveRobot(0.0, 0.0);
          log_event("[MOVE_DOWN] Potential blockage, confirming... " +
                    std::to_string(obstacle_confirm_count_));
          log_event("Direction= " + std::to_string(direction_));
          log_event("prev_direction= " + std::to_string(prev_direction_));
          log_event("front_dist= " + std::to_string(front_dist_));
          log_event("front_left_dist= " + std::to_string(front_left_dist_));
          log_event("front_right_dist= " + std::to_string(front_right_dist_));
          log_event("right_dist= " + std::to_string(right_dist_));
          log_event("left_dist= " + std::to_string(left_dist_));
          return;
        }
      } else {
        obstacle_confirm_count_ = 0;
      }

      {
        int blocks_before = blocks_moved_;
        moveForwardOneBlock(true);
        if (blocks_moved_ > blocks_before) {
          // Block complete — commit the Y-column.
          updateMapSegment(false);
          commitPrevPos();
          moveRobot(0.0, 0.0);
          prev_direction_ = direction_;
          direction_ = (sweep_vertical_dir_ > 0) ? DIR_DOWN : DIR_TOP;
          state_ = MapperState::NEXT_ROW;
          next_row_phase_ = 0;
          turn_complete_ = false;
          turn_stable_count_ = 0;
          RCLCPP_INFO(
              this->get_logger(),
              "[MOVE_DOWN] Moved down to row %d. Preparing for NEXT_ROW.",
              curr_pos_[1]);
          std::ostringstream s;
          s << "MOVE_DOWN: new curr_pos=(" << curr_pos_[0] << ","
            << curr_pos_[1] << ")";
          log_event(s.str());
          if (backtracked_blocks_ > 0) {
            backtracked_blocks_ = 0;
          }
        }
      }
      break;
    }

    case MapperState::NEXT_ROW: {
      // Fix 1: Sub-state machine to prevent re-entry into decision logic
      // Phase 0: SAMPLE — wait for servo settle, sample side distance
      // Phase 1: DECIDE — decide direction (runs ONCE)
      // Phase 2: TURN — perform IMU turn
      // Phase 3: WAIT_SCAN — wait for scan stabilization
      // Phase 4: COMMIT — update map and switch to MOVE_FORWARD

      if (next_row_phase_ == 0) {
        // inverting prev_direction_ if previous iter was find_space because
        // find space direction is opposite to iter direction
        if (previous_iter_find_space == true) {
          if (prev_direction_ == DIR_RIGHT) {
            prev_direction_ = DIR_LEFT;
          } else {
            prev_direction_ = DIR_RIGHT;
          }
        }
        previous_iter_find_space = false;
        double look_angle;
        double sample_dist;
        if (step_is_cw_) {
          look_angle =
              (prev_direction_ == DIR_RIGHT) ? SERVO_LEFT : SERVO_RIGHT;
          sample_dist =
              (prev_direction_ == DIR_RIGHT) ? left_dist_ : right_dist_;
        } else {
          look_angle =
              (prev_direction_ == DIR_RIGHT) ? SERVO_RIGHT : SERVO_LEFT;
          sample_dist =
              (prev_direction_ == DIR_RIGHT) ? right_dist_ : left_dist_;
        }
        log_event(std::string("NEXT_ROW: commanded visual look_angle=") +
                  std::to_string(look_angle));
        dist_check_ = sample_dist;
        log_event("NEXT_ROW: sampled dist_check=" +
                  std::to_string(dist_check_));
        next_row_phase_ = 1; // move to DECIDE
        break;
      }

      if (next_row_phase_ == 1) {
        // DECIDE (executes exactly once)
        // Fix NR-1: require dist_check to exceed iterable_dist by at least
        // reentry_hysteresis_ to avoid false re-entries when sensor reads are
        // only 4-10 mm above threshold.
        //
        // Fix NR-2: In curved rooms (O-shape, curved corridors), the oblique
        // angle of the wall at the end of a row can make the side sensor read
        // a gap of 0.38-0.60m even though there is no re-entry path — the
        // curved wall just appears farther away at that angle. Guard against
        // this by requiring front_dist to be large enough (robot is not
        // pressed against a curved end wall). If front_dist < 2*min_safe_dist,
        // the robot is near a curved boundary and any apparent side gap is an
        // artifact of the wall curvature, not a real re-entry opening.
        bool side_gap_detected =
            (dist_check_ > iterable_dist_ + reentry_hysteresis_);
        if (side_gap_detected) {
          RCLCPP_INFO(this->get_logger(),
                      "[NEXT_ROW] Found re-entry path (dist=%.3f >= %.3f, "
                      "front=%.3f OK). Resuming %s.",
                      dist_check_, iterable_dist_ + reentry_hysteresis_,
                      front_dist_,
                      (prev_direction_ == DIR_RIGHT) ? "RIGHT" : "LEFT");
          log_event(
              "NEXT_ROW decision: Found re-entry -> resume previous direction");
          if (prev_direction_ == DIR_RIGHT)
            target_yaw_ = normalizeTarget(initial_yaw_);
          else
            target_yaw_ = shortestWestYaw();
          direction_ = prev_direction_;
          next_row_re_entry_ = true;
        } else {
          RCLCPP_INFO(this->get_logger(),
                      "[NEXT_ROW] No re-entry (dist=%.3f, front=%.3f). "
                      "Flipping direction.",
                      dist_check_, front_dist_);
          log_event("NEXT_ROW: No re-entry -> flipping direction");
          if (prev_direction_ == DIR_RIGHT) {
            target_yaw_ = shortestWestYaw();
            direction_ = DIR_LEFT;
          } else {
            target_yaw_ = normalizeTarget(initial_yaw_);
            direction_ = DIR_RIGHT;
          }
          next_row_re_entry_ = false;
        }
        next_row_phase_ = 2;
        scan_wait_ = 0;
        turn_complete_ = false;
        turn_stable_count_ = 0;
        break;
      }

      if (next_row_phase_ == 2) {
        // TURN
        if (!performImuTurn(target_yaw_)) {
          return;
        }
        turn_complete_ = true;
        next_row_phase_ = 3;
        scan_wait_ = 0;
        break;
      }

      if (next_row_phase_ == 3) {
        // WAIT_SCAN
        moveRobot(0.0, 0.0);
        scan_wait_++;
        if (scan_wait_ >= wait_scan_ticks_) {
          next_row_phase_ = 4;
          markParallelWalls();
        }
        break;
      }

      if (next_row_phase_ == 4) {
        // COMMIT (executes exactly once)
        resetEncoderBlock(); // resets enc_dist_=0,
                             // enc_block_target_=oneblock_dist_m_

        // The ideal grid anchor from commitPrevPos() is preserved here.
        // Any physical drift during the IMU turn (which can take several
        // seconds) shows up as a head-start in poseProgress(), causing the
        // first block to adaptively adjust its drive distance to realign with
        // the lattice.
        heading_locked_ = false;

        // ── Direction-aware enc_row_carry application (user proposal) ──────
        // The carry records how far the robot traveled past its last grid
        // commit at the end of the previous row (either from MOVE_FORWARD
        // wall-hit or FIND_SPACE opening detection), tagged with the direction
        // of travel when captured.
        //
        // Apply rule:
        //   SAME direction as new row  → subtract carry from first block target
        //     (robot is already enc_row_carry_ meters into the new block)
        //   OPPOSITE direction         → discard carry
        //     (robot reversed / turned; the partial distance no longer maps
        //      to the new row's grid axis)
        if (enc_row_carry_ > 0.0) {
          if (direction_ == enc_row_carry_direction_) {
            // Same direction: first block fires early by carry amount
            double applied = std::min(
                enc_row_carry_, oneblock_dist_m_ - forward_brake_margin_m_);
            enc_block_target_ = oneblock_dist_m_ - applied;
            log_event(
                "[NEXT_ROW] Carry APPLIED: " + std::to_string(applied) +
                "m (dir=" + (direction_ == DIR_RIGHT ? "RIGHT" : "LEFT") +
                ") -> enc_block_target_=" + std::to_string(enc_block_target_));
          } else {
            // Opposite direction: discard
            log_event(
                "[NEXT_ROW] Carry DISCARDED: " +
                std::to_string(enc_row_carry_) + "m (carry_dir=" +
                (enc_row_carry_direction_ == DIR_RIGHT ? "RIGHT" : "LEFT") +
                " != new_dir=" + (direction_ == DIR_RIGHT ? "RIGHT" : "LEFT") +
                ")");
          }
          enc_row_carry_ = 0.0;
          enc_row_carry_direction_ = -1;
        }

        state_ = MapperState::MOVE_FORWARD;
        blocks_moved_ = 0;
        row_start_x_ = curr_pos_[0];
        row_start_y_ = curr_pos_[1];
        // updateMapSegment was already called in MOVE_DOWN after the down-block
        // completed, so prev_pos_ == curr_pos_ here — guard against redundant
        // updates.
        if (prev_pos_ != curr_pos_) {
          updateMapSegment(false);
          commitPrevPos();
        }

        if (next_row_re_entry_) {
          re_entry = true;
          log_event("NEXT_ROW: switching to MOVE_FORWARD with re_entry=true");
        } else {
          log_event(
              "NEXT_ROW: switching to MOVE_FORWARD with flipped direction");
        }
        // Reset for next use
        next_row_phase_ = 0;
      }
      break;
    }

    case MapperState::RE_ENTRY_RECOVERY: {
      // Fix 2: Non-blocking per-tick FSM instead of blocking while loop
      // Phase 0: INIT — set direction and target yaw (once)
      // Phase 1: TURN — perform IMU turn
      // Phase 2: WAIT_SCAN — wait for scan stabilization
      // Phase 3: MOVE — move forward one block per tick until recovery_blocks_
      // == 0

      if (recovery_phase_ == 0) {
        // INIT (runs once)
        log_event("RE_ENTRY_RECOVERY started");
        re_entry = false;
        re_entry_recovery = true;
        if (prev_direction_ == DIR_RIGHT) {
          target_yaw_ = shortestWestYaw();
          direction_ = DIR_LEFT;
          log_event("RE_ENTRY_RECOVERY: flipping to LEFT for recovery");
        } else {
          target_yaw_ = normalizeTarget(initial_yaw_);
          direction_ = DIR_RIGHT;
          log_event("RE_ENTRY_RECOVERY: flipping to RIGHT for recovery");
        }
        recovery_phase_ = 1;
        scan_wait_ = 0;
        turn_complete_ = false;
        turn_stable_count_ = 0;
        break;
      }

      if (recovery_phase_ == 1) {
        // TURN
        if (!performImuTurn(target_yaw_)) {
          return;
        }
        turn_complete_ = true;
        recovery_phase_ = 2;
        scan_wait_ = 0;
        break;
      }

      if (recovery_phase_ == 2) {
        // WAIT_SCAN
        moveRobot(0.0, 0.0);
        scan_wait_++;
        if (scan_wait_ >= wait_scan_ticks_) {
          resetEncoderBlock();
          heading_locked_ = false;
          recovery_phase_ = 3;
          log_event("RE_ENTRY_RECOVERY: turn and scan wait done, starting "
                    "recovery movement");
        }
        break;
      }

      if (recovery_phase_ == 3) {
        // MOVE — one block per tick cycle (non-blocking)
        if (recovery_blocks_ > 0) {
          if (front_dist_ > min_safe_dist_) {
            moveForwardOneBlock();
            // moveForwardOneBlock will decrement recovery_blocks_ internally
            // when re_entry_recovery is true
          } else {
            log_event("RE_ENTRY_RECOVERY: obstacle on recovery path -> "
                      "startExploreUnknown()");
            recovery_phase_ = 0;
            startExploreUnknown();
          }
          break;
        }
        // Recovery complete — continue in the recovery direction (= next
        // main-sweep direction).
        // Clear any residual carry: after recovery_blocks_ * oneblock_dist_m_
        // of movement in the opposite direction, the original partial-block
        // reference is no longer valid for the new row start position.
        enc_row_carry_ = 0.0;
        enc_row_carry_direction_ = -1;
        re_entry_recovery = false;
        turn_complete_ = false;
        turn_stable_count_ = 0;
        heading_locked_ = false;
        // Use snap reset (not carry) — the recovery moved in the reverse
        // direction; its overshoot must NOT be imported into the first
        // MOVE_FORWARD block (direction change).
        resetEncoderBlock();
        state_ = MapperState::MOVE_FORWARD;
        blocks_moved_ = 0;
        row_start_x_ = curr_pos_[0];
        row_start_y_ = curr_pos_[1];
        recovery_phase_ = 0;
        log_event("RE_ENTRY_RECOVERY finished -> switching to MOVE_FORWARD");
      }
      break;
    }
    // REVERT_PARTIAL state removed — partial steps are now carried forward
    // into the next row's encoder reference via enc_row_carry_.
    case MapperState::EXPLORE_UNKNOWN: {

      // Post-sweep exploration: find and visit reachable UNKNOWN cells
      // Phase 0: BFS to find nearest frontier unknown, plan 4-dir path
      // Phase 1: IMU turn to face next waypoint
      // Phase 2: move forward one block toward next waypoint
      // Phase 3: arrived at waypoint — mark cell, rescan, back to phase 0

      if (explore_phase_ == 0) {
        // ---- BFS: find nearest reachable UNKNOWN frontier cell ----
        std::vector<int> target_cell = findNearestFrontierCell();

        if (target_cell[0] < 0) {
          // No more reachable unknowns — mark adjacent unknowns as walls, stop
          log_event("EXPLORE_UNKNOWN[P0]: no more reachable frontier cells -> "
                    "marking and stopping");
          markUnreachableUnknowns();
          stopMapping();
          break;
        }

        // ---- Dijkstra direction-weighted path to frontier cell ----
        std::vector<std::vector<int>> goto_pos = {
            {target_cell[0], target_cell[1]}};
        // Try to navigate TO the unknown cell directly (it will either be free
        // or wall)
        explore_path_ = dijkstraPath4Dir(curr_pos_[0], curr_pos_[1],
                                         target_cell[0], target_cell[1]);
        if (explore_path_.empty()) {
          // Path blocked — mark it as wall and retry
          log_event("EXPLORE_UNKNOWN[P0]: Dijkstra path empty to (" +
                    std::to_string(target_cell[0]) + "," +
                    std::to_string(target_cell[1]) + ") -> marking WALL");
          grid_map_[target_cell[1]][target_cell[0]] = GRID_WALL;
          break; // retry next tick
        }
        // Mark target as visited so future BFS rounds skip it
        explore_visited_cells_.insert({target_cell[0], target_cell[1]});
        explore_path_index_ = 1; // index 0 is current pos
        explore_phase_ = 1;
        // Log full plan
        {
          std::ostringstream s;
          s << "EXPLORE_UNKNOWN[P0]: from=(" << curr_pos_[0] << ","
            << curr_pos_[1] << ") frontier=(" << target_cell[0] << ","
            << target_cell[1] << ") path_len=" << explore_path_.size()
            << " heading_now=" << std::fixed << std::setprecision(3)
            << current_yaw_ << "  path:";
          for (int i = 0; i < (int)explore_path_.size(); i++)
            s << " [" << i << "](" << explore_path_[i][0] << ","
              << explore_path_[i][1] << ")";
          log_event(s.str());
        }
        logNeighbourhood(curr_pos_[0], curr_pos_[1], "P0-start");
        // fall-through intentional
      }

      if (explore_phase_ == 1) {
        // ---- Turn to face next waypoint ----
        if (explore_path_index_ >= (int)explore_path_.size()) {
          // Arrived at destination
          log_event("EXPLORE_UNKNOWN[P1]: all waypoints done -> phase 3 "
                    "(post-arrive scan)");
          explore_phase_ = 3;
          scan_wait_ = 0;
          break;
        }
        int nx = explore_path_[explore_path_index_][0];
        int ny = explore_path_[explore_path_index_][1];
        int dx = nx - curr_pos_[0];
        int dy = ny - curr_pos_[1];
        // Compute required yaw (4-directional only)
        // For West (dx==-1): choose +π or -π based on which is shorter from
        // current_yaw_. normalizeAngle(M_PI - current_yaw_) and
        // normalizeAngle(-M_PI - current_yaw_) are equivalent in distance but
        // may produce opposite spin directions.
        double req_yaw = 0.0;
        // Grid axes relative to initial_yaw_:
        //   dx=+1  = forward along initial_yaw_
        //   dx=-1  = backward (opposite of initial_yaw_)
        //   dy=+1  = step-down direction (step_down_yaw_)
        //   dy=-1  = step-up (opposite of step_down_yaw_)
        if (dx == 1)
          req_yaw = initial_yaw_;
        else if (dx == -1)
          req_yaw =
              shortestWestYaw(); // ±π + initial_yaw_, shortest from current
        // Grid y-axis convention (set at startup from step_is_cw_):
        //   sweep_vertical_dir_ = +1 (CCW): step_down → dy = +1
        //   sweep_vertical_dir_ = -1 (CW):  step_down → dy = -1
        // So dy == sweep_vertical_dir_ always means "going in step_down
        // direction", regardless of spawn orientation or CW/CCW sweep choice.
        else if (dy == sweep_vertical_dir_)
          req_yaw = step_down_yaw_; // step_down direction
        else if (dy == -sweep_vertical_dir_) {
          // step_up = opposite of step_down. Pick the ±π sign that gives the
          // shorter rotation from current_yaw_.
          double op1 = normalizeAngle(step_down_yaw_ + M_PI);
          double op2 = normalizeAngle(step_down_yaw_ - M_PI);
          double e1 = std::fabs(normalizeAngle(op1 - current_yaw_));
          double e2 = std::fabs(normalizeAngle(op2 - current_yaw_));
          req_yaw = (e1 <= e2) ? op1 : op2;
        }
        explore_target_yaw_ = req_yaw;
        turn_complete_ = false;
        turn_stable_count_ = 0;
        bool is_final_p1 =
            (explore_path_index_ == (int)explore_path_.size() - 1);
        {
          // dy==+sweep_vertical_dir_ = step_down (S); dy==-sweep_vertical_dir_
          // = step_up (N)
          static const char *dirName[] = {"E", "W", "S", "N", "?"};
          int didx = (dx == 1)                     ? 0 // forward (initial_yaw_)
                     : (dx == -1)                  ? 1 // backward
                     : (dy == sweep_vertical_dir_) ? 2 // step_down
                     : (dy == -sweep_vertical_dir_) ? 3 // step_up
                                                    : 4;
          int cellVal = (nx >= 0 && ny >= 0 && ny < (int)grid_map_.size() &&
                         nx < (int)grid_map_[0].size())
                            ? grid_map_[ny][nx]
                            : -1;
          static const char *cellName[] = {"UNKNOWN", "FREE", "WALL", "??"};
          std::ostringstream s;
          s << "EXPLORE_UNKNOWN[P1]: wp[" << explore_path_index_ << "/("
            << explore_path_.size() - 1 << ")]"
            << " from=(" << curr_pos_[0] << "," << curr_pos_[1] << ")"
            << " -> (" << nx << "," << ny << ")"
            << " dir=" << dirName[didx] << " cell="
            << (cellVal >= 0 && cellVal <= 2 ? cellName[cellVal] : "?")
            << " req_yaw=" << std::fixed << std::setprecision(4) << req_yaw
            << " curr_yaw=" << current_yaw_
            << " turn_deg=" << std::setprecision(1)
            << (normalizeAngle(req_yaw - current_yaw_) * 180.0 / M_PI)
            << " final=" << (is_final_p1 ? "YES" : "NO");
          log_event(s.str());
        }
        explore_phase_ = 11; // turning sub-phase
        // fall-through intentional
      }

      if (explore_phase_ == 11) {
        // Still turning
        if (!performImuTurn(explore_target_yaw_))
          return;
        // Turn done
        int is_final = (explore_path_index_ == (int)explore_path_.size() - 1);
        if (is_final) {
          // Final waypoint: wait for scan to stabilise before entering unknown
          // cell
          log_event("EXPLORE_UNKNOWN[P11]: turn done, FINAL wp -> entering "
                    "scan_wait (phase 12)");
          scan_wait_ = 0;
          explore_obs_confirm_ = 0; // ensure clean slate before final approach
          explore_phase_ = 12;
        } else {
          // Intermediate waypoint: skip scan wait, start driving immediately.
          // Always reset encoder here so phase 11's 5-tick IMU stability
          // coast (robot hasn't fully stopped) is discarded. The phase-2
          // first-tick gate will take a second, even fresher snapshot.
          log_event("EXPLORE_UNKNOWN[P11]: turn done, intermediate wp -> start "
                    "drive (phase 2)");
          explore_obs_confirm_ = 0; // clean slate
          resetEncoderBlock();      // discard coast from IMU stability wait
          heading_locked_ = false;  // phase 2 first-tick uses this as a gate
          explore_phase_ = 2;
        }
        break;
      }

      if (explore_phase_ == 12) {
        // Scan stabilize wait (only for the FINAL waypoint before entering
        // UNKNOWN cell)
        moveRobot(0.0, 0.0);
        scan_wait_++;
        if (scan_wait_ < wait_scan_ticks_)
          return;
        log_event("EXPLORE_UNKNOWN[P12]: scan_wait done F=" +
                  std::to_string(front_dist_) +
                  " FL=" + std::to_string(front_left_dist_) +
                  " FR=" + std::to_string(front_right_dist_) +
                  " L=" + std::to_string(left_dist_) + " R=" +
                  std::to_string(right_dist_) + " -> start drive (phase 2)");
        explore_obs_confirm_ =
            0;               // absolutely fresh before final approach drive
        resetEncoderBlock(); // fresh encoder reference before forward drive
        heading_locked_ = false;
        explore_phase_ = 2; // proceed to move
        // fall-through intentional
      }

      if (explore_phase_ == 2) {
        // ---- Move forward one block toward next explore waypoint ----
        // IMPORTANT: do NOT use moveForwardOneBlock() here — that function has
        // sweep-FSM side effects (updates curr_pos_ via direction_, increments
        // blocks_moved_, resets enc_dist_ internally). Instead we drive inline
        // using explore_target_yaw_ for heading.

        // Obstacle check:
        // - For the FINAL waypoint (UNKNOWN cell): use confirmation counter to
        // avoid
        //   stale-scan false positives, then mark as WALL and replan.
        // - For intermediate FREE waypoints: if blocked (shouldn't happen since
        // BFS
        //   said FREE) just replan immediately without marking — maybe map
        //   changed.
        bool is_final_wp =
            (explore_path_index_ == (int)explore_path_.size() - 1);
        // Obstacle check strategy:
        // - Final waypoints (UNKNOWN cells): full check with diagonal sensors
        // - Intermediate waypoints (FREE cells): front-only — diagonal sensors
        //   pick up adjacent walls/corners that don't actually block the path
        bool front_blocked = front_dist_ <= min_safe_dist_;
        bool blocked;
        if (is_final_wp) {
          double diag_hard_limit = min_safe_dist_front_ * 0.5;
          bool diag_blocked = front_right_dist_ <= min_safe_dist_front_ ||
                              front_left_dist_ <= min_safe_dist_front_ ||
                              front_right_dist_ <= diag_hard_limit ||
                              front_left_dist_ <= diag_hard_limit;
          blocked = front_blocked || diag_blocked;
        } else {
          blocked = front_blocked;
        }
        if (blocked) {
          if (is_final_wp) {
            explore_obs_confirm_++;
            // Log every blocked reading for final waypoint
            {
              std::ostringstream s;
              s << "EXPLORE_UNKNOWN[P2]: BLOCKED final wp=("
                << explore_path_[explore_path_index_][0] << ","
                << explore_path_[explore_path_index_][1] << ")"
                << " confirm=" << explore_obs_confirm_ << "/"
                << obstacle_confirm_ticks_ << " F=" << std::fixed
                << std::setprecision(3) << front_dist_
                << " FL=" << front_left_dist_ << " FR=" << front_right_dist_
                << " L=" << left_dist_ << " R=" << right_dist_
                << " enc=" << enc_dist_ << "/" << oneblock_dist_m_;
              log_event(s.str());
            }
            if (explore_obs_confirm_ < obstacle_confirm_ticks_) {
              moveRobot(0.0, 0.0);
              break;
            }
            // Confirmed obstacle — mark cell as wall and replan
            int nx = explore_path_[explore_path_index_][0];
            int ny = explore_path_[explore_path_index_][1];
            int old_val = grid_map_[ny][nx];
            log_event("EXPLORE_UNKNOWN[P2]: WALL CONFIRMED at (" +
                      std::to_string(nx) + "," + std::to_string(ny) +
                      ") old=" + std::to_string(old_val) +
                      " F=" + std::to_string(front_dist_) +
                      " min_safe=" + std::to_string(min_safe_dist_) +
                      " -> GRID_WALL, replanning");
            grid_map_[ny][nx] = GRID_WALL;
            logNeighbourhood(nx, ny, "after-WALL");
          } else {
            // Intermediate FREE cell blocked. Don't mark as WALL — marking
            // kills all BFS paths through that cell. Just reset to phase 0 so
            // BFS finds an alternative route. Only terminate if BFS itself
            // fails.
            int bx = explore_path_[explore_path_index_][0];
            int by = explore_path_[explore_path_index_][1];
            log_event("EXPLORE_UNKNOWN[P2]: BLOCKED intermediate wp_idx=" +
                      std::to_string(explore_path_index_) +
                      " F=" + std::to_string(front_dist_) +
                      " L=" + std::to_string(left_dist_) +
                      " R=" + std::to_string(right_dist_) + " -> (" +
                      std::to_string(bx) + "," + std::to_string(by) +
                      ") kept FREE, replanning around obstacle");
          }
          moveRobot(0.0, 0.0);
          // Reverse-or-discard the partial block before replanning,
          // matching MOVE_FORWARD wall-hit behaviour.
          {
            double ignore_thr = oneblock_dist_m_ * overshoot_ignore_ratio_;
            if (enc_valid_ && enc_dist_ >= ignore_thr) {
              reverse_dist_m_ = enc_dist_;
              reverse_active_ = true;
              reverse_enc_armed_ = true;
              log_event("EXPLORE_UNKNOWN[P2]: obstacle mid-block enc=" +
                        std::to_string(enc_dist_) + "m >= thr " +
                        std::to_string(ignore_thr) +
                        "m -> reversing before replan");
            } else {
              log_event("EXPLORE_UNKNOWN[P2]: obstacle mid-block enc=" +
                        std::to_string(enc_dist_) + "m < thr " +
                        std::to_string(ignore_thr) +
                        "m -> discarding partial distance");
              resetEncoderBlock();
            }
          }
          explore_obs_confirm_ = 0;
          explore_phase_ = 0; // replan
          break;
        }
        // Not blocked — reset obs counter and log every tick in phase 2
        // Additional safety: check diagonal sensors even for intermediate
        // waypoints — only genuine forward-collision threats (very close
        // corner, oblique wall). The BFS planner already verified all
        // intermediate cells are FREE, so side proximity while traversing
        // a tight corridor is expected and must NOT abort the path.
        if (!is_final_wp) {
          double diag_hard_limit = min_safe_dist_front_ * 0.5;
          // Diagonal emergency: corner sensor dangerously close
          bool diag_emerg = front_right_dist_ <= diag_hard_limit ||
                            front_left_dist_ <= diag_hard_limit;
          // Diagonal corner: oblique wall visible ahead while side is clear
          double corner_safe_dist = 0.40;
          // Consistency with MOVE_FORWARD's Issue-1 guard: a diagonal "corner"
          // only halts (→ replan) when a wall is actually within reach STRAIGHT
          // AHEAD. Without front_in_reach, a front-diagonal grazing an obstacle
          // EDGE off to the side triggers a needless replan even though the BFS
          // path ahead is wide open. Same param as MOVE_FORWARD.
          bool front_in_reach = front_dist_ <= corner_front_block_max_;
          bool right_corner = front_in_reach &&
                              front_right_dist_ <= corner_safe_dist &&
                              front_dist_ > front_right_dist_ &&
                              right_dist_ >= front_right_dist_ * 2.0;
          bool left_corner = front_in_reach &&
                             front_left_dist_ <= corner_safe_dist &&
                             front_dist_ > front_left_dist_ &&
                             left_dist_ >= front_left_dist_ * 2.0;
          // NOTE: side_emerg intentionally removed here. When the robot travels
          // through a narrow corridor (e.g., the U-shape side passage) the side
          // sensors legitimately read ≤ min_safe_dist_side_. The BFS path
          // planner already confirmed the intermediate cells are FREE, so
          // aborting on side distance causes a premature replan and leaves the
          // open side of the U unmapped. Only diag/corner checks — which signal
          // true imminent forward collisions — should halt an intermediate
          // waypoint step.
          if (diag_emerg || right_corner || left_corner) {
            std::ostringstream _se;
            _se << "EXPLORE_UNKNOWN[P2]: SAFETY STOP intermediate wp="
                << explore_path_index_ << " F=" << front_dist_
                << " FL=" << front_left_dist_ << " FR=" << front_right_dist_
                << " L=" << left_dist_ << " R=" << right_dist_
                << " (diag_emerg=" << diag_emerg << " R_corner=" << right_corner
                << " L_corner=" << left_corner << ") -> replan";
            log_event(_se.str());
            moveRobot(0.0, 0.0);
            // Reverse-or-discard matching MOVE_FORWARD wall-hit behaviour.
            {
              double ignore_thr = oneblock_dist_m_ * overshoot_ignore_ratio_;
              if (enc_valid_ && enc_dist_ >= ignore_thr) {
                reverse_dist_m_ = enc_dist_;
                reverse_active_ = true;
                reverse_enc_armed_ = true;
                log_event("EXPLORE_UNKNOWN[P2]: safety-stop enc=" +
                          std::to_string(enc_dist_) +
                          "m -> reversing before replan");
              } else {
                resetEncoderBlock();
              }
            }
            heading_locked_ = false;
            explore_obs_confirm_ = 0;
            explore_phase_ = 0; // replan
            break;
          }
        }
        explore_obs_confirm_ = 0;
        {
          std::ostringstream s;
          s << "EXPLORE_UNKNOWN[P2]: driving wp[" << explore_path_index_ << "/("
            << explore_path_.size() - 1 << ")]"
            << " final=" << (is_final_wp ? "YES" : "NO")
            << " enc=" << std::fixed << std::setprecision(3) << enc_dist_ << "/"
            << oneblock_dist_m_ << " F=" << front_dist_
            << " min_safe=" << min_safe_dist_
            << " obs_confirm=" << explore_obs_confirm_
            << " yaw=" << current_yaw_ << " tgt_yaw=" << explore_target_yaw_;
          log_event(s.str());
        }

        // Phase 2 first-tick gate: heading already guaranteed by phase 11's
        // performImuTurn. We use heading_locked_==false purely as a one-shot
        // trigger to take the cleanest possible encoder reference right before
        // drive begins — after the stop command has had two full timer ticks
        // (100ms) to let the robot settle from previous block's coast.
        if (!heading_locked_) {
          resetEncoderBlock(); // always snap to current position
          heading_locked_ = true;
        }

        // Open-loop forward drive — no inline angular correction.
        // Skid-steer physics causes forward slip with differential steering;
        // re-alignment happens at each block boundary via performImuTurn in
        // phase 11, matching the moveForwardOneBlock pattern exactly.
        moveRobot(speed_, 0.0);

        // ── Block-complete gate ──────────────────────────────────────────
        // POSE-ANCHORED to the absolute lattice (same principle as
        // moveForwardOneBlock). The OLD gate fired on raw enc_dist_ >=
        // oneblock-margin, then fully STOPPED and snap-reset the encoder —
        // discarding the post-gate coast. Nothing corrected that coast, so
        // every explore cell physically consumed ~0.35 m (log-measured: front
        // sensor dropped ~0.348 m per committed cell) instead of the 0.30 m
        // of normal mapping → ~16% overtravel. Effect: the U-side mapped
        // SHORTER under explore than under normal sweeping, and on the way
        // back OUT of a corridor the robot over-ran by ~0.05 m/cell and hit
        // the wall (u_shape obs #3/#4, docs/06 2026-06-13b).
        //
        // FIX: stop the block when the ABSOLUTE pose reaches the target cell's
        // IDEAL centre (minus the brake margin) projected on the drive
        // heading. The coast past that point is absorbed because the NEXT
        // block measures from the (drifted) pose to the next ideal centre —
        // exactly what MOVE_FORWARD's pose gate does. enc_dist_ is retained as
        // a runaway safety bound (oneblock * pose_gate_enc_safety_). Set
        // explore_pose_anchored:=false to restore the legacy encoder gate.
        bool blk_done;
        if (explore_pose_anchored_ && pose_origin_set_) {
          double tx, ty;
          cellToIdealPose(explore_path_[explore_path_index_][0],
                          explore_path_[explore_path_index_][1], tx, ty);
          double dh_c = std::cos(explore_target_yaw_),
                 dh_s = std::sin(explore_target_yaw_);
          // Signed remaining distance to the ideal centre along the heading.
          double remaining = (tx - pose_x_) * dh_c + (ty - pose_y_) * dh_s;
          double enc_safety = oneblock_dist_m_ * pose_gate_enc_safety_;
          blk_done = (remaining <= forward_brake_margin_m_) ||
                     (enc_valid_ && enc_dist_ >= enc_safety);
        } else {
          // Legacy: block complete when encoder accumulates one block distance.
          double fwd_stop_exp = enc_block_target_ - forward_brake_margin_m_;
          if (fwd_stop_exp < 0.0)
            fwd_stop_exp = 0.0;
          blk_done = (enc_valid_ && enc_dist_ >= fwd_stop_exp);
        }
        if (blk_done) {
          // Commit position from path (not from direction_)
          int old_cx = curr_pos_[0], old_cy = curr_pos_[1];
          // Diagnostic: per-block gate values so the pose-anchored fix can be
          // verified against normal mapping (expect pose Δ ≈ 0.30 m/cell).
          log_event(
              "[EXPLORE_POSEGATE] commit cell=(" +
              std::to_string(explore_path_[explore_path_index_][0]) + "," +
              std::to_string(explore_path_[explore_path_index_][1]) +
              ") enc_dist=" + std::to_string(enc_dist_) +
              " pose=(" + std::to_string(pose_x_) + "," +
              std::to_string(pose_y_) + ") anchored=" +
              std::to_string(explore_pose_anchored_ ? 1 : 0));
          curr_pos_[0] = explore_path_[explore_path_index_][0];
          curr_pos_[1] = explore_path_[explore_path_index_][1];
          ensureMapCapacityFor(curr_pos_[0], curr_pos_[1]);
          int old_cell = grid_map_[curr_pos_[1]][curr_pos_[0]];
          bool is_final_wp2 =
              (explore_path_index_ == (int)explore_path_.size() - 1);
          // Wall-on-arrival rule (docs/08 §4, kills the doc 07 §3 phantom):
          // the FINAL waypoint is an UNKNOWN frontier cell. Only mark it FREE
          // if the forward sensor is actually clear on arrival. If a wall is
          // right in front (e.g. the cell sits past the room boundary), mark
          // it WALL instead — never paint a free cell the robot could not
          // truly enter. Intermediate waypoints are already-confirmed FREE
          // cells, so they keep the unconditional promotion.
          if (is_final_wp2 && front_dist_ <= min_safe_dist_) {
            if (grid_map_[curr_pos_[1]][curr_pos_[0]] != GRID_FREE)
              grid_map_[curr_pos_[1]][curr_pos_[0]] = GRID_WALL;
            log_event("EXPLORE_UNKNOWN[P2]: arrival wall-guard — front=" +
                      std::to_string(front_dist_) +
                      " <= min_safe=" + std::to_string(min_safe_dist_) +
                      " at final (" + std::to_string(curr_pos_[0]) + "," +
                      std::to_string(curr_pos_[1]) +
                      ") -> GRID_WALL (phantom "
                      "suppressed)");
          } else if (grid_map_[curr_pos_[1]][curr_pos_[0]] != GRID_WALL) {
            grid_map_[curr_pos_[1]][curr_pos_[0]] = GRID_FREE;
          }
          commitPrevPos(); // keep prev_pos_ == curr_pos_ to prevent phantom on
                           // stop

          static const char *cellStr[] = {"UNKNOWN", "FREE", "WALL", "?"};
          if (is_final_wp2) {
            // Final destination — full stop and scan
            log_event("EXPLORE_UNKNOWN[P2]: ARRIVED final (" +
                      std::to_string(curr_pos_[0]) + "," +
                      std::to_string(curr_pos_[1]) + ") was=" +
                      std::string(old_cell >= 0 && old_cell <= 2
                                      ? cellStr[old_cell]
                                      : "?") +
                      " now=FREE  F=" + std::to_string(front_dist_) +
                      " L=" + std::to_string(left_dist_) +
                      " R=" + std::to_string(right_dist_));
            logNeighbourhood(curr_pos_[0], curr_pos_[1], "arrived-final");
            moveRobot(0.0, 0.0);
            resetEncoderBlock();
            heading_locked_ = false;
            explore_path_index_++;
            explore_phase_ = 1; // -> will see index>=size -> go to phase 3
          } else {
            // Intermediate waypoint reached.
            // Always stop, re-align with performImuTurn, reset encoder, then
            // drive the next block. This is the simple per-block
            // stop→align→move pattern — reliable regardless of direction
            // changes or drift.
            log_event("EXPLORE_UNKNOWN[P2]: PASSED wp (" +
                      std::to_string(curr_pos_[0]) + "," +
                      std::to_string(curr_pos_[1]) + ") was=" +
                      std::string(old_cell >= 0 && old_cell <= 2
                                      ? cellStr[old_cell]
                                      : "?") +
                      " now=FREE  from=(" + std::to_string(old_cx) + "," +
                      std::to_string(old_cy) + ") [STOP]");
            moveRobot(0.0, 0.0);
            // Snap reset — carry-forward is NOT used in explore because the
            // robot fully stops between blocks and coasts unpredictably during
            // the IMU stability wait. The phase-2 first-tick gate takes the
            // authoritative clean snapshot right before actual drive begins.
            resetEncoderBlock();
            heading_locked_ = false;
            explore_path_index_++;
            explore_phase_ = 1; // re-align before next block
          }
        }
        break;
      }

      if (explore_phase_ == 3) {
        // ---- Arrived — wait for scan, then mark cell and restart ----
        scan_wait_++;
        moveRobot(0.0, 0.0);
        if (scan_wait_ < wait_scan_ticks_)
          return;
        {
          std::ostringstream s;
          s << "EXPLORE_UNKNOWN[P3]: post-arrive scan at (" << curr_pos_[0]
            << "," << curr_pos_[1] << ")"
            << " F=" << std::fixed << std::setprecision(3) << front_dist_
            << " FL=" << front_left_dist_ << " FR=" << front_right_dist_
            << " L=" << left_dist_ << " R=" << right_dist_
            << " -> restart BFS (phase 0)";
          log_event(s.str());
        }
        logNeighbourhood(curr_pos_[0], curr_pos_[1], "P3-post-scan");
        markExploreNeighbours(); // mark adjacent cells as WALL/FREE from sensor
                                 // data
        explore_phase_ = 0;
      }
      break;
    }

    case MapperState::STOPPED:
      moveRobot(0.0, 0.0);
      break;
    }
  }

  // -----------------------------------------------------------------------
  // Explore logging helpers
  // -----------------------------------------------------------------------

  // Print a 5×5 neighbourhood around (cx,cy) with robot marked as 'R'.
  // tag appears in the header line for context.
  void logNeighbourhood(int cx, int cy, const std::string &tag) {
    int rows = (int)grid_map_.size();
    int cols = rows > 0 ? (int)grid_map_[0].size() : 0;
    std::ostringstream s;
    s << "EXPLORE_MAP[" << tag << "] centre=(" << cx << "," << cy << ") R=("
      << curr_pos_[0] << "," << curr_pos_[1] << "):\n";
    static const char cell_c[] = {'?', '.', '#'}; // UNKNOWN, FREE, WALL
    for (int dy = -2; dy <= 2; dy++) {
      int gy = cy + dy;
      s << "  ";
      for (int dx = -2; dx <= 2; dx++) {
        int gx = cx + dx;
        bool is_robot = (gx == curr_pos_[0] && gy == curr_pos_[1]);
        bool in_bounds = (gx >= 0 && gx < cols && gy >= 0 && gy < rows);
        char ch;
        if (is_robot)
          ch = 'R';
        else if (!in_bounds)
          ch = ' ';
        else {
          int v = grid_map_[gy][gx];
          ch = (v >= 0 && v <= 2) ? cell_c[v] : '?';
        }
        s << ch << ' ';
      }
      s << '\n';
    }
    log_event(s.str());
  }

  // -----------------------------------------------------------------------
  // BFS helpers for EXPLORE_UNKNOWN
  // -----------------------------------------------------------------------

  /**
   * Mark the 4-connected neighbours of curr_pos_ using current sensor data.
   * Called after arriving at an explore frontier cell and waiting for scan
   * settle. Uses heading (explore_target_yaw_) to map sensor readings to grid
   * directions.
   */
  void markExploreNeighbours() {
    int cx = curr_pos_[0], cy = curr_pos_[1];
    int rows = (int)grid_map_.size();
    int cols = rows > 0 ? (int)grid_map_[0].size() : 0;
    if (cx < 0 || cx >= cols || cy < 0 || cy >= rows)
      return;

    // Determine heading direction from explore_target_yaw_
    // Front/back/left/right sensor mapping depends on heading:
    //   East  (yaw≈0):    front=+x, left=−y(up), right=+y(down)
    //   West  (yaw≈π):    front=−x, left=+y(down), right=−y(up)
    //   North (yaw≈π/2):  front=−y(up), left=−x, right=+x
    //   South (yaw≈−π/2): front=+y(down), left=+x, right=−x
    struct DirMap {
      int fx, fy, lx, ly, rx, ry, bx, by;
    };
    DirMap dm;
    double yaw = explore_target_yaw_;
    // Map from explore_target_yaw_ (relative to initial_yaw_/step_down_yaw_) to
    // sensor->grid-cell offsets.  Grid axes:
    //   +x = forward (initial_yaw_), +y = step-down (step_down_yaw_)
    //
    // BUG FIX: The old hard-coded lookup table was only correct when
    // step_down_yaw_ == initial_yaw_ - pi/2 (CW sweep).  When the sweep is
    // CCW (step_down_yaw_ == initial_yaw_ + pi/2), the physical left/right
    // sensors map to OPPOSITE grid directions for the step-down and step-up
    // headings, causing walls to be marked on the wrong side.
    //
    // Fix: project the robot body-frame sensor axes onto the grid axes
    // using dot products.  For robot facing yaw=theta:
    //   forward ROS = (cos(theta), sin(theta))
    //   left    ROS = (-sin(theta), cos(theta))   [90 deg CCW]
    //   right   ROS = ( sin(theta), -cos(theta))  [90 deg CW]
    //
    // Grid axis unit vectors in ROS world:
    //   gx-hat = (cos(initial_yaw_),   sin(initial_yaw_))
    //   gy-hat = (cos(step_down_yaw_), sin(step_down_yaw_))
    //
    // Grid components of each sensor direction:
    //   fx = dot(forward, gx-hat) = cos(theta - initial_yaw_)
    //   fy = dot(forward, gy-hat) = cos(theta - step_down_yaw_)
    //   lx = dot(left,   gx-hat) = -sin(theta - initial_yaw_)
    //   ly = dot(left,   gy-hat) = -sin(theta - step_down_yaw_)
    //   rx = -lx, ry = -ly,  bx = -fx, by = -fy
    {
      double ai = normalizeAngle(yaw - initial_yaw_);
      // Grid +y axis = the direction of INCREASING y in the grid.
      //   sweep_vertical_dir_=+1 (CCW): step_down increases y → gy-hat =
      //   step_down_yaw_ sweep_vertical_dir_=-1 (CW):  step_down decreases y →
      //   gy-hat = step_up_yaw
      // This makes the mapping independent of spawn orientation and sweep
      // direction.
      double grid_pos_y_yaw = (sweep_vertical_dir_ > 0)
                                  ? step_down_yaw_
                                  : normalizeAngle(step_down_yaw_ + M_PI);
      double ad = normalizeAngle(yaw - grid_pos_y_yaw);
      // Round continuous projection to nearest grid integer (0 or +-1)
      auto rnd = [](double v) -> int {
        if (v > 0.5)
          return 1;
        if (v < -0.5)
          return -1;
        return 0;
      };
      dm.fx = rnd(std::cos(ai));
      dm.fy = rnd(std::cos(ad));
      dm.lx = rnd(-std::sin(ai));
      dm.ly = rnd(-std::sin(ad));
      dm.rx = rnd(std::sin(ai));
      dm.ry = rnd(std::sin(ad));
      dm.bx = -dm.fx;
      dm.by = -dm.fy;
    }
    // Sanity: forward must be a unit cardinal direction
    if (std::abs(dm.fx) + std::abs(dm.fy) != 1) {
      log_event("markExploreNeighbours: heading not cardinal (yaw=" +
                std::to_string(yaw) + ") - skipping");
      return;
    }

    {
      std::ostringstream s;
      s << "EXPLORE_MAP[markExploreNeighbours] heading_direction: " << dm.fx
        << ", " << dm.fy << ", " << dm.lx << ", " << dm.ly << ", " << dm.rx
        << ", " << dm.ry << ", " << dm.bx << ", " << dm.by;
      log_event(s.str());
    }

    double threshold = iterable_dist_find_space_;
    // wall_thr: a neighbour is WALL only if the sensor reads CLOSER than this.
    // free_thr: between wall_thr and free_thr it is marked FREE; beyond it is
    // left UNKNOWN (a frontier to drive into later).
    auto markCell = [&](int nx, int ny, double dist, double wall_thr,
                        double free_thr) {
      if (nx < 0 || nx >= cols || ny < 0 || ny >= rows)
        return;
      if (grid_map_[ny][nx] != GRID_UNKNOWN)
        return; // only touch UNKNOWN
      if (dist < wall_thr) {
        grid_map_[ny][nx] = GRID_WALL;
        log_event("markExploreNeighbours: WALL at (" + std::to_string(nx) +
                  "," + std::to_string(ny) + ") dist=" + std::to_string(dist));
      } else if (dist < free_thr) {
        grid_map_[ny][nx] = GRID_FREE;
        log_event("markExploreNeighbours: FREE at (" + std::to_string(nx) +
                  "," + std::to_string(ny) + ") dist=" + std::to_string(dist));
      }
    };
    {
      std::ostringstream s;
      s << "EXPLORE_MAP[markExploreNeighbours] cx=" << cx << ", cy=" << cy
        << ", front_dist_=" << front_dist_ << ", left_dist_=" << left_dist_
        << ", right_dist_=" << right_dist_;
      log_event(s.str());
    }
    // ── FRONT: mark the cell directly ahead FREE only when the robot could
    // genuinely occupy it — i.e. it could drive ≥ (1-overshoot_tolerance) of a
    // block into it before the wall stops it (front clearance at the abort is
    // min_safe_dist_). This is the SAME "85%-into-the-cell" rule the sweep uses
    // for its boundary block (OVERSHOOT_TOLERANCE), so explore marks exactly the
    // cells a sweep would. Translating that rule to the front sensor:
    //   reachable  ⇔  front_dist_ ≥ oneblock_dist_m_ * (2 - overshoot_tolerance_)
    //   (one block to the cell centre + (1-tol) block of penetration). ≈0.555 m.
    // 2026-06-13c (first attempt) used front ≥ oneblock (0.30) which marked the
    // arm-top cell FREE even though the robot could only reach ~0.20 m clearance
    // (< min_safe) — an UNREACHABLE open cell the planner then retried 2-3×
    // before giving up (u_shape obs, 2026-06-13d). Below the reach threshold the
    // cell is treated as the boundary WALL (the robot can't centre there).
    double front_reach_free =
        oneblock_dist_m_ * (2.0 - overshoot_tolerance_);
    markCell(cx + dm.fx, cy + dm.fy, front_dist_, front_reach_free,
             1e9); // front: WALL if < reach threshold, else FREE
    markCell(cx + dm.lx, cy + dm.ly, left_dist_, threshold,
             free_max_side_dist_); // left
    markCell(cx + dm.rx, cy + dm.ry, right_dist_, threshold,
             free_max_side_dist_); // right
    markCell(cx + dm.bx, cy + dm.by, min_safe_dist_ + 0.01, threshold,
             free_max_side_dist_); // back: always near wall (just came from
                                   // there) - mark as wall if unknown
  }

  // Returns {x, y} of the nearest UNKNOWN cell that is adjacent (4-dir) to at
  // least one FREE cell and reachable from curr_pos_ via FREE cells.
  // Returns {-1,-1} if no such cell exists.
  std::vector<int> findNearestFrontierCell() {
    int sx = curr_pos_[0], sy = curr_pos_[1];
    int rows = (int)grid_map_.size();
    int cols = rows > 0 ? (int)grid_map_[0].size() : 0;
    if (rows == 0 || cols == 0)
      return {-1, -1};

    // BFS over FREE cells; track best frontier by Manhattan distance.
    // 1D flat visited buffer to eliminate per-row vector allocations
    std::vector<uint8_t> visited(rows * cols, 0);
    std::queue<std::pair<int, int>> q;
    q.push({sx, sy});
    visited[sy * cols + sx] = 1;

    std::vector<int> best{-1, -1};
    int best_dist = INT_MAX;

    const int dx4[4] = {1, -1, 0, 0};
    const int dy4[4] = {0, 0, -1, 1};

    while (!q.empty()) {
      auto [cx, cy] = q.front();
      q.pop();
      // Check 4 neighbors for UNKNOWN frontier
      for (int d = 0; d < 4; d++) {
        int nx = cx + dx4[d], ny = cy + dy4[d];
        if (nx < 0 || nx >= cols || ny < 0 || ny >= rows)
          continue;
        int n_idx = ny * cols + nx;
        if (grid_map_[ny][nx] == GRID_UNKNOWN) {
          // Skip cells already used as a BFS target in this explore session
          if (explore_visited_cells_.count({nx, ny}))
            continue;
          int dist = std::abs(nx - sx) + std::abs(ny - sy);
          if (dist < best_dist) {
            best_dist = dist;
            best = {nx, ny};
          }
        } else if (grid_map_[ny][nx] == GRID_FREE && !visited[n_idx]) {
          visited[n_idx] = 1;
          q.push({nx, ny});
        }
      }
    }
    return best;
  }

  // 4-directional BFS path from (sx,sy) to (gx,gy) over FREE+UNKNOWN cells.
  // Returns list of {x,y} waypoints including start and goal.
  // UNKNOWN target is allowed so we can step into it.
  // Helper: choose +π or -π (offset by initial_yaw_) for "west" heading based
  // on which requires the smaller rotation from current_yaw_.
  double shortestWestYaw() {
    double west1 = normalizeAngle(M_PI + initial_yaw_);
    double west2 = normalizeAngle(-M_PI + initial_yaw_);
    double errP = std::fabs(normalizeAngle(west1 - current_yaw_));
    double errN = std::fabs(normalizeAngle(west2 - current_yaw_));
    return (errP <= errN) ? west1 : west2;
  }

  // Direction-weighted Dijkstra path from (sx,sy) to (gx,gy) over FREE+UNKNOWN
  // cells. Turn costs:  same direction = 0,  90° turn = 1,  180° turn = 2. A
  // path with fewer turns (= less time and less heading-error accumulation) is
  // preferred. The UNKNOWN target is allowed only as the goal cell.
  std::vector<std::vector<int>> dijkstraPath4Dir(int sx, int sy, int gx,
                                                 int gy) {
    int rows = (int)grid_map_.size();
    int cols = rows > 0 ? (int)grid_map_[0].size() : 0;
    if (rows == 0 || cols == 0)
      return {};
    if (sx == gx && sy == gy)
      return {{sx, sy}};

    // State: {cost, x, y, dir_idx}  dir_idx: 0=E,1=W,2=N,3=S (-1=start/any)
    // We store the best cost to reach (x,y) from direction dir_idx.
    const int NDIRS = 4;
    const int DX[4] = {1, -1, 0, 0};
    const int DY[4] = {0, 0, -1, 1};
    // Cost to turn from dir i to dir j.
    // Step cost is 1/cell, so 90°=3 means the car will drive straight for up
    // to 3 extra blocks before accepting a side detour. 180°=6.
    auto turnCost = [](int from, int to) -> int {
      if (from < 0)
        return 0; // start: no turn cost
      if (from == to)
        return 0;
      bool opposite = (from == 0 && to == 1) || (from == 1 && to == 0) ||
                      (from == 2 && to == 3) || (from == 3 && to == 2);
      return opposite ? 6 : 3;
    };

    // parent[y][x][dir] = {px, py, pdir} for path reconstruction
    struct State {
      int x, y, dir;
    };
    // 1D flat buffers to eliminate thousands of 3D nested vector heap allocations
    auto s_idx = [=](int y, int x, int d) { return (y * cols + x) * NDIRS + d; };
    std::vector<int> dist(rows * cols * NDIRS, INT_MAX);
    std::vector<State> parent(rows * cols * NDIRS, {-1, -1, -1});

    // Min-heap: {cost, x, y, dir}
    using Entry = std::tuple<int, int, int, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pq;

    // Start: push all 4 directions with cost 0 (we don't know initial
    // direction) Use dir=-1 sentinel to seed all 4 with cost 0 Instead, push a
    // virtual start that expands to all 4 with turn_cost from
    // explore_target_yaw_ direction Determine current direction index from
    // explore_target_yaw_ (if no info, treat all as cost 0)
    int start_dir = -1;
    if (std::fabs(normalizeAngle(explore_target_yaw_ - 0)) < 0.1)
      start_dir = 0; // E
    else if (std::fabs(normalizeAngle(explore_target_yaw_ - M_PI)) < 0.1 ||
             std::fabs(normalizeAngle(explore_target_yaw_ + M_PI)) < 0.1)
      start_dir = 1; // W
    else if (std::fabs(normalizeAngle(explore_target_yaw_ - M_PI_2)) < 0.1)
      start_dir = 2; // N
    else if (std::fabs(normalizeAngle(explore_target_yaw_ + M_PI_2)) < 0.1)
      start_dir = 3; // S

    for (int d = 0; d < NDIRS; d++) {
      int cost = (start_dir < 0) ? 0 : turnCost(start_dir, d);
      dist[s_idx(sy, sx, d)] = cost;
      pq.push({cost, sx, sy, d});
    }

    int found_x = -1, found_y = -1, found_dir = -1;
    while (!pq.empty()) {
      auto [c, cx, cy, cd] = pq.top();
      pq.pop();
      if (c > dist[s_idx(cy, cx, cd)])
        continue; // stale
      if (cx == gx && cy == gy) {
        found_x = cx;
        found_y = cy;
        found_dir = cd;
        break;
      }
      for (int nd = 0; nd < NDIRS; nd++) {
        int nx = cx + DX[nd], ny = cy + DY[nd];
        if (nx < 0 || nx >= cols || ny < 0 || ny >= rows)
          continue;
        bool is_goal = (nx == gx && ny == gy);
        if (grid_map_[ny][nx] == GRID_WALL)
          continue;
        if (grid_map_[ny][nx] == GRID_UNKNOWN && !is_goal)
          continue;
        int tc = turnCost(cd, nd);
        int nc = c + 1 + tc; // 1 per step + turn penalty
        int next_idx = s_idx(ny, nx, nd);
        if (nc < dist[next_idx]) {
          dist[next_idx] = nc;
          parent[next_idx] = {cx, cy, cd};
          pq.push({nc, nx, ny, nd});
        }
      }
    }
    if (found_x < 0)
      return {};

    // Reconstruct
    std::vector<std::vector<int>> path;
    int rx = found_x, ry = found_y, rd = found_dir;
    while (rx >= 0) {
      path.push_back({rx, ry});
      State p = parent[s_idx(ry, rx, rd)];
      if (p.x < 0)
        break;
      rx = p.x;
      ry = p.y;
      rd = p.dir;
    }
    std::reverse(path.begin(), path.end());
    return path;
  }

  // Legacy BFS (kept for reference — replaced by dijkstraPath4Dir in explore)
  std::vector<std::vector<int>> bfsPath4Dir(int sx, int sy, int gx, int gy) {
    int rows = (int)grid_map_.size();
    int cols = rows > 0 ? (int)grid_map_[0].size() : 0;
    if (rows == 0 || cols == 0)
      return {};
    if (sx == gx && sy == gy)
      return {{sx, sy}};

    struct Cell {
      int x, y, parent;
    };
    std::vector<Cell> cells;
    cells.reserve(rows * cols / 4);
    std::vector<int> idx(rows * cols, -1);

    cells.push_back({sx, sy, -1});
    idx[sy * cols + sx] = 0;
    std::queue<int> q;
    q.push(0);

    const int dx4[4] = {1, -1, 0, 0};
    const int dy4[4] = {0, 0, -1, 1};

    int found = -1;
    while (!q.empty() && found < 0) {
      int ci = q.front();
      q.pop();
      int cx = cells[ci].x, cy = cells[ci].y;
      for (int d = 0; d < 4; d++) {
        int nx = cx + dx4[d], ny = cy + dy4[d];
        if (nx < 0 || nx >= cols || ny < 0 || ny >= rows)
          continue;
        int n_idx = ny * cols + nx;
        if (idx[n_idx] >= 0)
          continue;
        // Allow walking over FREE cells; allow stepping INTO UNKNOWN only at
        // goal
        bool is_goal = (nx == gx && ny == gy);
        if (grid_map_[ny][nx] == GRID_WALL)
          continue;
        if (grid_map_[ny][nx] == GRID_UNKNOWN && !is_goal)
          continue;
        idx[n_idx] = (int)cells.size();
        cells.push_back({nx, ny, ci});
        if (is_goal) {
          found = (int)cells.size() - 1;
          break;
        }
        q.push(idx[n_idx]);
      }
    }
    if (found < 0)
      return {};

    // Reconstruct
    std::vector<std::vector<int>> path;
    for (int i = found; i >= 0; i = cells[i].parent)
      path.push_back({cells[i].x, cells[i].y});
    std::reverse(path.begin(), path.end());
    return path;
  }

  // Mark all UNKNOWN cells adjacent to FREE cells (but unreachable) as WALL.
  void markUnreachableUnknowns() {
    int rows = (int)grid_map_.size();
    int cols = rows > 0 ? (int)grid_map_[0].size() : 0;
    const int dx4[4] = {1, -1, 0, 0};
    const int dy4[4] = {0, 0, -1, 1};
    int count = 0;
    for (int r = 0; r < rows; r++) {
      for (int c = 0; c < cols; c++) {
        if (grid_map_[r][c] != GRID_UNKNOWN)
          continue;
        // Check if adjacent to FREE — if so, it's a frontier we couldn't reach
        for (int d = 0; d < 4; d++) {
          int nc = c + dx4[d], nr = r + dy4[d];
          if (nc < 0 || nc >= cols || nr < 0 || nr >= rows)
            continue;
          if (grid_map_[nr][nc] == GRID_FREE) {
            grid_map_[r][c] = GRID_WALL;
            count++;
            break;
          }
        }
      }
    }
    log_event("markUnreachableUnknowns: marked " + std::to_string(count) +
              " cells as WALL");
  }

  // -----------------------------------------------------------------------
  // IMU Turn helpers
  // -----------------------------------------------------------------------
  //   double error = normalizeAngle(target - current_yaw_);
  //   if (std::fabs(error) < YAW_TOLERANCE) {
  //     moveRobot(0.0, 0.0);
  //     std::ostringstream s; s << "performImuTurn: reached target yaw=" <<
  //     target << " current_yaw=" << current_yaw_; log_event(s.str()); return
  //     true;
  //   }
  //   double sign = (error > 0) ? 1.0 : -1.0;
  //   double turn_cmd = sign * 0.8;
  //   std::ostringstream s; s << "performImuTurn: turning with cmd=" <<
  //   turn_cmd << " error=" << error; log_event(s.str()); moveRobot(0.0,
  //   turn_cmd); return false;
  // }

  // -----------------------------------------------------------------------
  // IMU Turn helpers
  // -----------------------------------------------------------------------

  // Constant-speed turn (original fallback — always 0.2 rad/s).
  bool performImuTurnConstant(double target) {
    double error = normalizeAngle(target - current_yaw_);
    // Single exit threshold — no 2× deadband to avoid locking in with residual
    // error.
    if (std::fabs(error) < yaw_tolerance_) {
      moveRobot(0.0, 0.0);
      turn_complete_ = true;
      std::ostringstream s;
      s << "performImuTurn(const): reached target yaw=" << target
        << " current=" << current_yaw_;
      log_event(s.str());
      return true;
    }
    turn_complete_ = false;
    double sign = (error > 0) ? 1.0 : -1.0;
    double turn_cmd =
        std::max(std::fabs(error) * 0.1, 0.2) * sign; // always ~0.2 in practice
    std::ostringstream s;
    s << "performImuTurn(const): cmd=" << turn_cmd << " error=" << error;
    log_event(s.str());
    moveRobot(0.0, turn_cmd);
    return false;
  }

  // Proportional + creep turn (3-zone controller) with stability confirmation:
  //
  //   Zone 1: |err| > creep_zone  -> full P-control (clamped 0..turn_max_vel)
  //   Zone 2: |err| <= creep_zone -> fixed slow crawl (turn_creep_vel_)
  //   Zone 3: |err| < yaw_tolerance AND stable for turn_stable_ticks_ -> done
  //
  // Key improvements vs the original:
  //   1. turn_creep_zone_ = 0.05 rad (down from 0.15). The creep zone was
  //      too wide — 0.15 rad at 0.05 rad/s = 3 seconds of crawling. At
  //      0.05 rad the creep phase lasts ~400ms which is sufficient.
  //   2. turn_creep_vel_ = 0.12 rad/s (up from 0.05). Faster creep reduces
  //      settle time while still below the overshoot threshold.
  //   3. Stability counter (turn_stable_count_): the turn only exits after
  //      turn_stable_ticks_ consecutive ticks within yaw_tolerance_. This
  //      prevents the "done on tick N, angular momentum drifts yaw back out
  //      on tick N+1" bounce that caused the block-to-block re-alignment
  //      stall in Gazebo simulation (physics angular velocity takes 1-3 ticks
  //      to decay after the motor command goes to zero).
  bool performImuTurnProportional(double target) {
    if (turn_complete_) {
      moveRobot(0.0, 0.0);
      return true;
    }

    /* Auto-detect new turn target */
    if (std::fabs(normalizeAngle(target - last_sim_turn_target_)) > 0.01) {
      last_sim_turn_target_ = target;
      turn_stable_count_ = 0;
      turn_overshot_ = false;
      const double init_err = normalizeAngle(target - current_yaw_);
      turn_initial_dir_ = (init_err > 0) ? 1 : -1;
      turn_last_cmd_ = 0.0;
    }

    double error = normalizeAngle(target - current_yaw_);
    if (std::fabs(error) < yaw_tolerance_) {
      turn_stable_count_++;
      moveRobot(0.0, 0.0); // stop spinning — let physics settle
      turn_last_cmd_ = 0.0;
      std::ostringstream s;
      s << "performImuTurn(prop): near-target yaw=" << target
        << " current=" << current_yaw_ << " stable=" << turn_stable_count_
        << "/" << turn_stable_ticks_;
      log_event(s.str());
      if (turn_stable_count_ >= turn_stable_ticks_) {
        turn_stable_count_ = 0;
        turn_complete_ = true;
        turn_overshot_ = false;
        turn_initial_dir_ = 0;
        log_event("performImuTurn(prop): CONFIRMED stable — turn done");
        return true;
      }
      return false;
    }
    turn_stable_count_ = 0;
    double sign = (error > 0) ? 1.0 : -1.0;

    /* Detect overshoot: error sign opposes initial turn direction */
    if (turn_initial_dir_ != 0 && ((turn_initial_dir_ > 0 && error < 0) || (turn_initial_dir_ < 0 && error > 0))) {
      turn_overshot_ = true;
    }

    /* Dynamic brake on direction reversal */
    if (turn_last_cmd_ != 0.0 && ((turn_last_cmd_ > 0 && sign < 0) || (turn_last_cmd_ < 0 && sign > 0))) {
      moveRobot(0.0, 0.0);
      turn_last_cmd_ = 0.0;
      return false;
    }

    /* Overshoot recovery provision */
    const double overshoot_recovery_zone = std::max(turn_creep_zone_, 0.35);
    const bool in_creep = (std::fabs(error) <= turn_creep_zone_) ||
                          (turn_overshot_ && std::fabs(error) <= overshoot_recovery_zone);

    double turn_cmd;
    if (in_creep) {
      turn_cmd = turn_creep_vel_ * sign;
    } else {
      double raw_cmd = std::fabs(error) * turn_kp_;
      turn_cmd = std::min(raw_cmd, turn_max_vel_) * sign;
    }
    turn_last_cmd_ = turn_cmd;
    std::ostringstream s;
    s << "performImuTurn(prop): cmd=" << turn_cmd << " error=" << error << " overshot=" << turn_overshot_;
    log_event(s.str());
    moveRobot(0.0, turn_cmd);
    return false;
  }

  // Dispatcher — USE_PROPORTIONAL_TURN selects the active implementation.
  bool performImuTurn(double target) {
    if (use_proportional_turn_)
      return performImuTurnProportional(target);
    return performImuTurnConstant(target);
  }

  void performImuCorrection(double target) {
    double error = normalizeAngle(target - current_yaw_);
    moveRobot(speed_, error * 4.0);
    std::ostringstream s;
    s << "performImuCorrection: target=" << target << " error=" << error;
    log_event(s.str());
  }

  double normalizeAngle(double a) {
    double ang = a;
    while (ang > M_PI)
      ang -= 2.0 * M_PI;
    while (ang < -M_PI)
      ang += 2.0 * M_PI;
    return ang;
  }

  double normalizeTarget(double yaw) {
    while (yaw > M_PI)
      yaw -= 2 * M_PI;
    while (yaw < -M_PI)
      yaw += 2 * M_PI;
    return yaw;
  }

  // ---------------------------
  // Command file polling (for web dashboard control)
  // ---------------------------
  void readMapperCommandJson() {
    const std::string cmd_file = "mapper_command.json";
    std::ifstream f(cmd_file);
    if (!f.is_open())
      return;

    std::string content((std::istreambuf_iterator<char>(f)),
                        std::istreambuf_iterator<char>());
    f.close();

    // Delete file immediately so the command isn't replayed on next tick
    std::remove(cmd_file.c_str());

    // Parse action (minimal, no external JSON lib)
    auto extract = [&](const std::string &key) -> std::string {
      auto pos = content.find("\"" + key + "\"");
      if (pos == std::string::npos)
        return "";
      pos = content.find(":", pos);
      if (pos == std::string::npos)
        return "";
      pos = content.find("\"", pos);
      if (pos == std::string::npos)
        return "";
      auto end = content.find("\"", pos + 1);
      if (end == std::string::npos)
        return "";
      return content.substr(pos + 1, end - pos - 1);
    };

    std::string action = extract("action");

    if (action == "start") {
      if (!active_) {
        startMapping();
        RCLCPP_INFO(this->get_logger(), "Dashboard command: startMapping");
        log_event("Dashboard command: startMapping");
      }
    } else if (action == "stop") {
      if (active_) {
        stopMapping();
        RCLCPP_INFO(this->get_logger(), "Dashboard command: stopMapping");
        log_event("Dashboard command: stopMapping");
      }
    }
  }

  void onTimer() {
    // Poll commands (always, even when idle, so 'start' is picked up)
    static int cmd_tick_count = 0;
    if (++cmd_tick_count >= 5) {
      readMapperCommandJson();
      cmd_tick_count = 0;
    }

    // Always write status JSON so dashboard can detect liveness even when idle
    static int status_write_counter = 0;
    if (++status_write_counter >= 10) {
      writeMapperStatusJson();
      status_write_counter = 0;
    }

    if (!active_)
      return;
    stateMachineStep();
    static int map_print_counter = 0;
    if (++map_print_counter >= 1200) {
      printMapToConsole();
      map_print_counter = 0;
    }
  }

private:
  // === parameters / tuning (all loaded from params.yaml) ===
  double speed_;
  double min_safe_dist_;
  double min_safe_dist_side_;
  double min_safe_dist_front_;
  double iterable_dist_;
  double iterable_dist_find_space_;
  double reentry_hysteresis_; // extra margin above iterable_dist_ to confirm
                              // re-entry
  double yaw_tolerance_;      // radians — heading dead-band before locking
  double corner_front_block_max_ =
      1.0; // Issue-1: a diagonal corner only stops the sweep when front_dist is
           // within this reach; beyond it, the diagonal hit is a side edge to
           // pass. Set huge (99) to restore old always-stop corner behavior.
  bool explore_pose_anchored_ =
      true; // Issue (u_shape 2026-06-13b): gate EXPLORE_UNKNOWN forward blocks
            // on absolute-pose progress toward the target cell's ideal centre
            // (lattice-locked, like MOVE_FORWARD) instead of the raw encoder
            // gate that discarded post-stop coast → ~0.35 m/cell overtravel.
            // false = legacy raw-encoder gate.
  int wait_scan_ticks_;
  int side_confirm_ticks_;
  int obstacle_confirm_ticks_;
  double
      overshoot_tolerance_; // 0.0=off; e.g. 0.20 = round up if ≥80% of a block
  double overshoot_ignore_ratio_ =
      0.10; // if carry < this fraction of oneblock, discard it
  double reverse_brake_margin_m_ =
      0.025; // pre-stop margin: absorbs motor coast + odom latency (reverse)
  double forward_brake_margin_m_ =
      0.010; // pre-stop margin: fire block commit early to absorb forward coast
  double realign_yaw_threshold_rad_ =
      4.0 * M_PI / 180.0; // re-align between blocks ONLY if heading drift
                          // exceeds this — keeps physical pitch ≈ oneblock
  bool pose_anchored_blocks_ =
      true; // gate each block on absolute-pose lattice progress (absorbs turn
            // drift) instead of the per-block encoder; false = old enc gate
  double pose_gate_enc_safety_ =
      1.5; // raw-wheel-distance cap (× oneblock) that force-commits a block so
           // a misbehaving pose projection can never drive the robot away
  bool lock_perp_axis_ =
      true; // on each commit, hold the axis the current sweep state does NOT
            // drive (kills lateral shear + RE_ENTRY row-jumps). Each state owns
            // one axis; the perpendicular is locked to its prior cell.
  double last_commit_pose_x_ = 0.0, last_commit_pose_y_ = 0.0;
  bool last_commit_pose_valid_ = false; // ref pose at the last committed cell
  double parallel_extra_margin_;
  double free_max_side_dist_; // max side-dist to write FREE in
                              // markParallelWalls (FS-1 fix)
  double wall_near_dist_;
  double turn_front_margin_;
  double heading_correction_kp_;
  double heading_max_correction_; // rad/s clamp on inline forward correction
  bool use_proportional_turn_;
  double turn_kp_;
  double turn_max_vel_;
  double
      turn_creep_zone_; // |err| threshold below which we switch to creep speed
  int turn_initial_dir_ = 0;
  bool turn_overshot_ = false;
  double turn_last_cmd_ = 0.0;
  double last_sim_turn_target_ = 0.0;
  double turn_creep_vel_; // fixed angular velocity for creep zone (no min-vel
                          // floor)
  int turn_stable_count_; // consecutive ticks within yaw_tolerance_ (current)
  int turn_stable_ticks_; // required consecutive ticks before turn declared
                          // done
  int mapsize_;
  int ref_offset_;
  bool explore_unknown_enabled_; // param: whether to run EXPLORE_UNKNOWN at end
                                 // of sweep

  // === robot sensors & state ===
  double current_dist_; // meters
  double current_yaw_;
  double last_logged_yaw_;
  double target_yaw_;
  double heading_lock_yaw_ = 0.0;
  bool heading_locked_ = false;

  // === mapping data ===
  std::vector<std::vector<int>> grid_map_;
  std::vector<int> curr_pos_{0, 0};
  std::vector<int> prev_pos_{0, 0};

  // === scan de-noised values ===
  double front_dist_;
  double left_dist_;
  double right_dist_;
  double front_left_dist_;
  double front_right_dist_;

  // directions & FSM
  int direction_;
  int prev_direction_;
  MapperState state_;
  MapperState prev_state_;
  bool active_;
  bool re_entry = false;
  bool re_entry_recovery = false;
  int sweep_vertical_dir_ = 1; // +1=south/down, -1=north/up (set at startup)

  // counters
  // ticks_ kept only for servo/scan timing (not block movement — encoder
  // handles that)
  int ticks_;
  int blocks_moved_;
  int row_start_x_ = -1;
  int row_start_y_ = -1;
  int backtracked_blocks_;
  int recovery_blocks_;
  float dist_check_;
  int side_clear_count_;
  int obstacle_confirm_count_;

  // ---------------------------
  // Non-blocking movement scheduling for FIND_SPACE
  // ---------------------------
  int find_move_ticks_remaining_; // remaining timer ticks to execute a
                                  // scheduled move
  bool find_backtracking_mode_;   // true==this scheduled move is a single-block
                                  // backtrack
  int scan_wait_ = 0;
  bool previous_iter_find_space = false;
  bool enc_reset_done_ = false; // one-shot guard: encoder reset fires at most
                                // once per phase

  // enc_row_carry_: partial block distance travelled at end of previous row.
  // When a row ends mid-block (obstacle hit before completing a full grid
  // cell), this stores how far was already covered. Applied once to
  // enc_block_target_ at the start of the next row ONLY IF the new row
  // direction matches enc_row_carry_direction_ (user proposal: opposite
  // direction → discard, same direction → subtract from first block target).
  double enc_row_carry_ = 0.0;
  int enc_row_carry_direction_ =
      -1; // DIR_RIGHT/DIR_LEFT that produced the carry (-1=invalid)

  // enc_down_carry_: partial block distance travelled during interrupted
  // MOVE_DOWN. Applied to enc_block_target_ when MOVE_DOWN resumes after
  // FIND_SPACE.
  double enc_down_carry_ = 0.0;

  // Reverse movement state (encoder-distance-based, RTF-independent).
  // When reverse_active_ is true, the robot drives backward until enc_dist_
  // reaches (reverse_dist_m_ - reverse_brake_margin_m_). The margin absorbs
  // motor coast and odom latency so the final position is accurate.
  bool reverse_active_ = false;
  bool reverse_enc_armed_ = false;
  double reverse_dist_m_ = 0.0;
  double reverse_ref_x_ = 0.0; // position snapshot for axis projection
  double reverse_ref_y_ = 0.0;
  double reverse_ref_yaw_ = 0.0; // heading snapshot for axis projection
  double reverse_front_dist_start_ = 0.0;

  // enc_block_target_: distance threshold for the NEXT (first) block.
  // Normally equals oneblock_dist_m_. Reduced by carry for the first
  // block of a new row/direction to compensate for residual carry distance.
  // resetEncoderBlock() always resets this back to oneblock_dist_m_.
  double enc_block_target_ = 0.3; // initialised to YAML default; overwritten at
                                  // first resetEncoderBlock()
  // MOVE_DOWN skip-ahead guard threshold (blocks); see getAdaptiveMoveDownTarget.
  // Pure safety guard now (LATTICE_ALIGN handles the startup offset that used to
  // trip it); back to the original 0.50.
  double move_down_skip_ahead_block_ = 0.50;
  // LATTICE_ALIGN (Option A): one-time startup step-axis phase offset (blocks),
  // captured on the first forward commit and deducted on the first MOVE_DOWN so the
  // wall-referenced startup offset doesn't cause a spurious row skip.
  bool mapper_step_phase_set_ = false;
  bool mapper_first_movedown_done_ = false;
  double mapper_step_phase_o_ = 0.0;

  // Fix 1: NEXT_ROW sub-state phases
  int next_row_phase_ = 0; // 0=SAMPLE, 1=DECIDE, 2=TURN, 3=WAIT_SCAN, 4=COMMIT
  bool next_row_re_entry_ = false;

  // Fix 2: RE_ENTRY_RECOVERY sub-state phases
  int recovery_phase_ = 0; // 0=INIT, 1=TURN, 2=WAIT_SCAN, 3=MOVE

  // Fix 5: Heading turn deadband
  bool turn_complete_ = false;

  // Fix 3: Overshoot tolerance — now encoder-distance based, overshoot_ticks_
  // removed int overshoot_ticks_ = 0;  // (removed)

  // --- EXPLORE_UNKNOWN state variables ---
  std::vector<std::vector<int>> explore_path_; // planned path as list of {x,y}
  int explore_path_index_ = 0; // current waypoint index in explore_path_
  int explore_obs_confirm_ =
      0; // confirmation counter for explore obstacle detection
  std::set<std::pair<int, int>>
      explore_visited_cells_; // frontier cells already targeted in BFS

  // --- SENSOR_SNAPSHOT rate-limiting ---
  double snapshot_last_[5] = {-999.0, -999.0, -999.0, -999.0,
                              -999.0}; // F,FL,FR,L,R
  int snapshot_tick_ = 0; // tick counter; emit anyway every 20 ticks
  int explore_phase_ =
      0; // 0=plan, 1=turn, 11=turning, 12=scan_wait, 2=move, 3=arrived
  int explore_move_ticks_ = 0; // tick counter for one-block move in explore
  double explore_target_yaw_ = 0.0; // target heading for current explore move

  // === Orientation offset (set once in IDLE) ===
  double initial_yaw_ =
      0.0; // IMU yaw at startup — added to all hardcoded yaw targets
  bool initial_yaw_captured_ = false; // true after first IDLE tick
  double step_down_yaw_ =
      -M_PI_2; // perpendicular step direction, computed once in IDLE
  bool step_is_cw_ =
      true; // true: step is CW (right) of forward (original case)
            // false: step is CCW (left) of forward (sensors swap)

  // === Map expansion control ===
  bool smart_map_expand_ =
      false; // false=original 2x scheme, true=grow by map_grow_factor_
  double map_grow_factor_ =
      1.25; // factor for smart expansion (e.g. 1.25 = +25%); min 1.05

  // === Odometry-based encoder state ===
  double oneblock_dist_m_ = 0.30; // metres per grid block (from YAML)
  double wheel_radius_enc_ =
      0.05;                 // kept for YAML compat (not used in odom path)
  double enc_ref_x_ = 0.0;  // odom X position at start of current block
  double enc_ref_y_ = 0.0;  // odom Y position at start of current block
  double enc_last_x_ = 0.0; // latest odom X (updated every /odom message)
  double enc_last_y_ = 0.0; // latest odom Y
  double enc_dist_ = 0.0;   // Euclidean distance since last block start (m)
  bool enc_valid_ = false;  // true once first /odom message received

  // === Step-1 ESP32-portable continuous pose (additive — diagnostic only) ===
  // Integrated from a scalar Δdistance (encoder-equivalent) projected on the
  // IMU heading. See docs/08_REALWORLD_POSE_DESIGN.md. Used to distinguish the
  // two root-cause hypotheses (odom-observable turn motion vs unobservable skid
  // slip) by comparing the pose-derived cell against the counter cell and the
  // ultrasonic-derived position. Does NOT yet drive control flow.
  double pose_x_ = 0.0, pose_y_ = 0.0;             // integrated pose (m)
  bool pose_origin_set_ = false;                   // first /odom sample seen
  double pose_prev_ox_ = 0.0, pose_prev_oy_ = 0.0; // previous /odom sample
  double last_lin_cmd_ = 0.0; // sign of last commanded linear vel
  double pose_start_x_ = 0.0, pose_start_y_ = 0.0;      // pose at startMapping
  double odom_start_x_ = 0.0, odom_start_y_ = 0.0;      // raw odom at startup
  int pose_grid_origin_x_ = 0, pose_grid_origin_y_ = 0; // grid cell at start
  double us_south_ref_ =
      -1.0; // side(step-down) US reading captured at start (m)

  // Unified coast model: pose at the last committed block boundary, used to
  // measure the inter-block coast and carry it into the next block's target.
  double pose_last_block_end_x_ = 0.0, pose_last_block_end_y_ = 0.0;
  bool pose_block_end_valid_ = false; // false until the first block completes

  // ── Corner-align boot calibration (analytic, mirrors ultra_nav) ───────────
  bool mapper_corner_align_enable_ = true;
  bool mapper_corner_align_done_ = false;
  double mapper_corner_align_wall_conv_m_ = 0.35;  // cell-centre -> wall-face
  double mapper_corner_align_front_mount_m_ = 0.15; // front US mount x (URDF)
  int mapper_corner_align_settle_ticks_ = 8;
  double mapper_corner_detect_m_ = 0.60; // range below this when facing a dir ⇒
                                         // a wall forms part of the corner
  int mapper_corner_align_phase_ = 0;
  int mapper_corner_card_idx_ = 0;       // which cardinal we are probing (0..3)
  int mapper_corner_settle_count_ = 0;
  double mapper_corner_front_sum_ = 0.0;
  double mapper_corner_return_yaw_ = 0.0;
  struct MapperCornerMeas { int card; double fd; double px; double py; };
  std::vector<MapperCornerMeas> mapper_corner_meas_;

  // ── Run-time wall-snap (drift bounding, KNOWN walls only) ─────────────────
  bool mapper_wall_snap_enable_ = false;
  double mapper_wall_snap_k_ = 0.5;
  double mapper_wall_snap_min_m_ = 0.10;
  double mapper_wall_snap_max_m_ = 1.0;
  double mapper_wall_snap_gate_m_ = 0.5;
  double mapper_wall_snap_max_corr_cells_ = 0.5;
  bool mapper_wall_snap_front_ = false;
  double mapper_wall_snap_side_mount_m_ = 0.0;
  // Synthetic drift injection (sim-only wall-snap test harness): biases the
  // believed continuous pose (pose_x_/y_) so wall-snap has drift to remove.
  double drift_inject_m_per_m_ = 0.0;
  double drift_inject_dir_rad_ = 1.5707963; // RELATIVE to heading (+pi/2=body-left)
  double drift_inject_sigma_per_m_ = 0.0;   // random-walk lateral std-dev per m
  std::mt19937 drift_rng_{12345};           // fixed seed -> reproducible runs
  double pose_origin_raw_x_ = 0.0, pose_origin_raw_y_ = 0.0; // TRUE odom @ origin

  // ── Systematic-slip feed-forward (open-space, ported from nav) ─────────────
  bool mapper_slip_ff_enable_ = false;
  double mapper_slip_ff_k_ = 1.0;
  double mapper_slip_ewma_alpha_ = 0.3;
  int mapper_slip_min_samples_ = 4;
  double mapper_slip_max_per_m_ = 0.10;
  int mapper_slip_skip_after_turn_ = 1;
  double mapper_slip_bodyleft_per_m_ = 0.0;     // estimate
  int mapper_slip_samples_ = 0;                 // accepted per-block samples
  bool mapper_slip_cross_fired_ = false;        // a cross-track snap this commit
  int mapper_blocks_since_turn_ = 99;           // post-turn skid-window counter
  double mapper_last_commit_yaw_ = 0.0;         // drive heading at last commit
  // ── Monitored lock_perp_axis ──────────────────────────────────────────────
  bool mapper_lock_perp_monitor_enable_ = true;
  double mapper_lock_perp_budget_m_ = 0.15;
  bool mapper_last_perp_wall_seen_ = false;     // confirmed side wall this commit
  double mapper_last_perp_e_ = 0.0;             // believed-vs-wall perp err (m)

  // ROS communications
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr control_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_front_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_front_left_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_front_right_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_left_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_right_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  rclcpp::TimerBase::SharedPtr timer_;

  // Persistent debug log stream
  std::ofstream debug_log_;
}; // class UltraMapper
