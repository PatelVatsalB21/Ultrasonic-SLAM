// ultra_nav.hpp — Map-based navigation with 8-directional BFS pathfinding
// Loads grid map from ultra_mapper, plans shortest paths, follows them
// with dynamic obstacle avoidance, and provides JSON status/command I/O
// for a web dashboard.

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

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
#include <sstream>
#include <string>
#include <utility>
#include <vector>

// ============================================================
// Constants
// ============================================================

// ── Non-tuneable architectural constants (do not move to YAML) ──────────────
// Grid cell values (same as ultra_mapper)
constexpr int NAV_UNKNOWN = 0;
constexpr int NAV_FREE = 1;
constexpr int NAV_WALL = 2;
constexpr int NAV_PATH = 3; // For visualization only (in status JSON)

constexpr int NAV_TIMER_MS = 50; // 20 Hz timer period — must match build

// ────────────────────────────────────────────────────────────────────────────
// All tuneable constants below are loaded from nav_params.yaml at startup.
// Do NOT add new tuneable constexpr here — add them to nav_params.yaml instead.

// 8-directional movement
// Index:  0=E, 1=NE, 2=N, 3=NW, 4=W, 5=SW, 6=S, 7=SE
constexpr int NAV_NUM_DIRS = 8;
constexpr int NAV_DX[8] = {1, 1, 0, -1, -1, -1, 0, 1};
constexpr int NAV_DY[8] = {0, -1, -1, -1, 0, 1, 1, 1};

// Yaw for each direction (robot coordinate frame)
// E=0, NE=π/4, N=π/2, NW=3π/4, W=π, SW=-3π/4, S=-π/2, SE=-π/4
static const double NAV_DIR_YAW[8] = {
    0.0,  M_PI / 4.0,        M_PI / 2.0,  3.0 * M_PI / 4.0,
    M_PI, -3.0 * M_PI / 4.0, -M_PI / 2.0, -M_PI / 4.0};

static const char *NAV_DIR_NAME[8] = {"E", "NE", "N", "NW",
                                      "W", "SW", "S", "SE"};

// ============================================================
// Navigation FSM states
// ============================================================
enum class NavState {
  AWAITING_POSITION, // no car position — wait for user to set it
  IDLE,
  PLANNING,
  TURNING,
  MOVING,
  OBSTACLE_DETECTED,
  REPLANNING,
  ARRIVED,
  FULL_SCAN_PLANNING,
  RETURNING_TO_BASE, // return to last good scan pos when stuck
  STOPPED
};

// ============================================================
// Simple 2D point
// ============================================================
struct NavPoint {
  int x, y;
  bool operator==(const NavPoint &o) const { return x == o.x && y == o.y; }
  bool operator!=(const NavPoint &o) const { return !(*this == o); }
};

using namespace std::chrono_literals;

// ============================================================
// UltraNav class
// ============================================================
class UltraNav : public rclcpp::Node {
public:
  UltraNav()
      : Node("ultra_nav"), speed_(0.3), min_safe_dist_(0.20),
        min_safe_dist_side_(0.05), min_safe_dist_front_(0.25),
        oneblock_dist_m_straight_(0.50), oneblock_dist_m_diagonal_(0.707),
        overshoot_tolerance_(0.20), current_yaw_(0.0), last_logged_yaw_(NAN),
        target_yaw_(0.0), heading_lock_yaw_(0.0), heading_locked_(false),
        turn_complete_(false), front_dist_(10.0), front_left_dist_(10.0),
        front_right_dist_(10.0), left_dist_(10.0), right_dist_(10.0),
        state_(NavState::IDLE), prev_state_(NavState::IDLE), active_(false),
        position_set_(false), target_({-1, -1}), path_index_(0),
        is_diagonal_(false), nav_mode_("idle"), ticks_(0), blocks_moved_(0),
        obstacle_confirm_count_(0), status_tick_count_(0), cmd_tick_count_(0),
        scan_wait_(0) {
    // ── Motion control ─────────────────────────────────────────────────────
    this->declare_parameter("speed", 0.5);
    this->declare_parameter("min_safe_dist", 0.25);
    this->declare_parameter("min_safe_dist_side", 0.1);
    this->declare_parameter("min_safe_dist_front", 0.25);
    // Encoder-based block distances (straight = oneblock_dist_m, diagonal =
    // sqrt(2)*oneblock_dist_m)
    this->declare_parameter("oneblock_dist_m", 0.30);
    this->declare_parameter("overshoot_tolerance", 0.15);
    this->declare_parameter("overshoot_ignore_ratio", 0.05);

    speed_ = this->get_parameter("speed").as_double();
    min_safe_dist_ = this->get_parameter("min_safe_dist").as_double();
    min_safe_dist_side_ = this->get_parameter("min_safe_dist_side").as_double();
    min_safe_dist_front_ =
        this->get_parameter("min_safe_dist_front").as_double();
    oneblock_dist_m_straight_ =
        this->get_parameter("oneblock_dist_m").as_double();
    oneblock_dist_m_diagonal_ = oneblock_dist_m_straight_ * std::sqrt(2.0);
    overshoot_tolerance_ =
        this->get_parameter("overshoot_tolerance").as_double();
    overshoot_ignore_ratio_ =
        this->get_parameter("overshoot_ignore_ratio").as_double();

    // ── File paths ────────────────────────────────────────────────────────
    this->declare_parameter("map_file",
                            std::string("/home/v/ros2_ws/map_output.txt"));
    this->declare_parameter("status_file",
                            std::string("/home/v/ros2_ws/nav_status.json"));
    this->declare_parameter("command_file",
                            std::string("/home/v/ros2_ws/nav_command.json"));

    map_file_ = this->get_parameter("map_file").as_string();
    status_file_ = this->get_parameter("status_file").as_string();
    command_file_ = this->get_parameter("command_file").as_string();

    // ── Noise tolerance ───────────────────────────────────────────────────
    this->declare_parameter("noise_tolerance_blocks", 2);
    noise_tolerance_ = this->get_parameter("noise_tolerance_blocks").as_int();

    // ── IMU / heading ────────────────────────────────────────────────────
    this->declare_parameter("yaw_tolerance", 0.01);
    this->declare_parameter("imu_log_delta", 0.02);
    this->declare_parameter("heading_correction_kp", 1.2);
    this->declare_parameter("heading_max_correction", 0.08);
    this->declare_parameter("use_proportional_turn", true);
    this->declare_parameter("turn_kp", 1.2);
    this->declare_parameter("turn_max_vel", 1.0);
    this->declare_parameter("turn_min_vel", 0.10);
    this->declare_parameter("turn_creep_zone", 0.15);
    this->declare_parameter("turn_creep_vel", 0.05);

    yaw_tolerance_ = this->get_parameter("yaw_tolerance").as_double();
    imu_log_delta_ = this->get_parameter("imu_log_delta").as_double();
    heading_correction_kp_ =
        this->get_parameter("heading_correction_kp").as_double();
    heading_max_correction_ =
        this->get_parameter("heading_max_correction").as_double();
    use_proportional_turn_ =
        this->get_parameter("use_proportional_turn").as_bool();
    turn_kp_ = this->get_parameter("turn_kp").as_double();
    turn_max_vel_ = this->get_parameter("turn_max_vel").as_double();
    turn_min_vel_ = this->get_parameter("turn_min_vel").as_double();
    turn_creep_zone_ = this->get_parameter("turn_creep_zone").as_double();
    turn_creep_vel_ = this->get_parameter("turn_creep_vel").as_double();
    this->declare_parameter("turn_stable_ticks", 5);
    turn_stable_ticks_ = this->get_parameter("turn_stable_ticks").as_int();

    // ── Obstacle / scan timing ────────────────────────────────────────────
    this->declare_parameter("obstacle_confirm_ticks", 3);
    this->declare_parameter("scan_wait_ticks", 7);

    obstacle_confirm_ticks_ =
        this->get_parameter("obstacle_confirm_ticks").as_int();
    scan_wait_ticks_ = this->get_parameter("scan_wait_ticks").as_int();

    // ── Coasting (motor momentum after stop command) ──────────────────
    // forward_brake_margin_m: fires block commit this early (same semantics
    // as mapper). Replaces the old enable_coasting/coast_dist_m boolean.
    // reverse_brake_margin_m: stops reverse this early.
    // Both default to 0.010m (10mm) which suits Gazebo diff_drive at 0.5m/s.
    this->declare_parameter("forward_brake_margin_m", 0.0);
    this->declare_parameter("turn_timeout_ticks", 300); // ~15 sec at 20Hz

    forward_brake_margin_m_ =
        this->get_parameter("forward_brake_margin_m").as_double();
    turn_timeout_ticks_ = this->get_parameter("turn_timeout_ticks").as_int();

    // ── Pathfinding ───────────────────────────────────────────────────────
    this->declare_parameter("turn_penalty", 3.0);
    turn_penalty_ = this->get_parameter("turn_penalty").as_double();

    // ── Status / command polling ──────────────────────────────────────────
    this->declare_parameter("status_write_ticks", 4);
    this->declare_parameter("cmd_read_ticks", 4);

    status_write_ticks_ = this->get_parameter("status_write_ticks").as_int();
    cmd_read_ticks_ = this->get_parameter("cmd_read_ticks").as_int();

    // ---- Publishers ----
    cmd_vel_pub_ =
        this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    servo_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/servo_position_controller/commands", 10);
    nav_status_pub_ =
        this->create_publisher<std_msgs::msg::String>("/nav_status", 10);

    // ---- Subscribers ----
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();

    sub_front_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/us/front", qos,
        std::bind(&UltraNav::onFrontScan, this, std::placeholders::_1));
    sub_front_left_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/us/front_left", qos,
        std::bind(&UltraNav::onFrontLeftScan, this, std::placeholders::_1));
    sub_front_right_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/us/front_right", qos,
        std::bind(&UltraNav::onFrontRightScan, this, std::placeholders::_1));
    sub_left_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/us/left", qos,
        std::bind(&UltraNav::onLeftScan, this, std::placeholders::_1));
    sub_right_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/us/right", qos,
        std::bind(&UltraNav::onRightScan, this, std::placeholders::_1));
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "/imu", qos, std::bind(&UltraNav::onImu, this, std::placeholders::_1));

    // Odometry — encoder-based block distance tracking
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
        std::bind(&UltraNav::onOdom, this, std::placeholders::_1));

    // Control topics
    start_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/start_nav", 10,
        std::bind(&UltraNav::onStartNav, this, std::placeholders::_1));
    target_sub_ = this->create_subscription<std_msgs::msg::Int32MultiArray>(
        "/nav_target", 10,
        std::bind(&UltraNav::onNavTarget, this, std::placeholders::_1));

    // ---- Timer (50ms) ----
    timer_ = this->create_wall_timer(std::chrono::milliseconds(NAV_TIMER_MS),
                                     std::bind(&UltraNav::onTimer, this));

    // ---- Load map ----
    if (!loadMap(map_file_)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to load map from '%s'",
                   map_file_.c_str());
    } else {
      trimMap();
      RCLCPP_INFO(this->get_logger(),
                  "Map loaded: %dx%d (trimmed). Car at (%d,%d) position_set=%d",
                  map_cols_, map_rows_, car_pos_.x, car_pos_.y, position_set_);
      log_event("Map loaded: " + std::to_string(map_cols_) + "x" +
                std::to_string(map_rows_) + " car_pos=(" +
                std::to_string(car_pos_.x) + "," + std::to_string(car_pos_.y) +
                ") position_set=" + std::to_string(position_set_));

      // Initialize visited grid (for full scan mode)
      visited_.assign(map_rows_, std::vector<bool>(map_cols_, false));

      // If no POS was in map file, require user to set position
      if (!position_set_) {
        state_ = NavState::AWAITING_POSITION;
        RCLCPP_WARN(
            this->get_logger(),
            "No POS found in map — waiting for user to set car position");
      }
    }

    // Servo forward
    publishServo(0.0);

    RCLCPP_INFO(this->get_logger(),
                "UltraNav initialized (encoder: straight=%.2fm, "
                "diagonal=%.2fm, tol=%.0f%%)",
                oneblock_dist_m_straight_, oneblock_dist_m_diagonal_,
                overshoot_tolerance_ * 100.0);
    log_event("UltraNav node initialized.");
  }

  ~UltraNav() { log_event("UltraNav shutting down."); }

private:
  // ============================================================
  // Logging
  // ============================================================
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
    std::ofstream f("ultra_nav_debug.log", std::ios::app);
    if (!f.is_open()) {
      static bool warned = false;
      if (!warned) {
        RCLCPP_ERROR(
            this->get_logger(),
            "CRITICAL: Could not open ultra_nav_debug.log for writing!");
        warned = true;
      }
      return;
    }
    f << now_str() << " | " << line << "\n";
    f.flush();
    f.close();
  }

  // ============================================================
  // Sensor callbacks
  // ============================================================
  double medianRange(const sensor_msgs::msg::LaserScan &scan) {
    std::vector<double> vals;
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
      std::sort(vals.begin(), vals.end());
      return vals[vals.size() / 2];
    }
    if (close_count > 0) {
      return 0.01; // sensor clipping into wall
    }
    return 10.0; // out of range
  }

  void onFrontScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    front_dist_ = medianRange(*msg);
    static double prev = 0;
    if (std::fabs(front_dist_ - prev) > 0.02) {
      log_event("Scan: front_dist=" + std::to_string(front_dist_));
      prev = front_dist_;
    }
  }
  void onFrontLeftScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    front_left_dist_ = medianRange(*msg);
    static double prev = 0;
    if (std::fabs(front_left_dist_ - prev) > 0.02) {
      log_event("Scan: front_left_dist=" + std::to_string(front_left_dist_));
      prev = front_left_dist_;
    }
  }
  void onFrontRightScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    front_right_dist_ = medianRange(*msg);
    static double prev = 0;
    if (std::fabs(front_right_dist_ - prev) > 0.02) {
      log_event("Scan: front_right_dist=" + std::to_string(front_right_dist_));
      prev = front_right_dist_;
    }
  }
  void onLeftScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    left_dist_ = medianRange(*msg);
    static double prev = 0;
    if (std::fabs(left_dist_ - prev) > 0.02) {
      log_event("Scan: left_dist=" + std::to_string(left_dist_));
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
      log_event("Scan: right_dist=" + std::to_string(right_dist_));
      prev = right_dist_;
    }
    // SENSOR_SNAPSHOT is emitted by onLeftScan; no duplicate needed here
  }

  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg) {
    tf2::Quaternion q(msg->orientation.x, msg->orientation.y,
                      msg->orientation.z, msg->orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    current_yaw_ = normalizeAngle(yaw);
    if (std::isnan(last_logged_yaw_) ||
        std::fabs(current_yaw_ - last_logged_yaw_) > imu_log_delta_) {
      log_event("IMU yaw update: yaw=" + std::to_string(current_yaw_));
      last_logged_yaw_ = current_yaw_;
    }
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    double x = msg->pose.pose.position.x;
    double y = msg->pose.pose.position.y;
    enc_last_x_ = x;
    enc_last_y_ = y;
    if (!enc_valid_) {
      enc_ref_x_ = x;
      enc_ref_y_ = y;
      enc_valid_ = true;
      enc_dist_ = 0.0;
      log_event("[ENC] /odom reference set at (" + std::to_string(x) + ", " +
                std::to_string(y) + ")");
      return;
    }
    double dx = x - enc_ref_x_;
    double dy = y - enc_ref_y_;
    enc_dist_ = std::sqrt(dx * dx + dy * dy);
  }

  // Reset the encoder distance accumulator at the start of each new block.
  // snap_to_current=true  → hard-snap ref to current position (clean start).
  // snap_to_current=false → advance ref by exactly the block-target along the
  //   traveled vector, preserving any overshoot into the next block counter.
  //   This is mapper-parity: coast after a gate-fire counts toward next block.
  void resetEncBlock(bool snap_to_current = true) {
    if (snap_to_current) {
      enc_ref_x_ = enc_last_x_;
      enc_ref_y_ = enc_last_y_;
      enc_dist_ = 0.0;
    } else {
      double dx = enc_last_x_ - enc_ref_x_;
      double dy = enc_last_y_ - enc_ref_y_;
      double dist = std::sqrt(dx * dx + dy * dy);
      double target =
          is_diagonal_ ? oneblock_dist_m_diagonal_ : oneblock_dist_m_straight_;
      if (dist >= target && dist > 0.0) {
        enc_ref_x_ += (dx / dist) * target;
        enc_ref_y_ += (dy / dist) * target;
        double ndx = enc_last_x_ - enc_ref_x_;
        double ndy = enc_last_y_ - enc_ref_y_;
        enc_dist_ = std::sqrt(ndx * ndx + ndy * ndy);
      } else {
        enc_ref_x_ = enc_last_x_;
        enc_ref_y_ = enc_last_y_;
        enc_dist_ = 0.0;
      }
    }
    log_event("[ENC] resetEncBlock(snap=" + std::to_string(snap_to_current) +
              ") ref=(" + std::to_string(enc_ref_x_) + "," +
              std::to_string(enc_ref_y_) +
              ") enc_dist=" + std::to_string(enc_dist_));
  }

  // ============================================================
  // Control callbacks
  // ============================================================
  void onStartNav(const std_msgs::msg::Bool::SharedPtr msg) {
    if (msg->data) {
      if (!active_) {
        active_ = true;
        RCLCPP_INFO(this->get_logger(), "Navigation activated via /start_nav");
        log_event("Navigation ACTIVATED");
        // Don't change state - wait for target or full_scan command
      }
    } else {
      stopNavigation("Stopped via /start_nav");
    }
  }

  void onNavTarget(const std_msgs::msg::Int32MultiArray::SharedPtr msg) {
    if (msg->data.size() >= 2) {
      NavPoint t = {msg->data[0], msg->data[1]};
      RCLCPP_INFO(this->get_logger(), "Target received via topic: (%d,%d)", t.x,
                  t.y);
      setTarget(t);
    }
  }

  // ============================================================
  // Movement primitives (reused from ultra_mapper)
  // ============================================================
  void moveRobot(double lin, double ang) {
    geometry_msgs::msg::Twist t;
    t.linear.x = lin;
    t.angular.z = ang;
    cmd_vel_pub_->publish(t);
    std::ostringstream s;
    s << "Motion command: linear=" << lin << " angular=" << ang;
    log_event(s.str());
  }

  void publishServo(double rad) {
    std_msgs::msg::Float64MultiArray msg;
    msg.data.push_back(rad);
    servo_pub_->publish(msg);
  }

  double normalizeAngle(double a) {
    while (a > M_PI)
      a -= 2.0 * M_PI;
    while (a < -M_PI)
      a += 2.0 * M_PI;
    return a;
  }

  double normalizeTarget(double yaw) {
    while (yaw > M_PI)
      yaw -= 2 * M_PI;
    while (yaw < -M_PI)
      yaw += 2 * M_PI;
    return yaw;
  }

  // 3-zone proportional + creep turn controller (ported from ultra_mapper):
  //   Zone 1: |err| > creep_zone  -> full P-control (clamped 0..turn_max_vel)
  //   Zone 2: |err| <= creep_zone -> fixed slow crawl (turn_creep_vel_)
  //   Zone 3: |err| < yaw_tolerance -> stop, done
  // This eliminates the min_vel overshoot: in zone 1 the speed is
  // P-proportional (so naturally slows as we approach); once inside creep_zone
  // we crawl at a fixed very-low speed until within yaw_tolerance, then stop.
  // No min-vel floor in zone 2 prevents blasting past the target.
  // 3-zone proportional + creep turn controller with stability confirmation
  // (ported from ultra_mapper::performImuTurnProportional):
  //   Zone 1: |err| > creep_zone  → P-control clamped to turn_max_vel
  //   Zone 2: |err| <= creep_zone → fixed creep_vel (no min-vel overshoot)
  //   Zone 3: |err| < yaw_tolerance AND stable turn_stable_ticks_ ticks → done
  // Idempotent guard: once turn_complete_ is set, always returns true without
  //   resetting the stability counter — safe for scan-wait loop re-entry.
  bool performImuTurn(double target) {
    if (turn_complete_) {
      moveRobot(0.0, 0.0);
      return true;
    }
    double error = normalizeAngle(target - current_yaw_);
    // Zone 3: within tolerance — require turn_stable_ticks_ consecutive ticks
    if (std::fabs(error) < yaw_tolerance_) {
      turn_stable_count_++;
      moveRobot(0.0, 0.0);
      std::ostringstream s;
      s << "performImuTurn: near-target yaw=" << target
        << " current=" << current_yaw_ << " stable=" << turn_stable_count_
        << "/" << turn_stable_ticks_;
      log_event(s.str());
      if (turn_stable_count_ >= turn_stable_ticks_) {
        turn_stable_count_ = 0;
        turn_complete_ = true;
        log_event("performImuTurn: CONFIRMED stable — turn done");
        return true;
      }
      return false;
    }
    // Outside tolerance — reset stability counter and keep turning
    turn_stable_count_ = 0;
    double sign = (error > 0) ? 1.0 : -1.0;
    double turn_cmd;
    if (std::fabs(error) > turn_creep_zone_) {
      // Zone 1: fast P-control, clamped to [0, turn_max_vel]
      double raw_cmd = std::fabs(error) * turn_kp_;
      turn_cmd = std::min(raw_cmd, turn_max_vel_) * sign;
    } else {
      // Zone 2: creep at fixed low speed — narrow zone = short creep time
      turn_cmd = turn_creep_vel_ * sign;
    }
    std::ostringstream s;
    s << "performImuTurn: cmd=" << turn_cmd << " error=" << error;
    log_event(s.str());
    moveRobot(0.0, turn_cmd);
    return false;
  }

  // ============================================================
  // Map loading
  // ============================================================
  bool loadMap(const std::string &filename) {
    std::ifstream f(filename);
    if (!f.is_open()) {
      log_event("ERROR: Cannot open map file: " + filename);
      return false;
    }

    raw_map_.clear();
    std::string line;
    while (std::getline(f, line)) {
      if (line.empty())
        continue;

      // Skip any non-map lines (e.g. stale POS lines from old files)
      if (line.size() >= 3 && line[0] == 'P')
        continue;

      std::vector<int> row;
      std::istringstream ss(line);
      std::string token;
      while (ss >> token) {
        if (token == ".")
          row.push_back(NAV_FREE);
        else if (token == "#")
          row.push_back(NAV_WALL);
        else
          row.push_back(NAV_UNKNOWN); // "?" or anything else
      }
      if (!row.empty())
        raw_map_.push_back(row);
    }
    f.close();

    if (raw_map_.empty()) {
      log_event("ERROR: Map file is empty");
      return false;
    }

    log_event("Raw map loaded: " + std::to_string(raw_map_.size()) + " rows, " +
              std::to_string(raw_map_[0].size()) + " cols");
    return true;
  }

  void trimMap() {
    // Find bounding box of non-UNKNOWN cells
    int raw_rows = static_cast<int>(raw_map_.size());
    int raw_cols = static_cast<int>(raw_map_[0].size());

    int min_r = raw_rows, max_r = -1;
    int min_c = raw_cols, max_c = -1;

    for (int r = 0; r < raw_rows; r++) {
      for (int c = 0; c < static_cast<int>(raw_map_[r].size()); c++) {
        if (raw_map_[r][c] != NAV_UNKNOWN) {
          min_r = std::min(min_r, r);
          max_r = std::max(max_r, r);
          min_c = std::min(min_c, c);
          max_c = std::max(max_c, c);
        }
      }
    }

    if (max_r < 0) {
      // No non-unknown cells found — use raw map as-is
      grid_map_ = raw_map_;
      map_rows_ = raw_rows;
      map_cols_ = raw_cols;
      trim_offset_r_ = 0;
      trim_offset_c_ = 0;
      car_pos_ = {map_cols_ / 2, map_rows_ / 2};
      return;
    }

    trim_offset_r_ = min_r;
    trim_offset_c_ = min_c;
    map_rows_ = max_r - min_r + 1;
    map_cols_ = max_c - min_c + 1;

    grid_map_.assign(map_rows_, std::vector<int>(map_cols_, NAV_UNKNOWN));
    for (int r = 0; r < map_rows_; r++) {
      for (int c = 0; c < map_cols_; c++) {
        grid_map_[r][c] = raw_map_[r + min_r][c + min_c];
      }
    }

    // Always require user to set position via dashboard
    car_pos_ = {0, 0};
    position_set_ = false;
    log_event("Map trimmed — awaiting user to set car position");

    log_event("Trimmed map: rows=" + std::to_string(map_rows_) +
              " cols=" + std::to_string(map_cols_) + " offset=(" +
              std::to_string(trim_offset_c_) + "," +
              std::to_string(trim_offset_r_) + ")");
  }

  // ============================================================
  // Dijkstra Pathfinding (8-directional, turn-aware)
  // ============================================================
  struct DijkState {
    int x, y, dir; // dir = -1 means "no direction yet" (start)
    double cost;
    bool operator>(const DijkState &o) const { return cost > o.cost; }
  };

  std::vector<NavPoint> dijkstraPath(NavPoint start, NavPoint goal) {
    if (start == goal)
      return {start};

    // Validate bounds
    if (!inBounds(start) || !inBounds(goal))
      return {};
    if (grid_map_[goal.y][goal.x] == NAV_WALL)
      return {};

    // State: (x, y, dir) — 8 directions + arrival from any
    // dist[y][x][d] = best cost to reach (x,y) having arrived from direction d
    const int DIRS = NAV_NUM_DIRS;
    const double INF = 1e18;
    std::vector<std::vector<std::vector<double>>> dist(
        map_rows_, std::vector<std::vector<double>>(
                       map_cols_, std::vector<double>(DIRS, INF)));

    // Parent tracking: parent[y][x][d] = {px, py, pd}
    struct Parent {
      int x, y, d;
    };
    std::vector<std::vector<std::vector<Parent>>> parent(
        map_rows_, std::vector<std::vector<Parent>>(
                       map_cols_, std::vector<Parent>(DIRS, {-1, -1, -1})));

    std::priority_queue<DijkState, std::vector<DijkState>,
                        std::greater<DijkState>>
        pq;

    // Start: push all 8 directions from start (no turn cost for first move)
    for (int d = 0; d < DIRS; d++) {
      int nx = start.x + NAV_DX[d];
      int ny = start.y + NAV_DY[d];
      if (nx < 0 || nx >= map_cols_ || ny < 0 || ny >= map_rows_)
        continue;
      if (grid_map_[ny][nx] == NAV_WALL || grid_map_[ny][nx] == NAV_UNKNOWN)
        continue;
      // Corner-cutting check for diagonals
      if (NAV_DX[d] != 0 && NAV_DY[d] != 0) {
        if (grid_map_[start.y][start.x + NAV_DX[d]] == NAV_WALL ||
            grid_map_[start.y + NAV_DY[d]][start.x] == NAV_WALL)
          continue;
      }
      double move_cost = (NAV_DX[d] != 0 && NAV_DY[d] != 0) ? 1.414 : 1.0;
      if (move_cost < dist[ny][nx][d]) {
        dist[ny][nx][d] = move_cost;
        parent[ny][nx][d] = {start.x, start.y, d}; // came from start
        pq.push({nx, ny, d, move_cost});
      }
    }

    int found_dir = -1;
    while (!pq.empty()) {
      DijkState cur = pq.top();
      pq.pop();

      if (cur.x == goal.x && cur.y == goal.y) {
        found_dir = cur.dir;
        break;
      }

      if (cur.cost > dist[cur.y][cur.x][cur.dir])
        continue;

      for (int d = 0; d < DIRS; d++) {
        int nx = cur.x + NAV_DX[d];
        int ny = cur.y + NAV_DY[d];
        if (nx < 0 || nx >= map_cols_ || ny < 0 || ny >= map_rows_)
          continue;
        if (grid_map_[ny][nx] == NAV_WALL || grid_map_[ny][nx] == NAV_UNKNOWN)
          continue;
        // Corner-cutting check
        if (NAV_DX[d] != 0 && NAV_DY[d] != 0) {
          if (grid_map_[cur.y][cur.x + NAV_DX[d]] == NAV_WALL ||
              grid_map_[cur.y + NAV_DY[d]][cur.x] == NAV_WALL)
            continue;
        }

        double move_cost = (NAV_DX[d] != 0 && NAV_DY[d] != 0) ? 1.414 : 1.0;
        double turn_cost = (d != cur.dir) ? turn_penalty_ : 0.0;
        double new_cost = cur.cost + move_cost + turn_cost;

        if (new_cost < dist[ny][nx][d]) {
          dist[ny][nx][d] = new_cost;
          parent[ny][nx][d] = {cur.x, cur.y, cur.dir};
          pq.push({nx, ny, d, new_cost});
        }
      }
    }

    if (found_dir < 0)
      return {}; // no path

    // Reconstruct path
    std::vector<NavPoint> path;
    int cx = goal.x, cy = goal.y, cd = found_dir;
    while (!(cx == start.x && cy == start.y)) {
      path.push_back({cx, cy});
      Parent p = parent[cy][cx][cd];
      if (p.x < 0)
        return {}; // shouldn't happen
      cx = p.x;
      cy = p.y;
      cd = p.d;
    }
    path.push_back(start);
    std::reverse(path.begin(), path.end());

    return path;
  }

  bool inBounds(NavPoint p) {
    return p.x >= 0 && p.x < map_cols_ && p.y >= 0 && p.y < map_rows_;
  }

  // Generate all full-scan waypoints in lawn-mower order.
  // Alternates sweep direction based on where the last row ended,
  // ensuring straight-down transitions between rows (no diagonals).
  void generateScanWaypoints() {
    scan_waypoints_.clear();
    scan_wp_index_ = 0;

    // Bug 5 fix: split the car's start row into two sub-sweeps:
    //   LEFT  half: from car_pos_.x-1 down to col 0 (cells left of start)
    //   RIGHT half: from car_pos_.x+1 up to max col (cells right of start)
    // This ensures cells on BOTH sides of the starting position are visited.
    // The car's start cell itself is marked visited immediately and skipped.

    // --- Build row list (all free cells, sorted L→R) ---
    struct RowInfo {
      int row;
      std::vector<NavPoint> cells_lr; // left to right
    };
    std::vector<RowInfo> rows_with_cells;
    for (int r = 0; r < map_rows_; r++) {
      RowInfo ri;
      ri.row = r;
      for (int c = 0; c < map_cols_; c++) {
        if (grid_map_[r][c] == NAV_FREE)
          ri.cells_lr.push_back({c, r});
      }
      if (!ri.cells_lr.empty())
        rows_with_cells.push_back(ri);
    }
    if (rows_with_cells.empty())
      return;

    // Find the row index that contains scan_start_row_
    int start_idx = 0;
    for (int i = 0; i < (int)rows_with_cells.size(); i++) {
      if (rows_with_cells[i].row >= scan_start_row_) {
        start_idx = i;
        break;
      }
    }

    // --- Emit waypoints: start row first (split), then remaining rows ---
    // First row: emit RIGHT half first (mirror of where the car will move
    // first), then LEFT half in reverse order (moving back left from start
    // cell).
    bool first_row_sweep_right = true;
    if (!rows_with_cells[start_idx].cells_lr.empty()) {
      int leftmost = rows_with_cells[start_idx].cells_lr.front().x;
      int rightmost = rows_with_cells[start_idx].cells_lr.back().x;
      first_row_sweep_right =
          (car_pos_.x - leftmost) <= (rightmost - car_pos_.x);
    }

    auto &first_ri = rows_with_cells[start_idx];
    // Split: cells strictly to the RIGHT of car (or continuing right)
    std::vector<NavPoint> first_right, first_left;
    for (auto &p : first_ri.cells_lr) {
      if (p.x > car_pos_.x)
        first_right.push_back(p);
      else if (p.x < car_pos_.x)
        first_left.push_back(p); // already L→R
      // car_pos_.x itself is skipped (marked visited at start)
    }
    // Reverse left half so car sweeps back toward start from right
    std::reverse(first_left.begin(), first_left.end());

    if (first_row_sweep_right) {
      // Go right first, then come back left
      for (auto &p : first_right)
        scan_waypoints_.push_back(p);
      for (auto &p : first_left)
        scan_waypoints_.push_back(p);
    } else {
      // Go left first (in reverse), then right
      for (auto &p : first_left)
        scan_waypoints_.push_back(p);
      for (auto &p : first_right)
        scan_waypoints_.push_back(p);
    }

    // Remaining rows — nearest-row-first expansion (fixes wrong-distant-target
    // bug: the old wrap-around could jump from row 8 to row 1 before finishing
    // row 7, causing the car to plan a 17-step path across the room).
    // Strategy: build two queues — rows ABOVE start_idx (decreasing row index,
    // i.e., physically closer in the grid) and rows BELOW (increasing).  We
    // interleave them so we always visit the nearest unvisited rows first.
    std::vector<int> above_idxs; // rows with row < start_row, closest first
    std::vector<int> below_idxs; // rows with row > start_row, closest first
    for (int i = start_idx - 1; i >= 0; i--)
      above_idxs.push_back(i);
    for (int i = start_idx + 1; i < (int)rows_with_cells.size(); i++)
      below_idxs.push_back(i);

    // Interleave: pick whichever next row is physically closest to start_row
    size_t ai = 0, bi = 0;
    bool sweep_right = !first_row_sweep_right; // flip for next row
    while (ai < above_idxs.size() || bi < below_idxs.size()) {
      int chosen_idx = -1;
      if (ai < above_idxs.size() && bi < below_idxs.size()) {
        int dist_a =
            std::abs(rows_with_cells[above_idxs[ai]].row - scan_start_row_);
        int dist_b =
            std::abs(rows_with_cells[below_idxs[bi]].row - scan_start_row_);
        chosen_idx = (dist_a <= dist_b) ? above_idxs[ai++] : below_idxs[bi++];
      } else if (ai < above_idxs.size()) {
        chosen_idx = above_idxs[ai++];
      } else {
        chosen_idx = below_idxs[bi++];
      }
      auto &ri = rows_with_cells[chosen_idx];
      if (sweep_right) {
        for (auto &p : ri.cells_lr)
          scan_waypoints_.push_back(p);
      } else {
        for (auto it = ri.cells_lr.rbegin(); it != ri.cells_lr.rend(); ++it)
          scan_waypoints_.push_back(*it);
      }
      sweep_right = !sweep_right;
    }

    log_event("Generated " + std::to_string(scan_waypoints_.size()) +
              " scan waypoints starting from row " +
              std::to_string(scan_start_row_) + " (nearest-row-first order)");
  }

  // ============================================================
  // Direction / heading helpers
  // ============================================================
  int computeDirectionIndex(NavPoint from, NavPoint to) {
    int dx = to.x - from.x;
    int dy = to.y - from.y;
    // Clamp to -1/0/+1 (should already be, since BFS neighbors are 1 step
    // apart)
    if (dx > 0)
      dx = 1;
    else if (dx < 0)
      dx = -1;
    if (dy > 0)
      dy = 1;
    else if (dy < 0)
      dy = -1;

    for (int d = 0; d < NAV_NUM_DIRS; d++) {
      if (NAV_DX[d] == dx && NAV_DY[d] == dy)
        return d;
    }
    return 0; // fallback to East
  }

  double computeHeading(NavPoint from, NavPoint to) {
    int d = computeDirectionIndex(from, to);
    return normalizeTarget(map_zero_yaw_ + NAV_DIR_YAW[d]);
  }

  bool isDiagonalMove(NavPoint from, NavPoint to) {
    int dx = std::abs(to.x - from.x);
    int dy = std::abs(to.y - from.y);
    return (dx == 1 && dy == 1);
  }

  // ============================================================
  // Navigation control
  // ============================================================
  void setTarget(NavPoint t) {
    if (!position_set_) {
      RCLCPP_WARN(this->get_logger(), "Cannot navigate — car position not set");
      return;
    }
    if (!inBounds(t)) {
      RCLCPP_WARN(this->get_logger(), "Target (%d,%d) out of bounds", t.x, t.y);
      return;
    }
    if (grid_map_[t.y][t.x] != NAV_FREE) {
      RCLCPP_WARN(this->get_logger(),
                  "Target (%d,%d) is not a free cell (value=%d)", t.x, t.y,
                  grid_map_[t.y][t.x]);
      return;
    }
    target_ = t;
    nav_mode_ = "point_to_point";
    active_ = true;
    state_ = NavState::PLANNING;
    log_event("Target set: (" + std::to_string(t.x) + "," +
              std::to_string(t.y) + ")");
  }

  void startFullScan() {
    if (!position_set_) {
      RCLCPP_WARN(this->get_logger(),
                  "Cannot start full scan — car position not set");
      return;
    }
    nav_mode_ = "full_scan";
    active_ = true;
    // Set lawn-mower start row from car's current row
    scan_start_row_ = car_pos_.y;
    // Reset visited grid
    visited_.assign(map_rows_, std::vector<bool>(map_cols_, false));
    // Mark car's current position as visited
    if (inBounds(car_pos_))
      visited_[car_pos_.y][car_pos_.x] = true;
    // Generate the entire waypoint sequence
    generateScanWaypoints();
    // Skip any waypoints that are already visited (car's start)
    while (scan_wp_index_ < (int)scan_waypoints_.size() &&
           visited_[scan_waypoints_[scan_wp_index_].y]
                   [scan_waypoints_[scan_wp_index_].x]) {
      scan_wp_index_++;
    }
    state_ = NavState::FULL_SCAN_PLANNING;
    log_event("Full scan mode started (lawn-mower from row " +
              std::to_string(scan_start_row_) + ", " +
              std::to_string(scan_waypoints_.size()) + " waypoints)");
  }

  void stopNavigation(const std::string &reason) {
    active_ = false;
    state_ = NavState::STOPPED;
    moveRobot(0.0, 0.0);
    nav_mode_ = "stopped";
    log_event("Navigation STOPPED: " + reason);
    RCLCPP_INFO(this->get_logger(), "Navigation stopped: %s", reason.c_str());
  }

  // ============================================================
  // FSM — State machine step
  // ============================================================
  std::string stateToString(NavState s) {
    switch (s) {
    case NavState::AWAITING_POSITION:
      return "AWAITING_POSITION";
    case NavState::IDLE:
      return "IDLE";
    case NavState::PLANNING:
      return "PLANNING";
    case NavState::TURNING:
      return "TURNING";
    case NavState::MOVING:
      return "MOVING";

    case NavState::OBSTACLE_DETECTED:
      return "OBSTACLE_DETECTED";
    case NavState::REPLANNING:
      return "REPLANNING";
    case NavState::ARRIVED:
      return "ARRIVED";
    case NavState::FULL_SCAN_PLANNING:
      return "FULL_SCAN_PLANNING";
    case NavState::RETURNING_TO_BASE:
      return "RETURNING_TO_BASE";
    case NavState::STOPPED:
      return "STOPPED";
    default:
      return "UNKNOWN";
    }
  }

  bool attemptSensorEscape() {
    // Map of sensor direction -> (dx,dy) relative to car heading
    // We check: front (cur dir), left (90° CCW), right (90° CW)
    // Translate sensor readings to grid cardinal neighbours of car_pos_
    // using current_yaw_ as the reference forward direction.
    struct SensorCheck {
      double dist;          // sensor reading
      int grid_dx, grid_dy; // grid offset in that direction
    };

    // Derive grid forward direction from current_yaw_
    int fwd_dir = 0;
    double min_ang = 1e9;
    for (int d = 0; d < NAV_NUM_DIRS; d++) {
      double ang = std::fabs(
          normalizeAngle(current_yaw_ - (map_zero_yaw_ + NAV_DIR_YAW[d])));
      if (ang < min_ang) {
        min_ang = ang;
        fwd_dir = d;
      }
    }
    // Left = (fwd_dir + 2) % 8, Right = (fwd_dir + 6) % 8
    int left_dir = (fwd_dir + 2) % 8;
    int right_dir = (fwd_dir + 6) % 8;

    // Respect diagonal sensors! If a corner is physically blocking the forward
    // path, we must not override the map and pretend the path is free.
    double diag_hard_limit = min_safe_dist_front_ * 0.5;
    bool right_corner = front_right_dist_ <= min_safe_dist_front_ &&
                        right_dist_ >= front_right_dist_ * 3.0;
    bool left_corner = front_left_dist_ <= min_safe_dist_front_ &&
                       left_dist_ >= front_left_dist_ * 3.0;
    bool diag_emergency = front_right_dist_ <= diag_hard_limit ||
                          front_left_dist_ <= diag_hard_limit;
    bool fwd_diag_blocked = right_corner || left_corner || diag_emergency;

    double effective_fwd_dist = fwd_diag_blocked ? 0.0 : front_dist_;

    log_event("SENSOR_ESCAPE DIAG: fl=" + std::to_string(front_left_dist_) +
              " fr=" + std::to_string(front_right_dist_) +
              " limit=" + std::to_string(diag_hard_limit) +
              " blocked=" + std::to_string(fwd_diag_blocked));

    std::vector<SensorCheck> checks = {
        {effective_fwd_dist, NAV_DX[fwd_dir], NAV_DY[fwd_dir]},
        {left_dist_, NAV_DX[left_dir], NAV_DY[left_dir]},
        {right_dist_, NAV_DX[right_dir], NAV_DY[right_dir]},
    };

    std::vector<NavPoint> overridden;
    for (auto &sc : checks) {
      if (sc.dist < oneblock_dist_m_straight_ * 1.5)
        continue; // sensor says blocked — don't override
      NavPoint np = {car_pos_.x + sc.grid_dx, car_pos_.y + sc.grid_dy};
      if (!inBounds(np))
        continue;
      if (grid_map_[np.y][np.x] == NAV_WALL) {
        grid_map_[np.y][np.x] = NAV_FREE; // temporary override
        overridden.push_back(np);
        log_event("SENSOR_ESCAPE: override FREE (" + std::to_string(np.x) +
                  "," + std::to_string(np.y) +
                  ") sensor_dist=" + std::to_string(sc.dist));
      }
    }

    log_event("SENSOR_ESCAPE check: fwd=" + std::to_string(checks[0].dist) +
              " left=" + std::to_string(checks[1].dist) +
              " right=" + std::to_string(checks[2].dist) +
              " | overridden_count=" + std::to_string(overridden.size()));

    if (!overridden.empty()) {
      if (nav_mode_ == "full_scan") {
        log_event("SENSOR_ESCAPE: Deferring unreachable target (" +
                  std::to_string(target_.x) + "," + std::to_string(target_.y) +
                  ") to end of scan.");
        scan_waypoints_.push_back(target_);
        target_ = overridden[0];
        log_event("SENSOR_ESCAPE: Changed target to opening (" +
                  std::to_string(target_.x) + "," + std::to_string(target_.y) +
                  ")");
      }

      path_ = dijkstraPath(car_pos_, target_);
      if (path_.empty()) {
        // Revert overrides — didn't help
        for (auto &np : overridden)
          grid_map_[np.y][np.x] = NAV_WALL;
        log_event(
            "SENSOR_ESCAPE: replanning also failed — reverting overrides");
        return false;
      } else {
        // Keep the overrides as FREE for the rest of this scan session
        log_event(
            "SENSOR_ESCAPE: path found (len=" + std::to_string(path_.size()) +
            ") — noise cells cleared permanently");
        return true;
      }
    }
    return false;
  }

  void stateMachineStep() {
    // Log state transitions
    if (state_ != prev_state_) {
      std::string msg =
          "FSM: " + stateToString(prev_state_) + " -> " + stateToString(state_);
      log_event(msg);
      RCLCPP_INFO(this->get_logger(), "%s", msg.c_str());
      prev_state_ = state_;
    }

    switch (state_) {
    case NavState::AWAITING_POSITION:
      // Waiting for user to set car position via dashboard
      break;

    case NavState::IDLE:
      // Waiting for command (comes from topic or JSON file)
      break;

    case NavState::PLANNING: {
      // Compute turn-aware path from car_pos_ to target_
      log_event("PLANNING: from (" + std::to_string(car_pos_.x) + "," +
                std::to_string(car_pos_.y) + ") to (" +
                std::to_string(target_.x) + "," + std::to_string(target_.y) +
                ")");

      path_ = dijkstraPath(car_pos_, target_);

      if (path_.empty()) {
        if (!attemptSensorEscape()) {
          RCLCPP_WARN(this->get_logger(), "No path found to (%d,%d)", target_.x,
                      target_.y);
          log_event("PLANNING: No path found!");
          if (nav_mode_ == "full_scan") {
            // Bug 1 fix: in full_scan, skip this waypoint and pick the next one
            // instead of terminating the entire scan.
            log_event("PLANNING: full_scan mode — skipping unreachable target, "
                      "continuing scan");
            state_ = NavState::FULL_SCAN_PLANNING;
          } else {
            state_ = NavState::IDLE;
            nav_mode_ = "idle";
          }
          break;
        }
      }

      path_index_ = 1; // Index 0 is current position
      log_event("PLANNING: Path found, length=" + std::to_string(path_.size()));

      // Log path
      std::ostringstream ps;
      ps << "Path: ";
      for (size_t i = 0; i < path_.size(); i++) {
        ps << "(" << path_[i].x << "," << path_[i].y << ")";
        if (i < path_.size() - 1)
          ps << " -> ";
      }
      log_event(ps.str());

      // Start turning toward first waypoint
      state_ = NavState::TURNING;
      turn_complete_ = false;
      turn_stable_count_ = 0;
      scan_wait_ = 0;
      enc_reset_done_ =
          false; // ensure encoder reset fires exactly once in TURNING
      break;
    }

    case NavState::TURNING: {
      if (path_index_ >= static_cast<int>(path_.size())) {
        state_ = NavState::ARRIVED;
        break;
      }

      NavPoint next = path_[path_index_];
      double required_yaw = computeHeading(car_pos_, next);
      target_yaw_ = normalizeTarget(required_yaw);
      double yaw_err = normalizeAngle(target_yaw_ - current_yaw_);

      if (!performImuTurn(target_yaw_)) {
        scan_wait_log_count_++;
        if (scan_wait_log_count_ % 5 == 1) {
          log_event(
              "TURNING: yaw=" + std::to_string(current_yaw_ * 180.0 / M_PI) +
              "deg target=" + std::to_string(target_yaw_ * 180.0 / M_PI) +
              "deg err=" + std::to_string(yaw_err * 180.0 / M_PI) + "deg");
        }
        if (turn_timeout_ticks_ > 0 &&
            scan_wait_log_count_ > turn_timeout_ticks_) {
          log_event("TURNING: TIMEOUT after " +
                    std::to_string(scan_wait_log_count_) +
                    " ticks — aborting to OBSTACLE_DETECTED");
          RCLCPP_WARN(this->get_logger(),
                      "TURNING timeout — forcing OBSTACLE_DETECTED");
          moveRobot(0.0, 0.0);
          scan_wait_log_count_ = 0;
          scan_wait_ = 0;
          enc_reset_done_ = false;
          state_ = NavState::OBSTACLE_DETECTED;
          return;
        }
        // While actively turning: reset enc_reset_done so we snap freshly
        // once aligned. Also keep enc running so coast accumulates.
        enc_reset_done_ = false;
        scan_wait_ = 0;
        return; // still turning
      }

      // ── Turn confirmed aligned.
      // STEP 1: Snap encoder reference immediately on the FIRST aligned tick,
      // BEFORE the settle wait.
      //
      // ROOT CAUSE (block distance mismatch — definitive fix):
      // After MOVING block completes, the car physics coast ~0.117m before
      // the TURNING enc reset fires. That 0.117m was DISCARDED every block.
      // The fix: pre-load forward_overshoot_ with enc_dist_ (= distance
      // already traveled since the last MOVING reset, i.e., the coast).
      // After resetEncBlock(), enc_dist_ returns to 0 and the next block's
      // trigger fires 0.117m sooner, making total physical distance = 0.30m.
      if (!enc_reset_done_) {
        is_diagonal_ = isDiagonalMove(car_pos_, next);

        // ── Coast-credit system removed (2025-05-17) ─────────────────────────
        // ROOT CAUSE ANALYSIS:
        // The previous design called resetEncBlock() here (at alignment time)
        // while the robot was still physically coasting to a stop. During the
        // subsequent scan_wait_ticks settle period (~350 ms), enc_dist_ would
        // accumulate ~0.115 m of odometry drift from that residual motion.
        //
        // This caused two separate bugs:
        //  1. Horizontal rows: drift credited as overshoot → gate fired 0.115 m
        //     early → robot physically traveled 0.300 + 0.115 = 0.415 m per
        //     block → walked into the next wall, triggering early obstacles.
        //  2. Narrow-passage column: without the (broken) credit, each block
        //     only measured 0.184 m of encoder travel (the gate pre-fired at
        //     0.290 - 0.115 phantom credit), so 4 blocks gave 0.736 m instead
        //     of the mapper's 1.200 m → car stopped 0.46 m short of passage.
        //
        // FIX: Do NOT reset the encoder here. Let enc_dist_ keep accumulating
        // through the settle wait. Call resetEncBlock() AFTER the wait, right
        // before MOVING, so the reference is taken from a fully-stopped robot.
        // enc_dist_ then starts at ≈ 0 for every block regardless of direction
        // or coast amount, and forward_overshoot_ stays 0 — no credit needed.

        double yaw_change =
            std::fabs(normalizeAngle(target_yaw_ - heading_lock_yaw_));
        bool same_direction = (yaw_change < M_PI_4);

        // Always zero — encoder reset is deferred to after the settle wait.
        forward_overshoot_ = 0.0;

        log_event("[ENC] TURNING aligned: enc_dist_coast=" +
                  std::to_string(enc_dist_) +
                  "m yaw_change=" + std::to_string(yaw_change * 180.0 / M_PI) +
                  "deg same_dir=" + std::to_string(same_direction) +
                  " prev_blk_done=" + std::to_string(prev_block_completed_) +
                  " forward_overshoot_=" + std::to_string(forward_overshoot_));
        // Do NOT resetEncBlock() here — defer until after settle wait.
        heading_locked_ = false;
        enc_reset_done_ = true;
        prev_block_completed_ = false; // reset for the upcoming block
      }

      // STEP 2: Settle wait — sensors stabilize. Coast finishes during this.
      // Encoder intentionally NOT reset yet — we let the coast accumulate.
      scan_wait_++;
      if (scan_wait_ < scan_wait_ticks_) {
        moveRobot(0.0, 0.0);
        return;
      }

      log_event("TURNING: aligned yaw=" +
                std::to_string(current_yaw_ * 180.0 / M_PI) +
                "deg target=" + std::to_string(target_yaw_ * 180.0 / M_PI) +
                "deg err=" + std::to_string(yaw_err * 180.0 / M_PI) + "deg");

      blocks_moved_ = 0;
      obstacle_confirm_count_ = 0;
      scan_wait_log_count_ = 0;
      scan_wait_ = 0;
      enc_reset_done_ = false;

      // STEP 3: Encoder handling based on direction change.
      //
      // ROOT CAUSE FIX (cumulative settle-coast drift):
      // Each 1-block FULL_SCAN trip goes through TURNING even for 0.4° corrections.
      // During the scan_wait settle period, the car coasts ~0.127m forward.
      // A hard resetEncBlock() here snaps the ref to current position (0.127m
      // past the true grid boundary), drifting the physical grid origin by
      // 0.127m per block. Over a full row (8 blocks) → ~1m of cumulative drift.
      //
      // Fix: for same-direction turns, enc_ref is ALREADY at the correct grid
      // boundary (set by resetEncBlock(false) at the previous block gate).
      // enc_dist_ = settle coast = genuine head-start toward the next block.
      // Do NOT reset — the block gate will fire (0.30 - coast)m sooner, giving
      // the correct 0.30m total physical distance from the true boundary.
      //
      // Direction change: hard reset. Settle coast is in the old direction and
      // cannot be credited toward the new direction block.
      {
        double yaw_change =
            std::fabs(normalizeAngle(target_yaw_ - heading_lock_yaw_));
        bool same_dir = (yaw_change < M_PI_4);
        if (same_dir) {
          log_event("[TURNING] Same dir: preserving enc_ref, enc_dist=" +
                    std::to_string(enc_dist_) +
                    "m as head-start (no drift reset)");
          // enc_ref unchanged, enc_dist_ = settle coast head-start.
        } else {
          resetEncBlock();
          log_event("[TURNING] Dir change: hard reset, settle coast discarded");
        }
      }
      forward_overshoot_ = 0.0;

      state_ = NavState::MOVING;

      int dir_idx = computeDirectionIndex(car_pos_, next);
      double req_m =
          is_diagonal_ ? oneblock_dist_m_diagonal_ : oneblock_dist_m_straight_;
      log_event("TURNING complete -> MOVING " +
                std::string(NAV_DIR_NAME[dir_idx]) +
                " (diagonal=" + std::to_string(is_diagonal_) +
                ") required_dist_m=" + std::to_string(req_m) +
                " yaw=" + std::to_string(current_yaw_ * 180.0 / M_PI) + "deg");
      break;
    }

    case NavState::MOVING: {
      if (path_index_ >= static_cast<int>(path_.size())) {
        state_ = NavState::ARRIVED;
        break;
      }

      // Check for unexpected obstacles
      // IMPORTANT: use strictly less than oneblock_dist_m_straight_ as
      // the front threshold so the encoder always completes a full block
      // before the sensor fires.  min_safe_dist_ (0.35 m) > oneblock_dist_m
      // (0.30 m) would stop the car one cell short of the wall every time.
      const double front_stop_thresh = oneblock_dist_m_straight_ * 0.5;
      // Issue 2 fix: Port robust corner/diagonal checks from ultra_mapper.
      // This allows the car to safely pass through narrow corridors (0.12m
      // clearance) but still stop early (0.25m) for protruding corners.
      double diag_hard_limit = min_safe_dist_front_ * 0.5; // ~0.12m emergency
      // Gate diagonal corner checks with front_dist_: a real blocking corner
      // projects to BOTH a close diagonal AND a close front. If front is clear
      // (> 2× block distance), the diagonal read is just grazing a side wall
      // during passage entry — safe to pass through.
      // ROOT CAUSE: skid-steer 90° turns slide the car ~0.16m sideways.
      // This cross-axis error causes front_left/front_right to graze the
      // obstacle block corner even when the passage ahead is perfectly clear.
      // The mapper doesn't face this because it never does planned multi-block
      // traversals that depend on cross-axis accuracy.
      double front_gate = oneblock_dist_m_straight_ * 2.0; // ~0.6m
      bool right_corner = front_right_dist_ <= min_safe_dist_front_ &&
                          right_dist_ >= front_right_dist_ * 3.0 &&
                          front_dist_ <= front_gate;
      bool left_corner = front_left_dist_ <= min_safe_dist_front_ &&
                         left_dist_ >= front_left_dist_ * 3.0 &&
                         front_dist_ <= front_gate;
      bool diag_emergency = front_right_dist_ <= diag_hard_limit ||
                            front_left_dist_ <= diag_hard_limit;
      bool diag_blocked = right_corner || left_corner || diag_emergency;

      if (front_dist_ <= front_stop_thresh || diag_blocked) {

        obstacle_confirm_count_++;
        if (obstacle_confirm_count_ % 2 == 1) {
          log_event("MOVING: Obstacle check cnt=" +
                    std::to_string(obstacle_confirm_count_) +
                    " front=" + std::to_string(front_dist_) +
                    " fl=" + std::to_string(front_left_dist_) +
                    " fr=" + std::to_string(front_right_dist_) +
                    " [thresh=" + std::to_string(min_safe_dist_) + "]");
        }

        moveRobot(0.0, 0.0);

        if (obstacle_confirm_count_ >= obstacle_confirm_ticks_) {
          // ── Coast-block sweep: commit any complete blocks that accumulated
          // during the confirmation delay (same as mapper MOVE_FORWARD).
          double required_dist_m = is_diagonal_ ? oneblock_dist_m_diagonal_
                                                : oneblock_dist_m_straight_;
          {
            double cs = required_dist_m - forward_brake_margin_m_;
            if (cs < 0.0)
              cs = 0.0;
            while (enc_valid_ && enc_dist_ >= cs) {
              resetEncBlock(false);
              cs = required_dist_m - forward_brake_margin_m_;
              if (cs < 0.0)
                cs = 0.0;
              if (path_index_ < static_cast<int>(path_.size())) {
                car_pos_ = path_[path_index_];
                path_index_++;
              }
              log_event("[OBSTACLE][COAST_BLOCK] committed block, pos=(" +
                        std::to_string(car_pos_.x) + "," +
                        std::to_string(car_pos_.y) + ")");
            }
          }

          // After sweep, enc_dist_ = partial progress in current block.
          // Apply the same 3-way rule as the mapper:
          //   x >= overshoot_tolerance  → commit as extra block (round up),
          //                               hard reset, no reverse needed.
          //   x >= ignore_ratio         → reverse by x before replanning
          //                               (do NOT commit block; position
          //                               stays).
          //   x <  ignore_ratio         → discard, hard reset.
          double x = enc_dist_;
          double overshoot_threshold_m =
              required_dist_m * (1.0 - overshoot_tolerance_);
          double ignore_thresh_m = required_dist_m * overshoot_ignore_ratio_;

          if (overshoot_tolerance_ > 0.0 && enc_valid_ &&
              x >= overshoot_threshold_m &&
              front_dist_ <= min_safe_dist_ * 1.5) {
            // Round up — commit block, hard reset.
            if (path_index_ < static_cast<int>(path_.size())) {
              car_pos_ = path_[path_index_];
              path_index_++;
            }
            resetEncBlock();
            forward_overshoot_ = 0.0;
            prev_block_completed_ = true;
            log_event(
                "[OBSTACLE][OVERSHOOT] x=" + std::to_string(x) +
                "m >= tol_thresh=" + std::to_string(overshoot_threshold_m) +
                "m -> block committed. pos=(" + std::to_string(car_pos_.x) +
                "," + std::to_string(car_pos_.y) + ")");
            state_ = NavState::OBSTACLE_DETECTED;
          } else if (enc_valid_ && x >= ignore_thresh_m) {
            // Significant partial: reverse to grid boundary before replanning.
            resetEncBlock(); // snap for reverse measurement
            reverse_dist_m_ = x;
            reverse_active_ = true;
            reverse_enc_armed_ = true;
            forward_overshoot_ = 0.0;
            log_event("[OBSTACLE][REVERSE] x=" + std::to_string(x) +
                      "m >= ignore=" + std::to_string(ignore_thresh_m) +
                      "m -> REVERSING then OBSTACLE_DETECTED");
            state_ = NavState::OBSTACLE_DETECTED;
          } else {
            // Tiny partial: discard.
            resetEncBlock();
            forward_overshoot_ = 0.0;
            log_event("[OBSTACLE][DISCARD] x=" + std::to_string(x) +
                      "m < ignore=" + std::to_string(ignore_thresh_m) +
                      "m -> discarding partial");
            state_ = NavState::OBSTACLE_DETECTED;
          }

          log_event("MOVING: Obstacle CONFIRMED (front=" +
                    std::to_string(front_dist_) +
                    " fl=" + std::to_string(front_left_dist_) +
                    " fr=" + std::to_string(front_right_dist_) + ")");
          obstacle_confirm_count_ = 0;
        }
        return;
      }
      obstacle_confirm_count_ = 0;

      // Heading acquisition — mapper-parity pattern (moveForwardOneBlock).
      //
      // The mapper drives with NO angular correction while moving forward:
      //   moveRobot(speed_, 0.0)   ← zero angular, open-loop straight
      // It only aligns at block START using performImuTurn (full P-controller).
      //
      // WHY: Applying angular correction while at full speed on skid-steer
      // causes runaway arcing.  The differential wheel command changes the
      // vehicle heading, which increases the error, which increases the
      // correction — positive feedback.  This was explicitly removed from the
      // mapper after being observed to cause exactly the same instability.
      //
      // FIX vs old code: the old heading re-acquisition used a weak 0.08 rad/s
      // clamp (linear=0) which took 60–80 ticks to correct a 0.6° error.
      // Now we use performImuTurn (up to 1.0 rad/s P-controller) — same as
      // TURNING state — which corrects any error in < 5 ticks (~250 ms).
      if (!heading_locked_) {
        double error = normalizeAngle(target_yaw_ - current_yaw_);
        if (std::fabs(error) > yaw_tolerance_) {
          // Not aligned yet — stop motor, use full IMU turn controller.
          // Reset stability counter only on first entry into this block's
          // re-acquisition (when turn_complete_ is still true from TURNING).
          if (turn_complete_) {
            turn_complete_ = false;
            turn_stable_count_ = 0;
          }
          log_event("MOVING: Re-acquiring heading lock"
                    " yaw=" +
                    std::to_string(current_yaw_ * 180.0 / M_PI) +
                    "deg target=" + std::to_string(target_yaw_ * 180.0 / M_PI) +
                    "deg err=" + std::to_string(error * 180.0 / M_PI) +
                    "deg enc_dist_so_far=" + std::to_string(enc_dist_));
          performImuTurn(target_yaw_); // calls moveRobot(0, corr) internally
          return;
        }
        heading_lock_yaw_ = current_yaw_;
        heading_locked_ = true;
        // ── MAPPER PARITY: snap encoder reference after alignment ──────────
        // The mapper calls resetEncoderBlock() (snap=true) right after heading
        // is locked (moveForwardOneBlock line 646). This discards any odom
        // drift that accumulated during the stop-and-align phase.
        //
        // WHY THIS MATTERS: during re-acquisition (linear=0, angular=corr),
        // the Gazebo diff_drive plugin reports small forward odom increments
        // from differential wheel motion during in-place rotation. This phantom
        // drift inflates enc_dist_ by ~0.03–0.15m before the motor starts.
        // Without this snap, the block gate fires after only 0.15–0.27m of
        // actual straight driving (0.30m - phantom_drift), causing the car to
        // physically undershoot each block by the drift amount.
        //
        // With snap=true here: enc_dist_ resets to 0 from the car's actual
        // position at lock time. The full 0.30m gate then requires exactly
        // 0.30m of real forward travel. This matches the mapper exactly.
        resetEncBlock(true);
        log_event("MOVING: Heading LOCKED + enc snapped. yaw=" +
                  std::to_string(current_yaw_ * 180.0 / M_PI) +
                  "deg target=" + std::to_string(target_yaw_ * 180.0 / M_PI));
      }

      // Drive straight — zero angular, open-loop (mapper-parity).
      moveRobot(speed_, 0.0);

      double required_dist_m =
          is_diagonal_ ? oneblock_dist_m_diagonal_ : oneblock_dist_m_straight_;

      // Per-tick logging (every 5 ticks to avoid log flood)
      if (ticks_log_count_++ % 5 == 0) {
        NavPoint next_wp = path_[path_index_];
        log_event("MOVING[enc_dist " + std::to_string(enc_dist_) + "+" +
                  std::to_string(forward_overshoot_) + "/" +
                  std::to_string(required_dist_m) + "m]" + " pos=(" +
                  std::to_string(car_pos_.x) + "," +
                  std::to_string(car_pos_.y) + ")" + "->wp(" +
                  std::to_string(next_wp.x) + "," + std::to_string(next_wp.y) +
                  ")" + " yaw=" + std::to_string(current_yaw_ * 180.0 / M_PI) +
                  "deg" + " front=" + std::to_string(front_dist_));
      }

      // Block gate: fire forward_brake_margin_m early to absorb motor coast.
      // ── Block gate: mapper-parity encoder reset while motor is still running
      // ── KEY INSIGHT from ultra_mapper::moveForwardOneBlock():
      //   The mapper fires resetEncoderBlock() while the motor is still at
      //   full speed. Any physical coast after the gate automatically counts
      //   toward the next block's enc_dist_. This makes the block distance
      //   RTF-independent and requires no forward_brake_margin_m tuning.
      //
      // The navigator was stopping the motor at gate-fire, which discarded
      // the coast distance and required fragile brake_margin tuning that
      // varied with RTF. Now we do exactly what the mapper does:
      //   same-direction: reset encoder inline, keep motor running.
      //   turn-required / arrived: stop motor, then transition.
      double fwd_required = required_dist_m - forward_brake_margin_m_;
      if (fwd_required < 0.0)
        fwd_required = 0.0;
      if (enc_valid_ && enc_dist_ >= fwd_required) {

        log_event(
            "[ENC] block complete: enc_dist=" + std::to_string(enc_dist_) +
            " m  required_dist_m=" + std::to_string(required_dist_m) +
            " stop_at=" + std::to_string(fwd_required));

        // Reset encoder inline — coast after this point counts toward next
        // block. Use false to preserve overshoot (mapper parity).
        resetEncBlock(false);
        forward_overshoot_ = 0.0;
        prev_block_completed_ = true;

        NavPoint next = path_[path_index_];
        car_pos_ = next;
        
        if (nav_mode_ == "full_scan") {
          if (inBounds(car_pos_)) {
            visited_[car_pos_.y][car_pos_.x] = true;
          }
        }

        log_event("MOVING: Block DONE -> pos=(" + std::to_string(car_pos_.x) +
                  "," + std::to_string(car_pos_.y) + ")" +
                  " path_index=" + std::to_string(path_index_) + "/" +
                  std::to_string(path_.size() - 1) +
                  " yaw=" + std::to_string(current_yaw_ * 180.0 / M_PI) +
                  "deg front=" + std::to_string(front_dist_));

        path_index_++;

        if (path_index_ >= static_cast<int>(path_.size())) {
          // Reached destination — stop motor and go to ARRIVED.
          moveRobot(0.0, 0.0);
          heading_locked_ = false;
          state_ = NavState::ARRIVED;
        } else {
          NavPoint next_next = path_[path_index_];
          double next_yaw = computeHeading(car_pos_, next_next);
          double yaw_diff = std::fabs(normalizeAngle(next_yaw - target_yaw_));

          log_event(
              "MOVING: Next wp=(" + std::to_string(next_next.x) + "," +
              std::to_string(next_next.y) + ")" +
              " next_yaw=" + std::to_string(next_yaw * 180.0 / M_PI) +
              "deg cur_yaw=" + std::to_string(target_yaw_ * 180.0 / M_PI) +
              "deg diff=" + std::to_string(yaw_diff * 180.0 / M_PI) + "deg");

          if (yaw_diff > yaw_tolerance_ * 3.0) {
            // ── Direction change ──────────────────────────────────────────
            // Evaluate overshoot NOW — robot still faces old direction.
            // enc_dist_ = physical distance past grid boundary from
            // resetEncBlock(false) fired at the block gate.
            moveRobot(0.0, 0.0);
            heading_locked_ = false;
            turn_complete_ = false;
            turn_stable_count_ = 0;
            scan_wait_ = 0;
            scan_wait_log_count_ = 0;
            enc_reset_done_ = false;

            double overshoot = enc_dist_;
            double ignore_thresh = (is_diagonal_ ? oneblock_dist_m_diagonal_
                                                 : oneblock_dist_m_straight_) *
                                   overshoot_ignore_ratio_;
            if (overshoot >= ignore_thresh) {
              // Significant overshoot: physically reverse to grid boundary
              // before turning. We use reverse_active_ intercept logic.
              resetEncBlock(); // snap ref to current pos for reverse
                               // measurement
              reverse_dist_m_ = overshoot;
              reverse_active_ = true;
              reverse_enc_armed_ = true;
              state_ = NavState::TURNING;
              log_event(
                  "MOVING: Dir change, overshoot=" + std::to_string(overshoot) +
                  "m >= ignore=" + std::to_string(ignore_thresh) +
                  "m -> REVERSING then TURNING");
            } else {
              // Tiny overshoot: discard with hard reset.
              resetEncBlock();
              state_ = NavState::TURNING;
              log_event(
                  "MOVING: Dir change, overshoot=" + std::to_string(overshoot) +
                  "m < ignore=" + std::to_string(ignore_thresh) +
                  "m -> discarding, TURNING");
            }
          } else {
            // Same direction — keep motor running, update heading target.
            // Encoder already reset above; coast counts toward next block.
            is_diagonal_ = isDiagonalMove(car_pos_, next_next);
            target_yaw_ = normalizeTarget(next_yaw);
            heading_locked_ = false;
            log_event("MOVING: Same direction, continue (mapper-parity).");
          }
        }
      }
      break;
    }

    case NavState::OBSTACLE_DETECTED: {
      moveRobot(0.0, 0.0);

      // Mark the obstacle in local map
      if (path_index_ < static_cast<int>(path_.size())) {
        NavPoint blocked = path_[path_index_];
        if (inBounds(blocked)) {
          grid_map_[blocked.y][blocked.x] = NAV_WALL;
          log_event("OBSTACLE: Marked (" + std::to_string(blocked.x) + "," +
                    std::to_string(blocked.y) + ") as WALL");
        }
      }

      state_ = NavState::REPLANNING;
      break;
    }

    case NavState::REPLANNING: {
      log_event("REPLANNING from (" + std::to_string(car_pos_.x) + "," +
                std::to_string(car_pos_.y) + ") to (" +
                std::to_string(target_.x) + "," + std::to_string(target_.y) +
                ")");

      // Noise tolerance check: if already close enough to goal, treat as
      // ARRIVED (handles 1-2 block real-world vs map discrepancy)
      int dist_to_goal = std::max(std::abs(car_pos_.x - target_.x),
                                  std::abs(car_pos_.y - target_.y));
      if (dist_to_goal <= noise_tolerance_) {
        log_event("REPLANNING: Within noise_tolerance (" +
                  std::to_string(dist_to_goal) + "<=" +
                  std::to_string(noise_tolerance_) + ") of goal -> ARRIVED");
        RCLCPP_INFO(this->get_logger(),
                    "REPLANNING: Close enough (%d blocks from goal, "
                    "tolerance=%d) -> ARRIVED",
                    dist_to_goal, noise_tolerance_);
        state_ = NavState::ARRIVED;
        break;
      }

      path_ = dijkstraPath(car_pos_, target_);

      if (!path_.empty() && nav_mode_ == "full_scan") {
        int manhattan =
            std::abs(car_pos_.x - target_.x) + std::abs(car_pos_.y - target_.y);
        if (path_.size() > (size_t)(manhattan + 8)) {
          log_event("REPLANNING: Target (" + std::to_string(target_.x) + "," +
                    std::to_string(target_.y) +
                    ") is behind a wall (path len " +
                    std::to_string(path_.size()) + " > manhattan " +
                    std::to_string(manhattan) + "). Deferring to end of scan.");
          scan_waypoints_.push_back(target_);
          path_.clear(); // Force skip
        }
      }

      // ── Sensor-based map escape (passage noise mitigation) ──────────────
      // If Dijkstra found no path, check whether any direction is physically
      // open (sensor reads > oneblock_dist_m) even though the map cell is
      // marked WALL (1-block noise from mapper). Temporarily override to FREE,
      // replan.
      if (path_.empty()) {
        attemptSensorEscape();
      }
      // ── end sensor escape ────────────────────────────────────────────────

      if (path_.empty()) {
        if (nav_mode_ == "full_scan") {
          // Bug 3 fix: Only trigger RETURNING_TO_BASE after N consecutive
          // failed waypoints, not on the very first failure. This avoids
          // expensive U-turns for targets that are simply not reachable from
          // the current corridor but don't require physically relocating.
          consec_failed_wps_++;
          log_event("REPLANNING: Target unreachable (fail #" +
                    std::to_string(consec_failed_wps_) + ")");

          const int STUCK_THRESHOLD =
              3; // try 3 consecutive wps before returning
          if (consec_failed_wps_ >= STUCK_THRESHOLD &&
              last_scan_good_pos_.x >= 0 &&
              !(car_pos_ == last_scan_good_pos_)) {
            auto return_path = dijkstraPath(car_pos_, last_scan_good_pos_);
            if (!return_path.empty()) {
              RCLCPP_WARN(this->get_logger(),
                          "REPLANNING: Stuck at (%d,%d) after %d failures — "
                          "RETURNING_TO_BASE (%d,%d)",
                          car_pos_.x, car_pos_.y, consec_failed_wps_,
                          last_scan_good_pos_.x, last_scan_good_pos_.y);
              log_event("REPLANNING: Stuck — RETURNING_TO_BASE (" +
                        std::to_string(last_scan_good_pos_.x) + "," +
                        std::to_string(last_scan_good_pos_.y) + ")");
              consec_failed_wps_ = 0;
              state_ = NavState::RETURNING_TO_BASE;
              break;
            }
          }
          // Skip this target and try the next one
          state_ = NavState::FULL_SCAN_PLANNING;
        } else {
          RCLCPP_WARN(this->get_logger(), "REPLANNING: No alternative path!");
          log_event("REPLANNING: No path found after obstacle!");
          state_ = NavState::IDLE;
          nav_mode_ = "idle";
        }
        break;
      }

      path_index_ = 1;
      log_event("REPLANNING: New path found, length=" +
                std::to_string(path_.size()));
      state_ = NavState::TURNING;
      turn_complete_ = false;
      turn_stable_count_ = 0;
      scan_wait_ = 0;
      enc_reset_done_ = false; // fresh reset after replanning turn
      break;
    }

    case NavState::ARRIVED: {
      moveRobot(0.0, 0.0);
      RCLCPP_INFO(this->get_logger(), "ARRIVED at (%d,%d)", car_pos_.x,
                  car_pos_.y);
      log_event("ARRIVED at (" + std::to_string(car_pos_.x) + "," +
                std::to_string(car_pos_.y) + ")");

      if (nav_mode_ == "full_scan") {
        // Mark this cell visited (explicit scan target, not intermediate)
        if (inBounds(car_pos_))
          visited_[car_pos_.y][car_pos_.x] = true;
        log_event("ARRIVED: Marked (" + std::to_string(car_pos_.x) + "," +
                  std::to_string(car_pos_.y) + ") as scan-visited");
        // Track last successfully reached scan position (Bug 6 fix: only
        // update if this is a new position to avoid no-op on RETURNING_TO_BASE)
        if (!(car_pos_ == last_scan_good_pos_)) {
          last_scan_good_pos_ = car_pos_;
          log_event("ARRIVED: Updated last_scan_good_pos to (" +
                    std::to_string(last_scan_good_pos_.x) + "," +
                    std::to_string(last_scan_good_pos_.y) + ")");
        }
        // Reset consecutive-failure counter on successful arrival
        consec_failed_wps_ = 0;
        state_ = NavState::FULL_SCAN_PLANNING;
      } else {
        state_ = NavState::IDLE;
        nav_mode_ = "idle";
      }
      break;
    }

    case NavState::FULL_SCAN_PLANNING: {
      // Advance through waypoint list, skipping visited/wall cells
      NavPoint next_target = {-1, -1};
      while (scan_wp_index_ < (int)scan_waypoints_.size()) {
        NavPoint wp = scan_waypoints_[scan_wp_index_];
        if (inBounds(wp) && grid_map_[wp.y][wp.x] == NAV_FREE &&
            !visited_[wp.y][wp.x]) {
          next_target = wp;
          scan_wp_index_++;
          break;
        }
        // Log why this waypoint is being skipped
        if (inBounds(wp)) {
          std::string skip_reason =
              (grid_map_[wp.y][wp.x] == NAV_WALL) ? "WALL" : "already-visited";
          log_event("FULL_SCAN: Skipping wp (" + std::to_string(wp.x) + "," +
                    std::to_string(wp.y) + ") - " + skip_reason);
        }
        scan_wp_index_++;
      }

      if (next_target.x < 0) {
        RCLCPP_INFO(this->get_logger(),
                    "FULL SCAN COMPLETE! All %d waypoints processed.",
                    (int)scan_waypoints_.size());
        log_event("FULL SCAN COMPLETE");
        state_ = NavState::IDLE;
        nav_mode_ = "idle";
        break;
      }

      target_ = next_target;

      // Group collinear unvisited waypoints into a single path segment
      // to avoid start-stop slip between blocks.
      // Direction from car to the initial target:
      int dir_dx = (next_target.x > car_pos_.x) ? 1
                   : (next_target.x < car_pos_.x) ? -1 : 0;
      int dir_dy = (next_target.y > car_pos_.y) ? 1
                   : (next_target.y < car_pos_.y) ? -1 : 0;
      while (scan_wp_index_ < (int)scan_waypoints_.size()) {
        NavPoint wp = scan_waypoints_[scan_wp_index_];
        if (inBounds(wp) && grid_map_[wp.y][wp.x] == NAV_FREE &&
            !visited_[wp.y][wp.x]) {
          // Check if wp continues in the same direction from current target
          int wp_dx = wp.x - target_.x;
          int wp_dy = wp.y - target_.y;
          if (wp_dx == dir_dx && wp_dy == dir_dy) {
             target_ = wp;
             scan_wp_index_++;
          } else {
             break; // direction changed, stop grouping
          }
        } else {
          break; // wall or visited, stop grouping
        }
      }

      log_event("FULL_SCAN: Next target (" + std::to_string(target_.x) + "," +
                std::to_string(target_.y) + ") [wp " +
                std::to_string(scan_wp_index_) + "/" +
                std::to_string(scan_waypoints_.size()) + "]");

      // Edge case: car is already AT the target (e.g., it was traversed
      // as an intermediate path cell). Mark it visited immediately.
      if (car_pos_ == target_) {
        if (inBounds(car_pos_))
          visited_[car_pos_.y][car_pos_.x] = true;
        log_event("FULL_SCAN: Already at target (" + std::to_string(target_.x) +
                  "," + std::to_string(target_.y) +
                  ") — marking visited, advancing");
        // Stay in FULL_SCAN_PLANNING to pick the NEXT waypoint on next tick
        break;
      }

      state_ = NavState::PLANNING;
      break;
    }

    case NavState::STOPPED:
      moveRobot(0.0, 0.0);
      break;

    case NavState::RETURNING_TO_BASE: {
      // Issue 3: Navigate back to last_scan_good_pos_, then resume scanning.
      log_event("RETURNING_TO_BASE: planning path to (" +
                std::to_string(last_scan_good_pos_.x) + "," +
                std::to_string(last_scan_good_pos_.y) + ")");

      path_ = dijkstraPath(car_pos_, last_scan_good_pos_);

      if (path_.empty() || car_pos_ == last_scan_good_pos_) {
        // Already there or no path — just continue scanning
        log_event(
            "RETURNING_TO_BASE: already at base or no path, resuming scan");
        state_ = NavState::FULL_SCAN_PLANNING;
        break;
      }

      target_ = last_scan_good_pos_;
      path_index_ = 1;
      log_event("RETURNING_TO_BASE: path found (len=" +
                std::to_string(path_.size()) + "), heading back");
      // Use TURNING to execute the return path
      state_ = NavState::TURNING;
      turn_complete_ = false;
      turn_stable_count_ = 0;
      scan_wait_ = 0;
      scan_wait_log_count_ = 0;
      enc_reset_done_ = false; // fresh reset for return-to-base path
      // When we ARRIVE at last_scan_good_pos_, ARRIVED will update
      // last_scan_good_pos_ to itself (no-op) then go to FULL_SCAN_PLANNING
      break;
    }
    } // end switch
  }

  // ============================================================
  // JSON Status/Command I/O
  // ============================================================
  void writeStatusJson() {
    std::ofstream f(status_file_);
    if (!f.is_open())
      return;

    f << "{\n";
    f << "  \"state\": \"" << stateToString(state_) << "\",\n";
    f << "  \"mode\": \"" << nav_mode_ << "\",\n";
    f << "  \"position_set\": " << (position_set_ ? "true" : "false") << ",\n";
    f << "  \"car_x\": " << car_pos_.x << ",\n";
    f << "  \"car_y\": " << car_pos_.y << ",\n";
    f << "  \"heading\": " << std::fixed << std::setprecision(3) << current_yaw_
      << ",\n";
    f << "  \"map_zero_yaw\": " << std::fixed << std::setprecision(3)
      << map_zero_yaw_ << ",\n";
    f << "  \"target_x\": " << target_.x << ",\n";
    f << "  \"target_y\": " << target_.y << ",\n";
    f << "  \"map_rows\": " << map_rows_ << ",\n";
    f << "  \"map_cols\": " << map_cols_ << ",\n";

    // Map grid
    f << "  \"map\": [\n";
    for (int r = 0; r < map_rows_; r++) {
      f << "    [";
      for (int c = 0; c < map_cols_; c++) {
        f << grid_map_[r][c];
        if (c < map_cols_ - 1)
          f << ",";
      }
      f << "]";
      if (r < map_rows_ - 1)
        f << ",";
      f << "\n";
    }
    f << "  ],\n";

    // Path
    f << "  \"path\": [";
    for (size_t i = 0; i < path_.size(); i++) {
      f << "[" << path_[i].x << "," << path_[i].y << "]";
      if (i < path_.size() - 1)
        f << ",";
    }
    f << "],\n";
    f << "  \"path_index\": " << path_index_ << ",\n";

    // Front distance (for debug)
    f << "  \"front_dist\": " << std::fixed << std::setprecision(3)
      << front_dist_ << "\n";

    f << "}\n";
    f.close();
  }

  // Minimal JSON string extraction (no external JSON lib)
  std::string extractJsonString(const std::string &json,
                                const std::string &key) {
    std::string search = "\"" + key + "\"";
    size_t pos = json.find(search);
    if (pos == std::string::npos)
      return "";
    pos = json.find(":", pos);
    if (pos == std::string::npos)
      return "";
    pos = json.find("\"", pos + 1);
    if (pos == std::string::npos)
      return "";
    size_t end = json.find("\"", pos + 1);
    if (end == std::string::npos)
      return "";
    return json.substr(pos + 1, end - pos - 1);
  }

  int extractJsonInt(const std::string &json, const std::string &key) {
    std::string search = "\"" + key + "\"";
    size_t pos = json.find(search);
    if (pos == std::string::npos)
      return -1;
    pos = json.find(":", pos);
    if (pos == std::string::npos)
      return -1;
    pos++;
    while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t'))
      pos++;
    std::string num_str;
    if (pos < json.size() && json[pos] == '-') {
      num_str += '-';
      pos++;
    }
    while (pos < json.size() && std::isdigit(json[pos])) {
      num_str += json[pos];
      pos++;
    }
    if (num_str.empty() || num_str == "-")
      return -1;
    return std::stoi(num_str);
  }

  double extractJsonDouble(const std::string &json, const std::string &key) {
    std::string search = "\"" + key + "\"";
    size_t pos = json.find(search);
    if (pos == std::string::npos)
      return 0.0;
    pos = json.find(":", pos);
    if (pos == std::string::npos)
      return 0.0;
    pos++;
    while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t'))
      pos++;
    std::string num_str;
    if (pos < json.size() && json[pos] == '-') {
      num_str += '-';
      pos++;
    }
    while (pos < json.size() && (std::isdigit(json[pos]) || json[pos] == '.')) {
      num_str += json[pos];
      pos++;
    }
    if (num_str.empty() || num_str == "-" || num_str == ".")
      return 0.0;
    try {
      return std::stod(num_str);
    } catch (...) {
      return 0.0;
    }
  }

  void readCommandJson() {
    std::ifstream f(command_file_);
    if (!f.is_open())
      return;

    std::string content((std::istreambuf_iterator<char>(f)),
                        std::istreambuf_iterator<char>());
    f.close();

    if (content.empty())
      return;

    // Remove the command file after reading to avoid re-processing
    std::remove(command_file_.c_str());

    // Simple JSON parsing for our specific format
    // Expected: {"action":"navigate","target_x":5,"target_y":3}
    //       or: {"action":"full_scan"}
    //       or: {"action":"stop"}

    std::string action = extractJsonString(content, "action");

    if (action == "navigate") {
      int tx = extractJsonInt(content, "target_x");
      int ty = extractJsonInt(content, "target_y");
      if (tx >= 0 && ty >= 0) {
        RCLCPP_INFO(this->get_logger(), "Web command: navigate to (%d,%d)", tx,
                    ty);
        setTarget({tx, ty});
      }
    } else if (action == "full_scan") {
      RCLCPP_INFO(this->get_logger(), "Web command: full_scan");
      startFullScan();
    } else if (action == "stop") {
      RCLCPP_INFO(this->get_logger(), "Web command: stop");
      stopNavigation("Web command");
    } else if (action == "set_position") {
      int px = extractJsonInt(content, "pos_x");
      int py = extractJsonInt(content, "pos_y");
      double my = extractJsonDouble(content, "map_yaw");
      if (px >= 0 && py >= 0 && inBounds({px, py})) {
        car_pos_ = {px, py};
        position_set_ = true;
        map_zero_yaw_ = normalizeTarget(current_yaw_ - my);
        if (state_ == NavState::AWAITING_POSITION) {
          state_ = NavState::IDLE;
        }
        RCLCPP_INFO(this->get_logger(),
                    "Car position set to (%d,%d), map_zero_yaw_=%.2f", px, py,
                    map_zero_yaw_);
        log_event("Car position manually set to (" + std::to_string(px) + "," +
                  std::to_string(py) + ") with map_yaw=" + std::to_string(my) +
                  ", derived map_zero_yaw_=" + std::to_string(map_zero_yaw_));
      }
    }
  }

  // ============================================================
  // Timer callback
  // ============================================================
  void onTimer() {
    // Always write status and read commands, even when not active
    status_tick_count_++;
    if (status_tick_count_ >= status_write_ticks_) {
      writeStatusJson();
      status_tick_count_ = 0;
    }

    cmd_tick_count_++;
    if (cmd_tick_count_ >= cmd_read_ticks_) {
      readCommandJson();
      cmd_tick_count_ = 0;
    }

    if (!active_)
      return;

    // ── Pending reverse movement (axis-projected, monotonic) ───────────────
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
            std::to_string(reverse_dist_m_ - reverse_brake_margin_m_) + "m");
      }

      // Compute purely monotonic backward distance along the start heading
      double cos_h = std::cos(reverse_ref_yaw_);
      double sin_h = std::sin(reverse_ref_yaw_);
      double dx = enc_last_x_ - reverse_ref_x_;
      double dy = enc_last_y_ - reverse_ref_y_;
      // Project the movement vector onto the backward heading vector
      double backward_dist = -(dx * cos_h + dy * sin_h);

      double stop_at = reverse_dist_m_ - reverse_brake_margin_m_;
      if (stop_at < 0)
        stop_at = 0.0;

      if (backward_dist >= stop_at) {
        moveRobot(0.0, 0.0);
        // Ensure one final brake command takes effect before proceeding
        if (backward_dist > stop_at + 0.005) {
          reverse_active_ = false;
          log_event(
              "[REVERSE] Complete: backward_dist=" +
              std::to_string(backward_dist) +
              "m  target=" + std::to_string(reverse_dist_m_) +
              "m  front_start=" + std::to_string(reverse_front_dist_start_) +
              "m  front_now=" + std::to_string(front_dist_) + "  front_delta=" +
              std::to_string(front_dist_ - reverse_front_dist_start_) + "m");
          resetEncBlock(); // Snap reference at the exact completion point
        }
      } else {
        moveRobot(-speed_, 0.0); // Drive backward straight
      }
      return; // Intercept state machine while reversing
    }

    stateMachineStep();
  }

  // ============================================================
  // Members
  // ============================================================

  // Parameters
  double speed_;
  double min_safe_dist_;
  double min_safe_dist_side_;
  double min_safe_dist_front_;
  double oneblock_dist_m_straight_; // metres per cardinal block
  double oneblock_dist_m_diagonal_; // metres per diagonal block (= straight *
                                    // sqrt(2))
  double overshoot_tolerance_; // fraction; if enc_dist >= (1-tol)*required at
                               // arrival, round up
  double overshoot_ignore_ratio_ =
      0.10; // if overshoot < this fraction of oneblock, discard it
  int noise_tolerance_;
  int obstacle_confirm_ticks_;
  int scan_wait_ticks_;
  double turn_penalty_;
  int status_write_ticks_;
  int cmd_read_ticks_;
  double yaw_tolerance_;
  double imu_log_delta_;
  double heading_correction_kp_;
  double heading_max_correction_;
  bool use_proportional_turn_;
  double turn_kp_;
  double turn_max_vel_;
  double turn_min_vel_;
  double turn_creep_zone_;
  double turn_creep_vel_;
  int turn_stable_ticks_ =
      5; // consecutive ticks within yaw_tolerance before turn is confirmed
  std::string map_file_;
  std::string status_file_;
  std::string command_file_;

  // IMU / heading
  double current_yaw_;
  double last_logged_yaw_;
  double target_yaw_;
  double heading_lock_yaw_;
  bool heading_locked_;
  bool turn_complete_;
  double map_zero_yaw_ = 0.0;

  // Sensor distances
  double front_dist_;
  double front_left_dist_;
  double front_right_dist_;
  double left_dist_;
  double right_dist_;

  // Map data
  std::vector<std::vector<int>> raw_map_;
  std::vector<std::vector<int>> grid_map_; // trimmed
  int map_rows_ = 0;
  int map_cols_ = 0;
  int trim_offset_r_ = 0;
  int trim_offset_c_ = 0;

  // Navigation state
  NavState state_;
  NavState prev_state_;
  bool active_;
  bool position_set_;
  NavPoint car_pos_{0, 0};
  NavPoint target_{-1, -1};
  std::vector<NavPoint> path_;
  int path_index_;
  bool is_diagonal_;

  // Full scan (lawn-mower waypoints)
  std::vector<std::vector<bool>> visited_;
  std::string nav_mode_;
  int scan_start_row_ = 0;
  std::vector<NavPoint> scan_waypoints_;
  int scan_wp_index_ = 0;
  NavPoint last_scan_good_pos_{-1, -1}; // last successfully reached scan target
  int consec_failed_wps_ =
      0; // consecutive unreachable waypoints (for Bug 3 threshold)

  // Counters
  int ticks_log_count_ = 0; // for MOVING log rate-limiting (replaces ticks_)
  int ticks_; // kept for servo/scan wait loops unchanged by this refactor
  int blocks_moved_;
  int obstacle_confirm_count_;
  int status_tick_count_;

  // Overshoot reversal state variables (mapper-parity).
  bool reverse_active_ = false;
  bool reverse_enc_armed_ = false;
  double reverse_dist_m_ = 0.0;
  double reverse_ref_x_ = 0.0;
  double reverse_ref_y_ = 0.0;
  double reverse_ref_yaw_ = 0.0;
  double reverse_front_dist_start_ = 0.0;

  int cmd_tick_count_;
  int scan_wait_;
  int scan_wait_log_count_ = 0;

  // Turn stability counter (ported from
  // ultra_mapper::performImuTurnProportional)
  int turn_stable_count_ =
      0; // consecutive ticks within yaw_tolerance_ (current)

  // SENSOR_SNAPSHOT rate-limiting (ported from ultra_mapper)
  double snapshot_last_[5] = {-999.0, -999.0, -999.0, -999.0,
                              -999.0}; // F,FL,FR,L,R
  int snapshot_tick_ = 0;

  // Encoder state (mirrors ultra_mapper pattern)
  double enc_ref_x_ = 0.0;
  double enc_ref_y_ = 0.0;
  double enc_last_x_ = 0.0;
  double enc_last_y_ = 0.0;
  double enc_dist_ = 0.0;
  double forward_overshoot_ = 0.0; // Populated by coast_dist_m at each TURNING.
  bool prev_block_completed_ =
      false; // True if the previous block was fully completed (not interrupted
             // by obstacle).
  bool enc_valid_ = false;
  bool enc_reset_done_ =
      false; // guard: enc reset fires exactly once per TURNING→MOVING

  // Coasting parameters
  double forward_brake_margin_m_ =
      0.010; // fire block commit this early to absorb forward coast
  double reverse_brake_margin_m_ =
      0.015; // stop reverse this early to absorb reverse coast
  int turn_timeout_ticks_ = 300; // ticks before TURNING is declared stuck

  // ROS2 interfaces
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr servo_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr nav_status_pub_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_front_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_front_left_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_front_right_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_left_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_right_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr start_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr target_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  rclcpp::TimerBase::SharedPtr timer_;
}; // class UltraNav
