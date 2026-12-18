#ifndef ULTRA_MAP_SIM_ULTRA_ROS_BRIDGE_HPP
#define ULTRA_MAP_SIM_ULTRA_ROS_BRIDGE_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include "ultra_api.h"
#include "ultra_config.h"
#include "ultra_hal.h"
#include "ultra_status.h"
#include "ultra_types.h"

#include "ultra_map_sim/ros_hal_helpers.hpp"
#include "ultra_map_sim/ros_json.hpp"
#include "ultra_map_sim/ros_web_server.hpp"

namespace ultra_ros {

/* Unified ROS 2 + Gazebo Hardware Abstraction adapter around portable core/ SLAM API.
 * Replaces both legacy ultra_mapper_node and ultra_nav_node while serving the 4-tab
 * WebSocket + HTTP UI on `web_port` (default 8081). */
class UltraRosBridge : public rclcpp::Node {
public:
  explicit UltraRosBridge(const rclcpp::NodeOptions &opts = rclcpp::NodeOptions())
      : Node("ultra_ros_bridge", opts) {
    ultra_config_default(&cfg_);
    declareAndLoadParameters();
    initCoreApi();
    initRosInterfaces();
    initWebServer();
    initTimer();

    RCLCPP_INFO(get_logger(),
                "UltraRosBridge started: timer=%dms web_port=%d map_size=%u oneblock=%.2fm",
                timer_ms_, static_cast<int>(web_port_),
                static_cast<unsigned>(cfg_.map_size), cfg_.oneblock_dist_m);
  }

  ~UltraRosBridge() override {
    web_.stop();
    publishZeroCmdVel();
    std::lock_guard<std::mutex> lk(mu_);
    ultra_nav_free();
    ultra_map_free();
  }

private:
  /* ── Static C HAL trampolines for ultra_hal_t ────────────────────────────── */
  static float halReadDistanceTrampoline(void *user, ultra_sensor_id_t id) {
    return user ? static_cast<UltraRosBridge *>(user)->halReadDistance(id) : 10.0f;
  }
  static float halReadYawTrampoline(void *user) {
    return user ? static_cast<UltraRosBridge *>(user)->halReadYaw() : 0.0f;
  }
  static float halReadOdomTrampoline(void *user) {
    return user ? static_cast<UltraRosBridge *>(user)->halReadOdom() : 0.0f;
  }
  static void halSetVelocityTrampoline(void *user, float lin, float ang) {
    if (user) static_cast<UltraRosBridge *>(user)->halSetVelocity(lin, ang);
  }
  static void halLogLineTrampoline(void *user, const char *line) {
    if (user) static_cast<UltraRosBridge *>(user)->halLogLine(line);
  }
  static void halMapChunkTrampoline(void *user, int32_t gx, int32_t gy, bool horiz,
                                    int32_t n, const uint8_t *vals) {
    if (user) static_cast<UltraRosBridge *>(user)->halMapChunk(gx, gy, horiz, n, vals);
  }
  static bool halHybridCanSendTrampoline(void *user) {
    return user ? static_cast<UltraRosBridge *>(user)->halHybridCanSend() : false;
  }
  static bool halRegionFetchTrampoline(void *user, int32_t gx, int32_t gy, bool horiz,
                                       int32_t n, uint8_t *out) {
    return user ? static_cast<UltraRosBridge *>(user)->halRegionFetch(gx, gy, horiz, n, out) : false;
  }

  /* ── ROS Parameters ──────────────────────────────────────────────────────── */
  void declareAndLoadParameters() {
#define XF(n)                                                                                      \
  cfg_.n = static_cast<float>(                                                                     \
      declare_parameter<double>(#n, static_cast<double>(cfg_.n)));
#define XU(n)                                                                                      \
  cfg_.n = static_cast<decltype(cfg_.n)>(                                                          \
      declare_parameter<int64_t>(#n, static_cast<int64_t>(cfg_.n)));
#define XB(n)                                                                                      \
  cfg_.n = declare_parameter<bool>(#n, cfg_.n);
#define XI(n)                                                                                      \
  cfg_.n = static_cast<decltype(cfg_.n)>(                                                          \
      declare_parameter<int64_t>(#n, static_cast<int64_t>(cfg_.n)));
    ULTRA_ROS_CFG_FIELDS(XF, XU, XB, XI)
#undef XF
#undef XU
#undef XB
#undef XI
    normalizeConfigUnits(cfg_);

    timer_ms_ = static_cast<int>(declare_parameter<int>("timer_ms", 50));
    web_enable_ = declare_parameter<bool>("web_enable", true);
    web_port_ = static_cast<uint16_t>(declare_parameter<int>("web_port", 8081));
    web_root_ = declare_parameter<std::string>("web_root", "");
    if (web_root_.empty()) {
      try {
        web_root_ = ament_index_cpp::get_package_share_directory("ultra_map_sim") + "/web";
      } catch (const std::exception &e) {
        RCLCPP_WARN(get_logger(), "Could not resolve share/ultra_map_sim/web: %s", e.what());
      }
    }

    const std::string map_mode = declare_parameter<std::string>("mapping_mode", "offline");
    cfg_.mapping_mode =
        (map_mode == "hybrid") ? ULTRA_MODE_MAP_HYBRID : ULTRA_MODE_MAP_OFFLINE;

    startup_mode_ = declare_parameter<std::string>("startup_mode", "idle");
    autostart_ = declare_parameter<bool>("autostart", false);
    if (autostart_ && startup_mode_ == "idle") startup_mode_ = "map";
    pending_autostart_map_ = (startup_mode_ == "map");
    pending_autostart_nav_ = (startup_mode_ == "nav");

    map_file_ = declare_parameter<std::string>("map_file", "map_output.txt");
    auto_save_map_ = declare_parameter<bool>("auto_save_map", true);
    map_frame_ = declare_parameter<std::string>("map_frame", "odom");

    cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu");
    us_topics_[US_FRONT] = declare_parameter<std::string>("us_front_topic", "/us/front");
    us_topics_[US_FRONT_LEFT] =
        declare_parameter<std::string>("us_front_left_topic", "/us/front_left");
    us_topics_[US_FRONT_RIGHT] =
        declare_parameter<std::string>("us_front_right_topic", "/us/front_right");
    us_topics_[US_LEFT] = declare_parameter<std::string>("us_left_topic", "/us/left");
    us_topics_[US_RIGHT] = declare_parameter<std::string>("us_right_topic", "/us/right");

    start_mapping_topic_ =
        declare_parameter<std::string>("start_mapping_topic", "/start_mapping");
    start_nav_topic_ = declare_parameter<std::string>("start_nav_topic", "/start_nav");
    nav_target_topic_ = declare_parameter<std::string>("nav_target_topic", "/nav_target");
    nav_status_topic_ = declare_parameter<std::string>("nav_status_topic", "/nav_status");
    estop_topic_ = declare_parameter<std::string>("estop_topic", "/estop");
    pause_topic_ = declare_parameter<std::string>("pause_topic", "/pause_slam");
    occupancy_grid_topic_ =
        declare_parameter<std::string>("occupancy_grid_topic", "/ultra_map");
    planned_path_topic_ =
        declare_parameter<std::string>("planned_path_topic", "/planned_path");

    inline_steering_enable_ = declare_parameter<bool>("inline_steering_enable", true);
    linear_vel_scale_ =
        static_cast<float>(declare_parameter<double>("linear_vel_scale", 1.0));
    angular_vel_scale_ =
        static_cast<float>(declare_parameter<double>("angular_vel_scale", 1.0));
    sensor_open_range_m_ =
        static_cast<float>(declare_parameter<double>("sensor_open_range_m", 10.0));
    sensor_max_range_m_ =
        static_cast<float>(declare_parameter<double>("sensor_max_range_m", 4.0));
    sensor_min_valid_m_ =
        static_cast<float>(declare_parameter<double>("sensor_min_valid_m", 0.02));
    zero_yaw_on_map_start_ = declare_parameter<bool>("zero_yaw_on_map_start", true);
    hybrid_require_client_ = declare_parameter<bool>("hybrid_require_client", true);

    drift_odom_m_per_m_ =
        declare_parameter<double>("drift_inject_odom_m_per_m", 0.0);
    drift_yaw_rad_per_m_ =
        declare_parameter<double>("drift_inject_yaw_rad_per_m", 0.0);

    nav_start_x_ = declare_parameter<int>("nav_start_x", -1);
    nav_start_y_ = declare_parameter<int>("nav_start_y", -1);
    nav_start_yaw_rad_ =
        static_cast<float>(declare_parameter<double>("nav_start_yaw_rad", 0.0));
    nav_coverage_on_start_ = declare_parameter<bool>("nav_coverage_on_start", false);

    range_cache_.fill(sensor_open_range_m_);
  }

  void initCoreApi() {
    ultra_hal_t hal{};
    hal.user = this;
    hal.read_distance_m = &UltraRosBridge::halReadDistanceTrampoline;
    hal.read_yaw_rad = &UltraRosBridge::halReadYawTrampoline;
    hal.read_odom_m = &UltraRosBridge::halReadOdomTrampoline;
    hal.set_velocity = &UltraRosBridge::halSetVelocityTrampoline;
    hal.log_line = &UltraRosBridge::halLogLineTrampoline;
    hal.map_chunk = &UltraRosBridge::halMapChunkTrampoline;
    hal.hybrid_can_send = &UltraRosBridge::halHybridCanSendTrampoline;
    hal.region_fetch = &UltraRosBridge::halRegionFetchTrampoline;

    if (!ultra_begin(&cfg_, &hal)) {
      RCLCPP_FATAL(get_logger(), "ultra_begin() failed");
      throw std::runtime_error("ultra_begin() failed");
    }
  }

  void initRosInterfaces() {
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
    nav_status_pub_ = create_publisher<std_msgs::msg::String>(nav_status_topic_, 10);
    grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        occupancy_grid_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());
    path_pub_ = create_publisher<nav_msgs::msg::Path>(planned_path_topic_, 10);

    auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
    for (int i = 0; i < US_COUNT; ++i) {
      const auto sid = static_cast<ultra_sensor_id_t>(i);
      us_subs_[i] = create_subscription<sensor_msgs::msg::LaserScan>(
          us_topics_[i], sensor_qos,
          [this, sid](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
            onScan(sid, msg);
          });
    }

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, sensor_qos,
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) { onImu(msg); });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) { onOdom(msg); });

    start_map_sub_ = create_subscription<std_msgs::msg::Bool>(
        start_mapping_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) { onStartMappingTopic(msg); });
    start_nav_sub_ = create_subscription<std_msgs::msg::Bool>(
        start_nav_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) { onStartNavTopic(msg); });
    nav_target_sub_ = create_subscription<std_msgs::msg::Int32MultiArray>(
        nav_target_topic_, 10,
        [this](const std_msgs::msg::Int32MultiArray::SharedPtr msg) { onNavTargetTopic(msg); });
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
        estop_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) { onEstopTopic(msg); });
    pause_sub_ = create_subscription<std_msgs::msg::Bool>(
        pause_topic_, 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) { onPauseTopic(msg); });
  }

  void initWebServer() {
    if (!web_enable_) return;
    web_.setHttpHandler([this](const HttpRequest &req) { return handleHttp(req); });
    web_.setWsHandlers(
        [this](int cid) { onWsConnect(cid); },
        [this](int cid, const std::string &payload) { onWsMessage(cid, payload); },
        [this](int cid) { onWsDisconnect(cid); });
    if (!web_.start(web_port_, web_root_)) {
      RCLCPP_ERROR(get_logger(), "Failed to start Web HTTP/WS server on port %u",
                   static_cast<unsigned>(web_port_));
    } else {
      RCLCPP_INFO(get_logger(), "Web Dashboard listening on http://localhost:%u/ (root=%s)",
                  static_cast<unsigned>(web_port_), web_root_.c_str());
    }
  }

  void initTimer() {
    const auto period = std::chrono::milliseconds(std::max(10, timer_ms_));
    timer_ = rclcpp::create_timer(this, get_clock(), period, [this]() { onTimer(); });
  }

  /* ── Time & Pose Helpers ─────────────────────────────────────────────────── */
  double nowSec() const { return this->now().seconds(); }

  float computeLogicalYaw() const {
    const double rel = normalizeAngleRad(raw_imu_yaw_ - yaw_zero_ + drift_yaw_bias_);
    return static_cast<float>(rel);
  }

  void rezeroLocalPoseLocked() {
    if (imu_received_) yaw_zero_ = raw_imu_yaw_;
    odom_m_ = 0.0;
    drift_odom_bias_ = 0.0;
    drift_yaw_bias_ = 0.0;
    yaw_ = computeLogicalYaw();
  }

  /* ── ROS Subscribers ─────────────────────────────────────────────────────── */
  void onScan(ultra_sensor_id_t sid, const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    if (!msg) return;
    const float r = reduceScanRanges(
        msg->ranges.data(), msg->ranges.size(), msg->range_min, msg->range_max,
        sensor_min_valid_m_, sensor_max_range_m_, sensor_open_range_m_);
    std::lock_guard<std::mutex> lk(mu_);
    range_cache_[sid] = r;
  }

  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg) {
    if (!msg) return;
    const double yaw = quatToYawRad(msg->orientation.x, msg->orientation.y,
                                    msg->orientation.z, msg->orientation.w);
    std::lock_guard<std::mutex> lk(mu_);
    raw_imu_yaw_ = yaw;
    if (!imu_received_) {
      imu_received_ = true;
      yaw_zero_ = yaw;
    }
    yaw_ = computeLogicalYaw();
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    if (!msg) return;
    const double x = msg->pose.pose.position.x;
    const double y = msg->pose.pose.position.y;
    const double body_yaw = quatToYawRad(
        msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);

    std::lock_guard<std::mutex> lk(mu_);
    if (!odom_received_) {
      odom_received_ = true;
      prev_odom_x_ = start_odom_x_ = x;
      prev_odom_y_ = start_odom_y_ = y;
      return;
    }
    const double ds = forwardOdomDeltaM(x - prev_odom_x_, y - prev_odom_y_, body_yaw);
    prev_odom_x_ = x;
    prev_odom_y_ = y;
    odom_m_ += ds;
    if (drift_odom_m_per_m_ != 0.0) drift_odom_bias_ += ds * drift_odom_m_per_m_;
    if (drift_yaw_rad_per_m_ != 0.0) drift_yaw_bias_ += std::fabs(ds) * drift_yaw_rad_per_m_;
  }

  void onStartMappingTopic(const std_msgs::msg::Bool::SharedPtr msg) {
    if (!msg) return;
    std::lock_guard<std::mutex> lk(mu_);
    if (msg->data) {
      startMappingLocked(cfg_.mapping_mode == ULTRA_MODE_MAP_HYBRID);
    } else {
      stopMappingLocked();
    }
  }

  void onStartNavTopic(const std_msgs::msg::Bool::SharedPtr msg) {
    if (!msg) return;
    std::lock_guard<std::mutex> lk(mu_);
    if (msg->data) {
      std::string err;
      if (!enterNavModePreferCurrentOrFileLocked(err)) {
        RCLCPP_WARN(get_logger(), "/start_nav failed: %s", err.c_str());
        return;
      }
      if (nav_start_x_ >= 0 && nav_start_y_ >= 0) {
        ultra_nav_set_position(nav_start_x_, nav_start_y_, nav_start_yaw_rad_);
      }
      if (nav_coverage_on_start_) {
        nav_coverage_ = ultra_nav_start_scan();
      }
    } else {
      stopNavLocked();
    }
  }

  void onNavTargetTopic(const std_msgs::msg::Int32MultiArray::SharedPtr msg) {
    if (!msg || msg->data.size() < 2) return;
    std::lock_guard<std::mutex> lk(mu_);
    if (!nav_mode_) {
      std::string err;
      if (!enterNavModePreferCurrentOrFileLocked(err)) {
        RCLCPP_WARN(get_logger(), "/nav_target failed to enter nav: %s", err.c_str());
        return;
      }
    }
    int tx = msg->data[0], ty = msg->data[1];
    if (msg->data.size() >= 4) {
      ultra_nav_set_position(msg->data[0], msg->data[1], nav_start_yaw_rad_);
      tx = msg->data[2];
      ty = msg->data[3];
    }
    if (ultra_nav_set_target(tx, ty)) {
      nav_target_x_ = tx;
      nav_target_y_ = ty;
      nav_have_target_ = true;
      nav_coverage_ = false;
      emitLogLocked("info", "NAV", "Topic target (%d,%d) started", tx, ty);
    } else {
      RCLCPP_WARN(get_logger(), "/nav_target (%d,%d) rejected", tx, ty);
    }
  }

  void onEstopTopic(const std_msgs::msg::Bool::SharedPtr msg) {
    if (!msg) return;
    std::lock_guard<std::mutex> lk(mu_);
    if (msg->data) latchEstopLocked();
    else {
      ultra_clear_estop();
      emitLogLocked("info", "SYS", "E-stop cleared via /estop topic");
    }
  }

  void onPauseTopic(const std_msgs::msg::Bool::SharedPtr msg) {
    if (!msg) return;
    std::lock_guard<std::mutex> lk(mu_);
    if (msg->data) {
      ultra_request_pause();
      emitLogLocked("info", "SYS", "Cooperative pause requested");
    } else {
      ultra_resume();
      emitLogLocked("info", "SYS", "SLAM resumed");
    }
  }

  /* ── HAL Callback Implementations (called under mu_) ───────────────────────── */
  float halReadDistance(ultra_sensor_id_t id) const {
    if (id >= US_COUNT) return sensor_open_range_m_;
    return range_cache_[id];
  }
  float halReadYaw() const { return yaw_; }
  float halReadOdom() const { return static_cast<float>(odom_m_ + drift_odom_bias_); }

  void halSetVelocity(float lin, float ang) {
    tick_lin_ = lin;
    tick_ang_ = ang;
  }

  void halLogLine(const char *line) {
    if (!line || !*line) return;
    RCLCPP_INFO(get_logger(), "[CORE] %s", line);
    ultra_status_t st{};
    ultra_get_status(&st);
    const char *tag = (st.mode == ULTRA_MODE_NAV) ? "NAV" : "MAP";
    if (web_.wsClientCount() > 0) {
      web_.broadcast(buildLogJson(nowSec(), "info", tag, line).dump());
    }
  }

  void halMapChunk(int32_t gx, int32_t gy, bool horiz, int32_t n, const uint8_t *vals) {
    hybrid_cache_.applyChunk(gx, gy, horiz, n, vals);
    const size_t clients = web_.wsClientCount();
    RCLCPP_INFO(get_logger(),
                "[HYBRID] flush seq=%lu %s gx=%d gy=%d n=%d clients=%zu unacked=%d",
                static_cast<unsigned long>(hy_seq_), horiz ? "ROW" : "COL",
                gx, gy, n, clients, hy_unacked_);
    if (clients == 0) return;
    web_.broadcast(buildMapChunkJson(hy_seq_, gx, gy, horiz, n, vals).dump());
    ++hy_seq_;
    ++hy_unacked_;
  }

  bool halHybridCanSend() const {
    if (hybrid_require_client_ && web_.wsClientCount() == 0) return false;
    return hy_unacked_ < kHybridMaxUnacked;
  }

  bool halRegionFetch(int32_t gx, int32_t gy, bool horiz, int32_t n, uint8_t *out) {
    if (!out || n <= 0) return false;
    if (reg_reply_ready_ && reg_req_gx_ == gx && reg_req_gy_ == gy &&
        reg_req_horiz_ == horiz && reg_req_n_ == n &&
        static_cast<int32_t>(reg_reply_cells_.size()) >= n) {
      std::memcpy(out, reg_reply_cells_.data(), static_cast<size_t>(n));
      reg_reply_ready_ = false;
      reg_req_pending_ = false;
      RCLCPP_INFO(get_logger(),
                  "[HYBRID] region_fetch HIT %s gx=%d gy=%d n=%d",
                  horiz ? "ROW" : "COL", gx, gy, n);
      return true;
    }
    if (web_.wsClientCount() == 0) {
      if (!hybrid_require_client_) {
        const bool ok = hybrid_cache_.fetchLine(gx, gy, horiz, n, out);
        RCLCPP_INFO(get_logger(),
                    "[HYBRID] region_fetch LOCAL_CACHE %s gx=%d gy=%d n=%d ok=%d",
                    horiz ? "ROW" : "COL", gx, gy, n, ok ? 1 : 0);
        return ok;
      }
      return false;
    }
    if (!reg_req_pending_ || reg_req_gx_ != gx || reg_req_gy_ != gy ||
        reg_req_horiz_ != horiz || reg_req_n_ != n) {
      reg_req_pending_ = true;
      reg_reply_ready_ = false;
      reg_req_gx_ = gx;
      reg_req_gy_ = gy;
      reg_req_horiz_ = horiz;
      reg_req_n_ = n;
      const uint32_t seq = reg_req_seq_++;
      web_.broadcast(buildRegionRequestJson(seq, gx, gy, horiz, n).dump());
      RCLCPP_INFO(get_logger(),
                  "[HYBRID] region_request seq=%lu %s gx=%d gy=%d n=%d",
                  static_cast<unsigned long>(seq), horiz ? "ROW" : "COL", gx, gy, n);
    }
    return false;
  }

  /* ── Mode Transitions & Control Actions (called under mu_) ───────────────── */
  bool startMappingLocked(bool hybrid) {
    ultra_clear_estop();
    calib_.stop();
    nav_mode_ = false;
    nav_have_target_ = false;
    nav_coverage_ = false;
    nav_from_current_map_ = false;
    if (zero_yaw_on_map_start_) rezeroLocalPoseLocked();
    if (odom_received_) {
      start_odom_x_ = prev_odom_x_;
      start_odom_y_ = prev_odom_y_;
    }

    if (hybrid) {
      const uint16_t bc = cfg_.hybrid_band_cols ? cfg_.hybrid_band_cols : 512;
      hy_seq_ = 0;
      hy_unacked_ = 0;
      reg_req_pending_ = false;
      reg_reply_ready_ = false;
      ex_plan_pending_ = false;
      hybrid_cache_.begin();
      delta_tracker_.reset();
      if (web_.wsClientCount() > 0) {
        web_.broadcast(buildMapMetaJson(cfg_.oneblock_dist_m, bc).dump());
      }
      const bool ok = ultra_hybrid_begin(bc);
      RCLCPP_INFO(get_logger(),
                  "[HYBRID] begin band=%ux3 require_client=%s ok=%d",
                  static_cast<unsigned>(bc),
                  hybrid_require_client_ ? "true" : "false", ok ? 1 : 0);
      mapping_ = ok;
      hy_active_ = ok;
      emitLogLocked(ok ? "info" : "error", "MAP",
                    ok ? "Hybrid mapping started (band_cols=%u)" : "Hybrid begin failed",
                    static_cast<unsigned>(bc));
      return ok;
    }

    hybrid_cache_.clear();
    delta_tracker_.reset();
    if (!ultra_map_alloc(cfg_.map_size)) {
      emitLogLocked("error", "MAP", "ultra_map_alloc(%u) failed",
                    static_cast<unsigned>(cfg_.map_size));
      return false;
    }
    ultra_set_mode(ULTRA_MODE_MAP_OFFLINE);
    mapping_ = true;
    hy_active_ = false;
    emitLogLocked("info", "MAP", "Offline mapping started (map_size=%u)",
                  static_cast<unsigned>(cfg_.map_size));
    return true;
  }

  void stopMappingLocked() {
    if (auto_save_map_) saveActiveMapLocked();
    ultra_set_mode(ULTRA_MODE_IDLE);
    if (hy_active_) {
      hybrid_cache_.finish();
      if (web_.wsClientCount() > 0) web_.broadcast("{\"type\":\"map_done\"}");
    }
    mapping_ = false;
    hy_active_ = false;
    calib_.stop();
    publishZeroCmdVel();
    emitLogLocked("info", "MAP", "Mapping stopped");
  }

  bool enterNavModeWithCurrentMapLocked(std::string &err) {
    bool ok = ultra_nav_use_current_map();
    if (!ok && !hybrid_cache_.empty()) {
      const std::string ascii = hybrid_cache_.toAscii();
      if (!ascii.empty()) ok = ultra_nav_load_map(ascii.c_str());
    }
    if (!ok) {
      err = "no on-device map";
      return false;
    }
    ultra_set_mode(ULTRA_MODE_NAV);
    mapping_ = false;
    hy_active_ = false;
    calib_.stop();
    nav_mode_ = true;
    nav_from_current_map_ = true;
    nav_have_target_ = false;
    nav_coverage_ = false;
    delta_tracker_.reset();
    emitLogLocked("info", "NAV", "Entered NAV mode using current mapped grid");
    return true;
  }

  bool enterNavModePreferCurrentOrFileLocked(std::string &err) {
    if (enterNavModeWithCurrentMapLocked(err)) return true;
    if (map_file_.empty()) {
      err = "no map in memory and map_file is empty";
      return false;
    }
    std::ifstream ifs(map_file_);
    if (!ifs.is_open()) {
      err = "cannot open map_file: " + map_file_;
      return false;
    }
    std::ostringstream ss;
    ss << ifs.rdbuf();
    if (!ultra_nav_load_map(ss.str().c_str())) {
      err = "ultra_nav_load_map rejected file: " + map_file_;
      return false;
    }
    ultra_set_mode(ULTRA_MODE_NAV);
    mapping_ = false;
    hy_active_ = false;
    calib_.stop();
    nav_mode_ = true;
    nav_from_current_map_ = false;
    nav_have_target_ = false;
    nav_coverage_ = false;
    delta_tracker_.reset();
    emitLogLocked("info", "NAV", "Loaded nav map from %s", map_file_.c_str());
    return true;
  }

  void stopNavLocked() {
    ultra_nav_stop();
    ultra_nav_free();
    nav_mode_ = false;
    nav_have_target_ = false;
    nav_coverage_ = false;
    publishZeroCmdVel();
    emitLogLocked("info", "NAV", "Navigation stopped");
  }

  void latchEstopLocked() {
    ultra_estop();
    mapping_ = false;
    hy_active_ = false;
    nav_mode_ = false;
    calib_.stop();
    jog_until_sec_ = 0.0;
    publishZeroCmdVel();
    if (web_.wsClientCount() > 0) {
      web_.broadcast(buildEventJson("estop_latched").dump());
      web_.broadcast(buildLogJson(nowSec(), "error", "SYS", "E-STOP latched").dump());
    }
    RCLCPP_ERROR(get_logger(), "E-STOP latched — all motion halted");
  }

  bool saveActiveMapLocked() {
    if (map_file_.empty()) return false;
    std::string ascii;
    uint16_t w = 0, h = 0;
    const uint8_t *g = ultra_get_grid_packed(&w, &h);
    if (g && w > 0 && h > 0) ascii = packedGridToAscii(g, w, h);
    else if (!hybrid_cache_.empty()) ascii = hybrid_cache_.toAscii();
    if (ascii.empty()) return false;

    std::ofstream ofs(map_file_);
    if (!ofs.is_open()) {
      RCLCPP_WARN(get_logger(), "Failed to write map_file '%s'", map_file_.c_str());
      return false;
    }
    ofs << ascii;
    RCLCPP_INFO(get_logger(), "Saved map to '%s'", map_file_.c_str());
    return true;
  }

  /* ── 20 Hz Main Bridge Tick ──────────────────────────────────────────────── */
  void onTimer() {
    std::lock_guard<std::mutex> lk(mu_);
    const double t_sec = nowSec();

    if (pending_autostart_map_ && imu_received_ && odom_received_) {
      pending_autostart_map_ = false;
      startMappingLocked(cfg_.mapping_mode == ULTRA_MODE_MAP_HYBRID);
    } else if (pending_autostart_nav_ && imu_received_ && odom_received_) {
      pending_autostart_nav_ = false;
      std::string err;
      if (enterNavModePreferCurrentOrFileLocked(err)) {
        if (nav_start_x_ >= 0 && nav_start_y_ >= 0) {
          ultra_nav_set_position(nav_start_x_, nav_start_y_, nav_start_yaw_rad_);
        }
        if (nav_coverage_on_start_) nav_coverage_ = ultra_nav_start_scan();
      } else {
        RCLCPP_WARN(get_logger(), "startup_mode=nav skipped: %s", err.c_str());
      }
    }

    tick_lin_ = 0.0f;
    tick_ang_ = 0.0f;
    ultra_update();

    if (hy_active_) {
      int32_t egx = 0, egy = 0, edir = -1;
      float efront = 0.0f;
      if (ultra_hybrid_explore_needs_plan(&egx, &egy, &edir, &efront) && !ex_plan_pending_) {
        if (web_.wsClientCount() > 0) {
          ex_plan_pending_ = true;
          const uint32_t seq = ex_plan_seq_++;
          web_.broadcast(buildExplorePlanRequestJson(seq, egx, egy, edir, efront).dump());
          RCLCPP_INFO(get_logger(),
                      "[HYBRID] explore_plan_request seq=%lu cell=(%d,%d) dir=%d F=%.2f",
                      static_cast<unsigned long>(seq), egx, egy, edir, efront);
        }
      }
    }

    if (nav_mode_ && ultra_nav_is_hybrid()) {
      int32_t ux = 0, uy = 0;
      uint8_t uv = 0;
      while (ultra_nav_hybrid_take_cell_update(&ux, &uy, &uv)) {
        if (web_.wsClientCount() > 0) {
          web_.broadcast(buildNavCellUpdateJson(ux, uy, uv).dump());
        }
        RCLCPP_INFO(get_logger(), "[HYBRID-NAV] cell_update (%d,%d) val=%u",
                    ux, uy, static_cast<unsigned>(uv));
      }
      int32_t wcx = 0, wcy = 0, wr = 0;
      if (ultra_nav_hybrid_needs_window(&wcx, &wcy, &wr) && !nav_win_pending_) {
        if (web_.wsClientCount() > 0) {
          nav_win_pending_ = true;
          const uint32_t seq = nav_win_seq_++;
          web_.broadcast(buildNavWindowRequestJson(seq, wcx, wcy, wr).dump());
          RCLCPP_INFO(get_logger(), "[HYBRID-NAV] window_request seq=%lu center=(%d,%d) r=%d",
                      static_cast<unsigned long>(seq), wcx, wcy, wr);
        }
      }
      int32_t pmode = 0, pcx = 0, pcy = 0, ptx = -1, pty = -1;
      if (ultra_nav_hybrid_needs_plan(&pmode, &pcx, &pcy, &ptx, &pty) && !nav_plan_pending_) {
        if (web_.wsClientCount() > 0) {
          nav_plan_pending_ = true;
          const uint32_t seq = nav_plan_seq_++;
          web_.broadcast(buildNavPlanRequestJson(seq, pmode, pcx, pcy, ptx, pty).dump());
          RCLCPP_INFO(get_logger(),
                      "[HYBRID-NAV] plan_request seq=%lu mode=%d car=(%d,%d) target=(%d,%d)",
                      static_cast<unsigned long>(seq), pmode, pcx, pcy, ptx, pty);
        }
      }
    }

    ultra_status_t st{};
    ultra_get_status(&st);

    if (st.estopped) {
      tick_lin_ = 0.0f;
      tick_ang_ = 0.0f;
    } else if (!mapping_ && !nav_mode_ && st.mode == ULTRA_MODE_IDLE) {
      if (t_sec < jog_until_sec_) {
        tick_lin_ = jog_lin_;
        tick_ang_ = jog_ang_;
      } else if (calib_.active()) {
        std::string done_msg;
        const bool done = calib_.step(halReadOdom(), halReadYaw(), t_sec, cfg_,
                                      tick_lin_, tick_ang_, done_msg);
        if (done && !done_msg.empty()) emitLogLocked("info", "CALIB", "%s", done_msg.c_str());
      }
    }

    publishShapedCmdVel(tick_lin_, tick_ang_);
    handleStateTransitionsAndEventsLocked(st, t_sec);

    if (++broadcast_div_ >= 4) {
      broadcast_div_ = 0;
      broadcastPeriodicLocked(st, t_sec);
    }
  }

  void handleStateTransitionsAndEventsLocked(const ultra_status_t &st, double t_sec) {
    const char *st_name =
        (st.mode == ULTRA_MODE_NAV) ? ultra_nav_state_name(st.state) : ultra_state_name(st.state);

    if (st.state != prev_state_ || static_cast<uint8_t>(st.mode) != prev_mode_) {
      prev_state_ = st.state;
      prev_mode_ = static_cast<uint8_t>(st.mode);
      emitLogLocked("info", (st.mode == ULTRA_MODE_NAV) ? "NAV" : "MAP",
                    "%s | cell=(%d,%d) yaw=%.2fdeg F=%.2f L=%.2f R=%.2f odom=%.3fm",
                    st_name, st.cell_x, st.cell_y, yaw_ * 57.29578f,
                    range_cache_[US_FRONT], range_cache_[US_LEFT], range_cache_[US_RIGHT],
                    halReadOdom());
    }

    if (st.mode == ULTRA_MODE_NAV) {
      const int ev = ultra_nav_take_event();
      if (ev == 1) {
        if (web_.wsClientCount() > 0) web_.broadcast(buildEventJson("nav_arrived").dump());
        emitLogLocked("info", "NAV",
                      nav_coverage_ ? "Full-coverage scan complete" : "Arrived at target");
        publishNavStatus("ARRIVED");
      } else if (ev == 2) {
        if (web_.wsClientCount() > 0) web_.broadcast(buildEventJson("nav_blocked").dump());
        emitLogLocked("warn", "NAV", "No path to target — navigation halted");
        publishNavStatus("BLOCKED");
      }
    }

    if (mapping_ && !hy_active_ && st.mode == ULTRA_MODE_MAP_OFFLINE &&
        std::string(ultra_state_name(st.state)) == "STOPPED") {
      if (auto_save_map_) saveActiveMapLocked();
      mapping_ = false;
      emitLogLocked("info", "MAP", "Offline mapping complete (blocks=%u)",
                    static_cast<unsigned>(st.blocks_mapped));
    }

    if (hy_active_ && st.mode == ULTRA_MODE_MAP_HYBRID &&
        std::string(ultra_state_name(st.state)) == "STOPPED") {
      hybrid_cache_.finish();
      if (auto_save_map_) saveActiveMapLocked();
      if (web_.wsClientCount() > 0) web_.broadcast("{\"type\":\"map_done\"}");
      emitLogLocked("info", "MAP", "Hybrid mapping complete (chunks=%lu)",
                    static_cast<unsigned long>(ultra_hybrid_chunks()));
      hy_active_ = false;
      mapping_ = false;
    }
    (void)t_sec;
  }

  void broadcastPeriodicLocked(const ultra_status_t &st, double t_sec) {
    const std::string status_json = buildCurrentStatusDumpLocked(st, t_sec);
    if (web_.wsClientCount() > 0) {
      web_.broadcast(status_json);
      if (st.mode == ULTRA_MODE_MAP_OFFLINE ||
          (st.mode == ULTRA_MODE_NAV && !ultra_nav_is_hybrid())) {
        uint16_t w = 0, h = 0;
        const uint8_t *g = ultra_get_grid_packed(&w, &h);
        for (const auto &msg : delta_tracker_.collectDeltaMessages(g, w, h)) {
          web_.broadcast(msg);
        }
      }
    }
    if (!ultra_nav_is_hybrid()) publishOccupancyGridLocked();
    if (st.mode == ULTRA_MODE_NAV) publishPlannedPathLocked();
  }

  std::string buildCurrentStatusDumpLocked(const ultra_status_t &st, double t_sec) const {
    StatusTelemetry tel;
    tel.ts_sec = t_sec;
    tel.controller_id = controller_id_;
    tel.mapping = mapping_;
    tel.calib_active = calib_.active();
    tel.paused = ultra_is_paused();
    for (int i = 0; i < US_COUNT; ++i) tel.us[i] = range_cache_[i];
    tel.yaw_rad = (st.mode == ULTRA_MODE_NAV) ? static_cast<double>(ultra_nav_map_yaw_rad()) : yaw_;
    tel.odom_m = static_cast<double>(halReadOdom());
    tel.cmd_lin = curr_cmd_lin_;
    tel.cmd_ang = curr_cmd_ang_;
    tel.nav_coverage = nav_coverage_;
    tel.nav_hybrid = ultra_nav_is_hybrid();
    tel.nav_have_target = nav_have_target_;
    tel.nav_target_x = nav_target_x_;
    tel.nav_target_y = nav_target_y_;

    if (st.mode == ULTRA_MODE_NAV) {
      std::vector<int32_t> path_xy(2 * 512);
      const int np = ultra_nav_get_path(path_xy.data(), 512);
      tel.nav_path.reserve(static_cast<size_t>(np));
      for (int i = 0; i < np; ++i) {
        tel.nav_path.emplace_back(path_xy[2 * i], path_xy[2 * i + 1]);
      }
    }
    const char *nm =
        (st.mode == ULTRA_MODE_NAV) ? ultra_nav_state_name(st.state) : ultra_state_name(st.state);
    return buildStatusJson(st, cfg_, tel, nm).dump();
  }

  /* ── ROS Publishers ──────────────────────────────────────────────────────── */
  void publishShapedCmdVel(float raw_lin, float raw_ang) {
    float lin = 0.0f, ang = 0.0f;
    shapeVelocityCmd(raw_lin, raw_ang, inline_steering_enable_,
                     linear_vel_scale_, angular_vel_scale_, lin, ang);
    curr_cmd_lin_ = lin;
    curr_cmd_ang_ = ang;
    geometry_msgs::msg::Twist tw;
    tw.linear.x = static_cast<double>(lin);
    tw.angular.z = static_cast<double>(ang);
    if (cmd_vel_pub_) cmd_vel_pub_->publish(tw);
  }

  void publishZeroCmdVel() {
    curr_cmd_lin_ = 0.0f;
    curr_cmd_ang_ = 0.0f;
    if (!cmd_vel_pub_) return;
    geometry_msgs::msg::Twist tw;
    cmd_vel_pub_->publish(tw);
  }

  void publishNavStatus(const std::string &status) {
    if (!nav_status_pub_) return;
    std_msgs::msg::String m;
    m.data = status;
    nav_status_pub_->publish(m);
  }

  void publishOccupancyGridLocked() {
    if (!grid_pub_) return;
    uint16_t w = 0, h = 0;
    const uint8_t *g = ultra_get_grid_packed(&w, &h);
    if (!g || w == 0 || h == 0) return;

    nav_msgs::msg::OccupancyGrid grid;
    grid.header.stamp = get_clock()->now();
    grid.header.frame_id = map_frame_;
    grid.info.resolution = cfg_.oneblock_dist_m;
    grid.info.width = w;
    grid.info.height = h;
    const double ox = -(static_cast<double>(w / 2) + 0.5) * cfg_.oneblock_dist_m;
    const double oy = -(static_cast<double>(h / 2) + 0.5) * cfg_.oneblock_dist_m;
    grid.info.origin.position.x = start_odom_x_ + ox * std::cos(yaw_zero_) - oy * std::sin(yaw_zero_);
    grid.info.origin.position.y = start_odom_y_ + ox * std::sin(yaw_zero_) + oy * std::cos(yaw_zero_);
    grid.info.origin.orientation.z = std::sin(0.5 * yaw_zero_);
    grid.info.origin.orientation.w = std::cos(0.5 * yaw_zero_);

    grid.data.resize(static_cast<size_t>(w) * h);
    for (size_t i = 0; i < grid.data.size(); ++i) {
      const uint8_t v = (g[i >> 2] >> ((i & 3) * 2)) & 0x3u;
      grid.data[i] = (v == CELL_WALL) ? 100 : (v == CELL_FREE ? 0 : -1);
    }
    grid_pub_->publish(grid);
  }

  void publishPlannedPathLocked() {
    if (!path_pub_) return;
    ultra_status_t st{};
    ultra_get_status(&st);
    const uint16_t w = st.map_w, h = st.map_h;
    std::vector<int32_t> path_xy(2 * 512);
    const int np = ultra_nav_get_path(path_xy.data(), 512);
    nav_msgs::msg::Path path;
    path.header.stamp = get_clock()->now();
    path.header.frame_id = map_frame_;
    for (int i = 0; i < np; ++i) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      const double lx = (static_cast<double>(path_xy[2 * i]) - static_cast<double>(w / 2)) *
                        cfg_.oneblock_dist_m;
      const double ly = (static_cast<double>(path_xy[2 * i + 1]) - static_cast<double>(h / 2)) *
                        cfg_.oneblock_dist_m;
      ps.pose.position.x = start_odom_x_ + lx * std::cos(yaw_zero_) - ly * std::sin(yaw_zero_);
      ps.pose.position.y = start_odom_y_ + lx * std::sin(yaw_zero_) + ly * std::cos(yaw_zero_);
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(std::move(ps));
    }
    path_pub_->publish(path);
  }

  template <typename... Args>
  void emitLogLocked(const char *level, const char *tag, const char *fmt, Args... args) {
    char buf[256];
    std::snprintf(buf, sizeof(buf), fmt, args...);
    RCLCPP_INFO(get_logger(), "[%s] %s", tag, buf);
    if (web_.wsClientCount() > 0) {
      web_.broadcast(buildLogJson(nowSec(), level, tag, buf).dump());
    }
  }

  void emitLogLocked(const char *level, const char *tag, const char *msg) {
    RCLCPP_INFO(get_logger(), "[%s] %s", tag, msg);
    if (web_.wsClientCount() > 0) {
      web_.broadcast(buildLogJson(nowSec(), level, tag, msg).dump());
    }
  }

  /* ── HTTP & WebSocket Handlers ───────────────────────────────────────────── */
  HttpResult handleHttp(const HttpRequest &req) {
    std::lock_guard<std::mutex> lk(mu_);
    if (req.method == "GET" && req.path == "/config.json") {
      return {200, "application/json", configToJson(cfg_).dump()};
    }
    if (req.method == "GET" && req.path == "/config/export") {
      return {200, "application/json", configExportJson(cfg_).dump()};
    }
    if (req.method == "POST" && req.path == "/config/import") {
      JsonVal parsed;
      if (!JsonVal::parse(req.body, parsed) || !parsed.isObject()) {
        return {400, "application/json", "{\"ok\":false,\"msg\":\"invalid JSON\"}"};
      }
      const JsonVal *cfg_obj = parsed.find("config");
      jsonToConfig((cfg_obj && cfg_obj->isObject()) ? *cfg_obj : parsed, cfg_);
      ultra_apply_config(&cfg_);
      emitLogLocked("info", "CFG", "Config imported via HTTP");
      return {200, "application/json", "{\"ok\":true,\"msg\":\"imported\"}"};
    }
    if (req.method == "GET" && req.path == "/map.json") {
      uint16_t w = 0, h = 0;
      const uint8_t *g = ultra_get_grid_packed(&w, &h);
      if (g && w > 0 && h > 0) return {200, "application/json", packedGridToJson(g, w, h).dump()};
      if (!hybrid_cache_.empty()) return {200, "application/json", hybrid_cache_.toMapJson().dump()};
      return {200, "application/json", "{\"w\":0,\"h\":0,\"cells\":[]}"};
    }
    if (req.method == "GET" && req.path == "/map.txt") {
      uint16_t w = 0, h = 0;
      const uint8_t *g = ultra_get_grid_packed(&w, &h);
      if (g && w > 0 && h > 0) return {200, "text/plain; charset=utf-8", packedGridToAscii(g, w, h)};
      if (!hybrid_cache_.empty()) return {200, "text/plain; charset=utf-8", hybrid_cache_.toAscii()};
      return {200, "text/plain; charset=utf-8", ""};
    }
    if (req.method == "POST" && req.path == "/map/upload") {
      const bool ok = ultra_nav_load_map(req.body.c_str());
      if (ok) {
        ultra_set_mode(ULTRA_MODE_NAV);
        mapping_ = false;
        hy_active_ = false;
        calib_.stop();
        nav_mode_ = true;
        nav_from_current_map_ = false;
        nav_have_target_ = false;
        nav_coverage_ = false;
        delta_tracker_.reset();
        emitLogLocked("info", "NAV", "Map uploaded via HTTP; entered nav mode");
      } else {
        emitLogLocked("warn", "NAV", "Uploaded map rejected (invalid or > 128x128)");
      }
      return {200, "application/json",
              ok ? "{\"ok\":true,\"msg\":\"loaded\"}"
                 : "{\"ok\":false,\"msg\":\"invalid map or too large\"}"};
    }
    if (req.method == "POST" && req.path == "/estop") {
      latchEstopLocked();
      return {200, "application/json", "{\"ok\":true,\"msg\":\"E-stop latched\"}"};
    }
    return {404, "text/plain", "Not found"};
  }

  void onWsConnect(int cid) {
    std::lock_guard<std::mutex> lk(mu_);
    ultra_status_t st{};
    ultra_get_status(&st);
    const double t = nowSec();
    web_.sendTo(cid, buildLogJson(t, "info", "SYS", "ROS2 Bridge connected").dump());
    web_.sendTo(cid, buildCurrentStatusDumpLocked(st, t));
  }

  void onWsDisconnect(int cid) {
    (void)cid;
  }

  void onWsMessage(int cid, const std::string &payload) {
    JsonVal msg;
    if (!JsonVal::parse(payload, msg) || !msg.isObject()) return;
    const std::string type = msg.getString("type");
    const std::string client_id = msg.getString("client_id");

    std::lock_guard<std::mutex> lk(mu_);
    auto ack = [&](const char *ref, bool ok, const char *m = "") {
      web_.sendTo(cid, buildAckJson(ref, ok, m).dump());
    };

    if (type == "hello") {
      ack("hello", true);
    } else if (type == "take_control") {
      if (!controller_id_.empty() && controller_id_ != client_id) {
        web_.broadcast(buildEventJson("takeover").dump());
      }
      controller_id_ = client_id;
      ack("take_control", true);
    } else if (type == "release_control") {
      if (controller_id_ == client_id) controller_id_.clear();
      ack("release_control", true);
    } else if (type == "log_filter") {
      ack("log_filter", true);
    } else if (type == "estop") {
      latchEstopLocked();
      ack("estop", true);
    } else if (type == "clear_estop") {
      ultra_clear_estop();
      emitLogLocked("info", "SYS", "E-stop cleared");
      ack("clear_estop", true);
    } else if (type == "pause") {
      ultra_request_pause();
      emitLogLocked("info", "SYS", "Cooperative pause requested");
      ack("pause", true);
    } else if (type == "resume") {
      ultra_resume();
      emitLogLocked("info", "SYS", "SLAM resumed");
      ack("resume", true);
    } else if (type == "set_mode") {
      const std::string m = msg.getString("mode", "idle");
      if (m == "nav") {
        std::string err;
        const bool ok = enterNavModeWithCurrentMapLocked(err);
        ack("set_mode", ok, ok ? "" : err.c_str());
      } else {
        ultra_set_mode(ULTRA_MODE_IDLE);
        mapping_ = false;
        hy_active_ = false;
        nav_mode_ = false;
        calib_.stop();
        publishZeroCmdVel();
        ack("set_mode", true);
      }
    } else if (type == "map_start") {
      const bool hybrid =
          msg.getBool("hybrid", false) || (cfg_.mapping_mode == ULTRA_MODE_MAP_HYBRID);
      const bool ok = startMappingLocked(hybrid);
      ack("map_start", ok, ok ? "" : "map_start failed");
    } else if (type == "chunk_ack") {
      if (hy_unacked_ > 0) --hy_unacked_;
    } else if (type == "region_reply") {
      const int32_t gx = static_cast<int32_t>(msg.getInt("gx", 0));
      const int32_t gy = static_cast<int32_t>(msg.getInt("gy", 0));
      const bool horiz = msg.getBool("horiz", true);
      const int32_t n = static_cast<int32_t>(msg.getInt("n", 0));
      const JsonVal *carr = msg.find("cells");
      if (carr && carr->isArray() && n > 0 &&
          reg_req_pending_ && gx == reg_req_gx_ && gy == reg_req_gy_ &&
          horiz == reg_req_horiz_ && n == reg_req_n_) {
        reg_reply_cells_.assign(static_cast<size_t>(n), static_cast<uint8_t>(CELL_UNKNOWN));
        const auto &items = carr->items();
        for (int32_t i = 0; i < n && static_cast<size_t>(i) < items.size(); ++i) {
          reg_reply_cells_[static_cast<size_t>(i)] = static_cast<uint8_t>(items[i].asInt(0));
        }
        reg_reply_ready_ = true;
        RCLCPP_INFO(get_logger(), "[HYBRID] region_reply %s gx=%d gy=%d n=%d",
                    horiz ? "ROW" : "COL", gx, gy, n);
      }
    } else if (type == "explore_plan_reply") {
      ex_plan_pending_ = false;
      if (msg.getBool("done", false)) {
        ultra_hybrid_set_explore_done();
        RCLCPP_INFO(get_logger(), "[HYBRID] explore_plan_reply DONE");
      } else {
        const JsonVal *parr = msg.find("path");
        std::vector<int32_t> flat;
        if (parr && parr->isArray()) {
          for (const auto &pt : parr->items()) {
            if (pt.isArray() && pt.items().size() >= 2) {
              flat.push_back(static_cast<int32_t>(pt.items()[0].asInt(0)));
              flat.push_back(static_cast<int32_t>(pt.items()[1].asInt(0)));
            }
          }
        }
        const int cnt = static_cast<int>(flat.size() / 2);
        const bool ok = (cnt >= 2) && ultra_hybrid_set_explore_path(flat.data(), cnt);
        RCLCPP_INFO(get_logger(), "[HYBRID] explore_plan_reply len=%d ok=%d", cnt, ok ? 1 : 0);
        if (!ok) ultra_hybrid_set_explore_done();
      }
    } else if (type == "nav_hybrid_begin") {
      const uint16_t gw = static_cast<uint16_t>(msg.getInt("w", 0));
      const uint16_t gh = static_cast<uint16_t>(msg.getInt("h", 0));
      const uint16_t wr = static_cast<uint16_t>(msg.getInt("win_r", 8));
      const bool from_cur = msg.getBool("from_current", false);
      const bool ok = ultra_nav_hybrid_begin(gw, gh, wr);
      if (ok) {
        ultra_set_mode(ULTRA_MODE_NAV);
        mapping_ = false;
        hy_active_ = false;
        calib_.stop();
        nav_mode_ = true;
        nav_from_current_map_ = from_cur;
        nav_have_target_ = false;
        nav_coverage_ = false;
        nav_win_pending_ = false;
        nav_plan_pending_ = false;
        delta_tracker_.reset();
        emitLogLocked("info", "NAV",
                      "Hybrid nav started (global=%ux%u, local_win=%ux%u)",
                      static_cast<unsigned>(gw), static_cast<unsigned>(gh),
                      static_cast<unsigned>(2 * wr + 1), static_cast<unsigned>(2 * wr + 1));
      }
      ack("nav_hybrid_begin", ok, ok ? "" : "hybrid nav begin failed");
    } else if (type == "nav_window_reply") {
      nav_win_pending_ = false;
      const int32_t cx = static_cast<int32_t>(msg.getInt("cx", 0));
      const int32_t cy = static_cast<int32_t>(msg.getInt("cy", 0));
      const int32_t r = static_cast<int32_t>(msg.getInt("r", 0));
      const JsonVal *carr = msg.find("cells");
      if (carr && carr->isArray() && r > 0) {
        const size_t side = static_cast<size_t>(2 * r + 1);
        std::vector<uint8_t> buf(side * side, static_cast<uint8_t>(CELL_UNKNOWN));
        const auto &items = carr->items();
        for (size_t i = 0; i < buf.size() && i < items.size(); ++i) {
          buf[i] = static_cast<uint8_t>(items[i].asInt(0));
        }
        ultra_nav_hybrid_set_window(cx, cy, r, buf.data());
        RCLCPP_INFO(get_logger(), "[HYBRID-NAV] window_reply center=(%d,%d) r=%d", cx, cy, r);
      }
    } else if (type == "nav_plan_reply") {
      nav_plan_pending_ = false;
      if (msg.getBool("done", false)) {
        ultra_nav_hybrid_set_scan_done();
        RCLCPP_INFO(get_logger(), "[HYBRID-NAV] plan_reply SCAN_DONE");
      } else if (msg.getBool("blocked", false)) {
        ultra_nav_hybrid_set_blocked();
        RCLCPP_WARN(get_logger(), "[HYBRID-NAV] plan_reply BLOCKED");
      } else {
        const int32_t tx = static_cast<int32_t>(msg.getInt("tx", -1));
        const int32_t ty = static_cast<int32_t>(msg.getInt("ty", -1));
        const JsonVal *parr = msg.find("path");
        std::vector<int32_t> flat;
        if (parr && parr->isArray()) {
          for (const auto &pt : parr->items()) {
            if (pt.isArray() && pt.items().size() >= 2) {
              flat.push_back(static_cast<int32_t>(pt.items()[0].asInt(0)));
              flat.push_back(static_cast<int32_t>(pt.items()[1].asInt(0)));
            }
          }
        }
        const int cnt = static_cast<int>(flat.size() / 2);
        if (nav_coverage_ && tx >= 0 && ty >= 0) {
          nav_target_x_ = tx;
          nav_target_y_ = ty;
          nav_have_target_ = true;
        }
        const bool ok = (cnt >= 2) && ultra_nav_hybrid_set_path(flat.data(), cnt, tx, ty);
        RCLCPP_INFO(get_logger(), "[HYBRID-NAV] plan_reply len=%d target=(%d,%d) ok=%d",
                    cnt, tx, ty, ok ? 1 : 0);
        if (!ok) ultra_nav_hybrid_set_blocked();
      }
    } else if (type == "map_stop") {
      stopMappingLocked();
      ack("map_stop", true);
    } else if (type == "config_get") {
      JsonVal resp = JsonVal::object();
      resp["type"] = JsonVal::str("config");
      resp["config"] = configToJson(cfg_);
      web_.sendTo(cid, resp.dump());
    } else if (type == "config_apply") {
      if (const JsonVal *cobj = msg.find("config")) jsonToConfig(*cobj, cfg_);
      ultra_apply_config(&cfg_);
      emitLogLocked("info", "CFG", "Updated config parameters applied");
      ack("config_apply", true);
    } else if (type == "jog") {
      jog_lin_ = static_cast<float>(msg.getDouble("lin", 0.0));
      jog_ang_ = static_cast<float>(msg.getDouble("ang", 0.0));
      jog_until_sec_ = nowSec() + 0.40;
      calib_.stop();
      ack("jog", true);
    } else if (type == "rezero") {
      rezeroLocalPoseLocked();
      emitLogLocked("info", "CALIB", "Software yaw/odom zero reference reset");
      ack("rezero", true);
    } else if (type == "calib_cmd") {
      const std::string cmd = msg.getString("cmd");
      const bool ok = calib_.start(cmd, halReadOdom(), halReadYaw(), nowSec(), cfg_);
      emitLogLocked(ok ? "info" : "warn", "CALIB",
                    ok ? ("Calibration: " + cmd).c_str() : ("Unknown calib_cmd: " + cmd).c_str());
      ack("calib_cmd", ok, ok ? "" : "unknown calib_cmd");
    } else if (type == "nav_set_start") {
      if (!nav_mode_) {
        ack("nav_set_start", false, "not in nav mode (load a map first)");
      } else {
        const int nx = static_cast<int>(msg.getInt("x", -1));
        const int ny = static_cast<int>(msg.getInt("y", -1));
        const float heading_deg = static_cast<float>(msg.getDouble("heading_deg", 0.0));
        const float map_yaw = nav_from_current_map_ ? yaw_ : (heading_deg * 0.0174532925f);
        const bool ok = ultra_nav_set_position(nx, ny, map_yaw);
        nav_have_target_ = false;
        nav_coverage_ = false;
        emitLogLocked(ok ? "info" : "warn", "NAV",
                      ok ? "Start cell (%d,%d) set (map_yaw=%.2fdeg)"
                         : "Start cell (%d,%d) rejected",
                      nx, ny, map_yaw * 57.29578f);
        ack("nav_set_start", ok, ok ? "" : "invalid start cell");
      }
    } else if (type == "nav_set_target") {
      const int nx = static_cast<int>(msg.getInt("x", -1));
      const int ny = static_cast<int>(msg.getInt("y", -1));
      const bool ok = ultra_nav_target_valid(nx, ny);
      if (ok) {
        nav_target_x_ = nx;
        nav_target_y_ = ny;
        nav_have_target_ = true;
        nav_coverage_ = false;
      }
      ack("nav_set_target", ok, ok ? "" : "target not a free cell");
    } else if (type == "nav_coverage") {
      nav_coverage_ = msg.getBool("enable", false);
      if (nav_coverage_) nav_have_target_ = false;
      ack("nav_coverage", true);
    } else if (type == "nav_start") {
      bool ok = false;
      if (nav_coverage_) ok = ultra_nav_start_scan();
      else if (nav_have_target_) ok = ultra_nav_set_target(nav_target_x_, nav_target_y_);
      emitLogLocked(ok ? "info" : "warn", "NAV",
                    ok ? "Navigation started" : "Cannot start nav (calibrating / no target)");
      ack("nav_start", ok, ok ? "" : "not ready");
    } else if (type == "nav_stop") {
      nav_win_pending_ = false;
      nav_plan_pending_ = false;
      stopNavLocked();
      ack("nav_stop", true);
    } else {
      ack(type.c_str(), true);
    }
  }

  /* ── Member State ────────────────────────────────────────────────────────── */
  static constexpr uint16_t kHybridMaxUnacked = 64;

  mutable std::mutex mu_;
  ultra_config_t cfg_{};
  RosWebServer web_;

  int timer_ms_ = 50;
  bool web_enable_ = true;
  uint16_t web_port_ = 8081;
  std::string web_root_;
  std::string startup_mode_;
  bool autostart_ = false;
  bool pending_autostart_map_ = false;
  bool pending_autostart_nav_ = false;
  std::string map_file_;
  bool auto_save_map_ = true;
  std::string map_frame_;

  std::string cmd_vel_topic_, odom_topic_, imu_topic_;
  std::array<std::string, US_COUNT> us_topics_;
  std::string start_mapping_topic_, start_nav_topic_, nav_target_topic_, nav_status_topic_;
  std::string estop_topic_, pause_topic_, occupancy_grid_topic_, planned_path_topic_;

  bool inline_steering_enable_ = true;
  float linear_vel_scale_ = 1.0f;
  float angular_vel_scale_ = 1.0f;
  float sensor_open_range_m_ = 10.0f;
  float sensor_max_range_m_ = 4.0f;
  float sensor_min_valid_m_ = 0.02f;
  bool zero_yaw_on_map_start_ = true;
  bool hybrid_require_client_ = true;

  double drift_odom_m_per_m_ = 0.0;
  double drift_yaw_rad_per_m_ = 0.0;
  double drift_odom_bias_ = 0.0;
  double drift_yaw_bias_ = 0.0;

  int nav_start_x_ = -1;
  int nav_start_y_ = -1;
  float nav_start_yaw_rad_ = 0.0f;
  bool nav_coverage_on_start_ = false;

  std::array<float, US_COUNT> range_cache_{};
  bool imu_received_ = false;
  bool odom_received_ = false;
  double raw_imu_yaw_ = 0.0;
  double yaw_zero_ = 0.0;
  float yaw_ = 0.0f;
  double prev_odom_x_ = 0.0, prev_odom_y_ = 0.0;
  double start_odom_x_ = 0.0, start_odom_y_ = 0.0;
  double odom_m_ = 0.0;

  bool mapping_ = false;
  bool hy_active_ = false;
  bool nav_mode_ = false;
  bool nav_from_current_map_ = false;
  bool nav_have_target_ = false;
  bool nav_coverage_ = false;
  int32_t nav_target_x_ = 0;
  int32_t nav_target_y_ = 0;
  uint32_t hy_seq_ = 0;
  uint16_t hy_unacked_ = 0;

  bool reg_req_pending_ = false;
  uint32_t reg_req_seq_ = 1;
  int32_t reg_req_gx_ = 0;
  int32_t reg_req_gy_ = 0;
  int32_t reg_req_n_ = 0;
  bool reg_req_horiz_ = true;
  bool reg_reply_ready_ = false;
  std::vector<uint8_t> reg_reply_cells_;

  bool ex_plan_pending_ = false;
  uint32_t ex_plan_seq_ = 1;

  bool nav_win_pending_ = false;
  uint32_t nav_win_seq_ = 1;
  bool nav_plan_pending_ = false;
  uint32_t nav_plan_seq_ = 1;

  std::string controller_id_;
  float jog_lin_ = 0.0f;
  float jog_ang_ = 0.0f;
  double jog_until_sec_ = 0.0;
  CalibPrimitiveController calib_;
  MapDeltaTracker delta_tracker_;
  HybridGridCache hybrid_cache_;

  float tick_lin_ = 0.0f;
  float tick_ang_ = 0.0f;
  float curr_cmd_lin_ = 0.0f;
  float curr_cmd_ang_ = 0.0f;
  uint8_t prev_state_ = 255;
  uint8_t prev_mode_ = 255;
  int broadcast_div_ = 0;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr nav_status_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

  std::array<rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr, US_COUNT> us_subs_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr start_map_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr start_nav_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr nav_target_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pause_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ultra_ros

#endif  // ULTRA_MAP_SIM_ULTRA_ROS_BRIDGE_HPP
