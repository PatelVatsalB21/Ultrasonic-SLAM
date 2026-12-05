// src/ultra_mapper.cpp
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/bool.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include <vector>
#include <cmath>
#include <algorithm>
#include <iostream>
#include <fstream>
#include <chrono>
#include <string>
#include <sstream>
#include <iomanip>

constexpr double DEFAULT_SPEED = 0.5;            // m/s linear command
constexpr double DEFAULT_MIN_SAFE_DIST = 0.35;   // meters (stop before wall)
constexpr double DEFAULT_ITERABLE_DIST = 0.5;    // meters (space threshold)
constexpr double DEFAULT_INTERABLE_DIST_FIND_SPACE = 0.6;  // meters (space threshold)
constexpr int DEFAULT_ONEBLOCK_TICKS = 25;       // ticks (~50ms each) per block
constexpr int DEFAULT_TURN_TICKS = 32;           // ticks used where Arduino used turn delay
constexpr int TIMER_MS = 50;                     // timer period in ms (20 Hz)
constexpr int DEFAULT_INIT_MAP_SIZE = 20;

constexpr double SERVO_FORWARD = 0.0;
constexpr double SERVO_RIGHT = -1.57079632679; // radians (-90)
constexpr double SERVO_LEFT  =  1.57079632679; // radians (+90)

constexpr double YAW_TOLERANCE = 0.02; // radians
constexpr double IMU_LOG_YAW_DELTA = 0.01; // only log IMU when yaw changes more than this

constexpr int GRID_UNKNOWN = 0;
constexpr int GRID_FREE    = 1;
constexpr int GRID_WALL    = 2;

// Directions
constexpr int DIR_TOP   = 0;
constexpr int DIR_RIGHT = 1;
constexpr int DIR_DOWN  = 2;
constexpr int DIR_LEFT  = 3;

// For selecting scan angles
constexpr int FRONT_SPREAD = 8;   // rays around center for robot-forward
constexpr int SIDE_SPREAD  = 5;   // rays around ±90°

constexpr int SERVO_SETTLE_TICKS = 40;  // still publish servo but decisions use LaserScan angles

int side_clear_count_ = 0;
static constexpr int SIDE_CONFIRM_TICKS = 3;
static constexpr int OBSTACLE_CONFIRM_TICKS = 3; // Reconfirm obstacle before stopping
constexpr int FIND_PROBE_TICKS = 5;   // probe every 5 timer ticks (~25 cm)

// Removed FIND_SPACE_EXTRA_FORWARD_TICKS as it caused map distortion
constexpr int WAIT_SCAN_TICKS = 7;    // Wait for LaserScan to update after 180 turn


constexpr double TURN_FRONT_MARGIN = 0.15;     // extra safety before allowing turns
constexpr double WALL_NEAR_DIST    = 0.35;     // front distance considered "too close"
constexpr double MAX_SIDE_WHEN_NEAR = 0.60;    // clamp side when hugging wall

constexpr int TURN_SIDE_SPREAD = 12;           // wider angle ONLY for turns
constexpr int TURN_DIAG_SPREAD = 6;            // diagonal clearance check


enum class MapperState {
  IDLE,
  MOVE_FORWARD,
  CHECK_CORNER,
  FIND_SPACE,
  MOVE_DOWN,
  NEXT_ROW,
  RE_ENTRY_RECOVERY,
  STOPPED
};

using namespace std::chrono_literals;

class UltraMapper : public rclcpp::Node {
public:
  UltraMapper()
  : Node("ultra_mapper"),
    speed_(DEFAULT_SPEED),
    min_safe_dist_(DEFAULT_MIN_SAFE_DIST),
    iterable_dist_(DEFAULT_ITERABLE_DIST),
    iterable_dist_find_space_(DEFAULT_INTERABLE_DIST_FIND_SPACE),
    oneblock_ticks_(DEFAULT_ONEBLOCK_TICKS),
    turn_ticks_(DEFAULT_TURN_TICKS),
    mapsize_(DEFAULT_INIT_MAP_SIZE),
    ref_offset_(DEFAULT_INIT_MAP_SIZE/2),
    current_dist_(10.0),
    current_yaw_(0.0),
    last_logged_yaw_(NAN),
    target_yaw_(0.0),
    servo_target_(SERVO_FORWARD),
    state_(MapperState::IDLE),
    prev_state_(MapperState::IDLE),
    direction_(DIR_RIGHT),
    prev_direction_(DIR_RIGHT),
    ticks_(0),
    servo_wait_(0),
    blocks_moved_(0),
    backtracked_blocks_(0),
    recovery_blocks_(0),
    dist_check_(0.0f),
    front_dist_(10.0),
    left_dist_(10.0),
    right_dist_(10.0),
    active_(false),
    re_entry(false),
    last_scan_size_(0),
    last_scan_angle_min_(0.0),
    last_scan_angle_inc_(0.0),
    obstacle_confirm_count_(0),
    // NEW members initialize here:
    find_move_ticks_remaining_(0),
    find_backtracking_mode_(false),
    scan_wait_(0)
  {
    // Params
    this->declare_parameter("speed", DEFAULT_SPEED);
    this->declare_parameter("min_safe_dist", DEFAULT_MIN_SAFE_DIST);
    this->declare_parameter("iterable_dist", DEFAULT_ITERABLE_DIST);
    this->declare_parameter("iterable_dist_find_space", DEFAULT_INTERABLE_DIST_FIND_SPACE);
    this->declare_parameter("oneblock_delay_ticks", DEFAULT_ONEBLOCK_TICKS);
    this->declare_parameter("turn_delay_ticks", DEFAULT_TURN_TICKS);
    this->declare_parameter("initial_mapsize", DEFAULT_INIT_MAP_SIZE);

    speed_ = this->get_parameter("speed").as_double();
    min_safe_dist_ = this->get_parameter("min_safe_dist").as_double();
    // Default side safe distance to be potentially smaller or same, but tunable
    // If not explicitly set, we can default it to min_safe_dist or a smaller hardcoded value per requirements.
    // Given the prompt implies "separate thresholds", we add a param.
    this->declare_parameter("min_safe_dist_side", 0.05); // Default to smaller value as per problem description
    min_safe_dist_side_ = this->get_parameter("min_safe_dist_side").as_double();

    this->declare_parameter("min_safe_dist_front", 0.25); // Default to smaller value as per problem description
    min_safe_dist_front_ = this->get_parameter("min_safe_dist_front").as_double();

    iterable_dist_ = this->get_parameter("iterable_dist").as_double();
    iterable_dist_find_space_ = this->get_parameter("iterable_dist_find_space").as_double();
    oneblock_ticks_ = this->get_parameter("oneblock_delay_ticks").as_int();
    turn_ticks_ = this->get_parameter("turn_delay_ticks").as_int();
    mapsize_ = this->get_parameter("initial_mapsize").as_int();
    if (mapsize_ < 4) mapsize_ = DEFAULT_INIT_MAP_SIZE;

    // Publishers
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    servo_pub_   = this->create_publisher<std_msgs::msg::Float64MultiArray>("/servo_position_controller/commands", 10);

    // Subscribers
    control_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/start_mapping", 10, std::bind(&UltraMapper::onControl, this, std::placeholders::_1));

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
      "/imu", qos, std::bind(&UltraMapper::onImu, this, std::placeholders::_1));

    // Timer (50 ms)
    timer_ = this->create_wall_timer(std::chrono::milliseconds(TIMER_MS),
                                    std::bind(&UltraMapper::onTimer, this));

    // Map init
    grid_map_.assign(mapsize_, std::vector<int>(mapsize_, GRID_UNKNOWN));
    curr_pos_ = {mapsize_ / 2, mapsize_ / 2};
    prev_pos_ = curr_pos_;
    ref_offset_ = mapsize_ / 2;

    // servo visual init
    lookForward();

    RCLCPP_INFO(this->get_logger(), "UltraMapper (Option B - direct angles) initialized. Map size=%d", mapsize_);
    log_event("Node initialized. Map size=" + std::to_string(mapsize_));
  }

  ~UltraMapper() {
    log_event("Node shutting down.");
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
    std::ofstream f("ultra_debug.log", std::ios::app);
    if (!f.is_open()) return;
    f << now_str() << " | " << line << "\n";
    f.flush();
    f.close();
  }

  inline void commitPrevPos() {
    prev_pos_ = curr_pos_;
  }

  // ---------------- Sensor helpers ----------------
  double medianRange(const sensor_msgs::msg::LaserScan &scan) {
    std::vector<double> vals;
    for (float r : scan.ranges) {
      if (std::isfinite(r) && r > 0.02)
        vals.push_back(r);
    }
    if (vals.empty()) return 10.0;
    std::sort(vals.begin(), vals.end());
    return vals[vals.size()/2];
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
       std::ostringstream s; s << "Scan processed: front_dist=" << front_dist_;
       log_event(s.str());
       prev = front_dist_;
    }
  }

  void onFrontLeftScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    front_left_dist_ = medianRange(*msg);
    static double prev = 0;
    if (std::fabs(front_left_dist_ - prev) > 0.02) {
       std::ostringstream s; s << "Scan processed: front_left_dist=" << front_left_dist_;
       log_event(s.str());
       prev = front_left_dist_;
    }
  }

  void onFrontRightScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    front_right_dist_ = medianRange(*msg);
    static double prev = 0;
    if (std::fabs(front_right_dist_ - prev) > 0.02) {
       std::ostringstream s; s << "Scan processed: front_right_dist=" << front_right_dist_;
       log_event(s.str());
       prev = front_right_dist_;
    }
  }

  void onLeftScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    left_dist_ = medianRange(*msg);
    static double prev = 0;
    if (std::fabs(left_dist_ - prev) > 0.02) {
       std::ostringstream s; s << "Scan processed: left_dist=" << left_dist_;
       log_event(s.str());
       prev = left_dist_;
    }
  }

  void onRightScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    right_dist_ = medianRange(*msg);
    static double prev = 0;
    if (std::fabs(right_dist_ - prev) > 0.02) {
       std::ostringstream s; s << "Scan processed: right_dist=" << right_dist_;
       log_event(s.str());
       prev = right_dist_;
    }
  }

  // ---------------------------
  // NEW member for confirmation
  // ---------------------------
  int obstacle_confirm_count_;

  double frontDist(int = 0) { 
      std::ostringstream s; s << "frontDist: dist=" << front_dist_; log_event(s.str());
      return front_dist_; 
  }
  double leftDist(int = 0)  { 
      std::ostringstream s; s << "leftDist: dist=" << left_dist_; log_event(s.str());
      return left_dist_; 
  }
  double rightDist(int = 0) { 
      std::ostringstream s; s << "rightDist: dist=" << right_dist_; log_event(s.str());
      return right_dist_; 
  }


  // ---------------------------
  // Callbacks
  // ---------------------------
  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg) {
    tf2::Quaternion q(msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    yaw = normalizeAngle(yaw);
    if (std::isnan(last_logged_yaw_) || std::fabs(yaw - last_logged_yaw_) > IMU_LOG_YAW_DELTA) {
      std::ostringstream s;
      s << "IMU yaw update: yaw=" << yaw;
      log_event(s.str());
      last_logged_yaw_ = yaw;
    }
    current_yaw_ = yaw;
  }

  void onControl(const std_msgs::msg::Bool::SharedPtr msg) {
    if (msg->data) startMapping();
    else stopMapping();
  }

  // ---------------------------
  // Public-like helpers (modular)
  // ---------------------------
  void startMapping() {
    active_ = true;
    state_ = MapperState::MOVE_FORWARD;
    ticks_ = 0; servo_wait_ = 0; blocks_moved_ = 0; backtracked_blocks_ = 0;
    prev_pos_ = curr_pos_;
    re_entry = false;
    recovery_blocks_ = 0;
    find_move_ticks_remaining_ = 0;
    find_backtracking_mode_ = false;
    log_event("Mapping STARTED");
    RCLCPP_INFO(this->get_logger(), "Mapping STARTED");
  }

  void stopMapping() {
    if (active_) updateMapSegment(false);
    active_ = false;
    state_ = MapperState::STOPPED;
    moveRobot(0.0, 0.0);
    printMapToConsole();
    saveMapToFile();
    log_event("Mapping STOPPED - map saved");
    RCLCPP_INFO(this->get_logger(), "Mapping STOPPED and map saved");
  }

  // Servo primitives (visual only) - we keep publishing for visualization but logic uses LaserScan angles
  void publishServo(double rad) {
    servo_target_ = rad;
    std_msgs::msg::Float64MultiArray msg;
    msg.data.clear();
    msg.data.push_back(rad);
    servo_pub_->publish(msg);
    std::ostringstream s; s << "Servo command (visual): angle_rad=" << rad;
    log_event(s.str());
  }

  void lookForward()  { publishServo(SERVO_FORWARD); }
  void lookLeft()     { publishServo(SERVO_LEFT);    }
  void lookRight()    { publishServo(SERVO_RIGHT);   }

  // Movement primitives
  void moveRobot(double lin, double ang) {
    geometry_msgs::msg::Twist t;
    t.linear.x = lin;
    t.angular.z = ang;
    cmd_vel_pub_->publish(t);
    std::ostringstream s;
    s << "Motion command: linear=" << lin << " angular=" << ang;
    log_event(s.str());
  }


  void moveForwardOneBlock(bool down=false) {
    if (!heading_locked_) {
      double error = normalizeAngle(target_yaw_ - current_yaw_);

      if (std::fabs(error) > 0.02) {
        // Correct first
        moveRobot(0.0, error * 2.0);
        return;
      } else {
        // Lock heading
        heading_lock_yaw_ = current_yaw_;
        heading_locked_ = true;
        ticks_ = 0;
      }
    }

    // Drive straight with NO angular command
    moveRobot(speed_, 0.0);
    ticks_++;

    if (ticks_ >= oneblock_ticks_) {
      ticks_ = 0;
      heading_locked_ = false;  // re-evaluate next block
      blocks_moved_++;
      if (down) {
        curr_pos_[1]++;
      } else {
        if (direction_ == DIR_RIGHT) curr_pos_[0]++; else curr_pos_[0]--;
      }
      RCLCPP_INFO(this->get_logger(), "Position committed: curr_pos=(%d,%d) direction=%s", curr_pos_[0], curr_pos_[1], (direction_==DIR_RIGHT?"RIGHT":"LEFT"));
      std::ostringstream s; s << "Position committed: curr_pos=(" << curr_pos_[0] << "," << curr_pos_[1] << ") direction=" << (direction_==DIR_RIGHT?"RIGHT":"LEFT");
      log_event(s.str());
      RCLCPP_INFO(this->get_logger(), "Moved forward one block. Total blocks moved: %d", blocks_moved_);
      s.clear();
      s << "Moved forward one block. Total blocks moved: " << blocks_moved_;
      log_event(s.str());
      moveRobot(0.0, 0.0);
      if (re_entry) {
        recovery_blocks_++;
        std::ostringstream s2; s2 << "re_entry active -> recovery_blocks incremented to " << recovery_blocks_;
        log_event(s2.str());
      }
      if (re_entry_recovery){
        recovery_blocks_--;
        std::ostringstream s; s << "RE_ENTRY_RECOVERY: moved one block; remaining recovery_blocks=" << recovery_blocks_; log_event(s.str());
      }
    }
  }

  // Map functions
  void ensureMapCapacityFor(int x, int y) {
    if (x <= 1 || x >= mapsize_ - 2 || y <= 1 || y >= mapsize_ - 2) {
      expandMap();
    }
  }

  void expandMap() {
    int old = mapsize_;
    int n = old * 2;
    std::vector<std::vector<int>> newmap(n, std::vector<int>(n, GRID_UNKNOWN));
    int offset = n / 4;
    for (int i = 0; i < old; ++i) {
      for (int j = 0; j < old; ++j) {
        newmap[i + offset][j + offset] = grid_map_[i][j];
      }
    }
    grid_map_.swap(newmap);
    mapsize_ = n;
    curr_pos_[0] += offset;
    curr_pos_[1] += offset;
    prev_pos_[0] += offset;
    prev_pos_[1] += offset;
    ref_offset_ = mapsize_ / 2;
    RCLCPP_INFO(this->get_logger(), "New curr_pos=(%d,%d)", curr_pos_[0], curr_pos_[1]);
    RCLCPP_INFO(this->get_logger(), "New prev_pos=(%d,%d)", prev_pos_[0], prev_pos_[1]);
    log_event("New curr_pos=(" + std::to_string(curr_pos_[0]) + "," + std::to_string(curr_pos_[1]) + ")");
    log_event("New prev_pos=(" + std::to_string(prev_pos_[0]) + "," + std::to_string(prev_pos_[1]) + ")");
    RCLCPP_WARN(this->get_logger(), "Map expanded to size=%d", mapsize_);
    log_event("Map expanded to size=" + std::to_string(mapsize_));
  }

  void updateMapSegment(bool hit_wall = false) {
    int diffx = curr_pos_[0] - prev_pos_[0];
    int diffy = curr_pos_[1] - prev_pos_[1];
    
    std::ostringstream s;
    std::string state_str = stateToString(state_);
    RCLCPP_INFO(this->get_logger(), "updateMapSegment: prev_pos=(%d,%d) curr_pos=(%d,%d) hit_wall=%d State=%s", prev_pos_[0], prev_pos_[1], curr_pos_[0], curr_pos_[1], hit_wall, state_str.c_str());
    s << "updateMapSegment: prev_pos=(" << prev_pos_[0] << "," << prev_pos_[1] << ") curr_pos=(" << curr_pos_[0] << "," << curr_pos_[1] << ") hit_wall=" << hit_wall << " State=" << state_str;
    log_event(s.str());

    ensureMapCapacityFor(curr_pos_[0], curr_pos_[1]);

    int blocks_added = 0;
    std::string axis = "NONE";

    if (diffx != 0) {
        axis = "X";
        blocks_added = std::abs(diffx);
        if (diffx > 0) {
            for (int i = prev_pos_[0]; i <= curr_pos_[0]; ++i) grid_map_[curr_pos_[1]][i] = GRID_FREE;
        } else {
            for (int i = prev_pos_[0]; i >= curr_pos_[0]; --i) grid_map_[curr_pos_[1]][i] = GRID_FREE;
        }
        if (hit_wall) {
            if (diffx > 0) {
                if (curr_pos_[0] + 1 < mapsize_) grid_map_[curr_pos_[1]][curr_pos_[0] + 1] = GRID_WALL;
            } else {
                if (curr_pos_[0] - 1 >= 0) grid_map_[curr_pos_[1]][curr_pos_[0] - 1] = GRID_WALL;
            }
        }
    }
    
    if (diffy != 0) {
        axis = "Y";
        blocks_added = std::abs(diffy);
        if (diffy > 0) {
            for (int i = prev_pos_[1]; i <= curr_pos_[1]; ++i) grid_map_[i][curr_pos_[0]] = GRID_FREE;
        } else {
            for (int i = prev_pos_[1]; i >= curr_pos_[1]; --i) grid_map_[i][curr_pos_[0]] = GRID_FREE;
        }
        // Although we primarily scan X, if we hit a wall moving Y? (Less likely in this specific logic but good to handle)
         if (hit_wall) {
            if (diffy > 0) {
                if (curr_pos_[1] + 1 < mapsize_) grid_map_[curr_pos_[1] + 1][curr_pos_[0]] = GRID_WALL;
            } else {
                 if (curr_pos_[1] - 1 >= 0) grid_map_[curr_pos_[1] - 1][curr_pos_[0]] = GRID_WALL;
            }
        }
    }

    if (blocks_added > 0 || hit_wall) {
        std::ostringstream log_msg;
        log_msg << "MAP UPDATE: Added " << blocks_added << " blocks along " << axis << " axis. State: " << state_str;
        log_event(log_msg.str());
        printMapToConsole();
    }
  }

  void markCurrentObstacle() {
    int diff_x = curr_pos_[0]-prev_pos_[0];
    if(diff_x < 0){
        for (int index = curr_pos_[0]; index <= prev_pos_[0]; index++) grid_map_[curr_pos_[1]][index] = GRID_WALL;
    } else {
        for (int index = curr_pos_[0]; index >= prev_pos_[0]; index--) grid_map_[curr_pos_[1]][index] = GRID_WALL;
    }
    std::ostringstream s;
    s << "markCurrentObstacle at y=" << curr_pos_[1] << " range x=[" << prev_pos_[0] << "," << curr_pos_[0] << "]";
    log_event(s.str());
  }


  void markObstacle(int code, int direction_in) {
    if (code == 1) { // mark obstacle on side
      if (direction_in == DIR_LEFT) {
        grid_map_[curr_pos_[1]][curr_pos_[0]+1] = GRID_WALL;
      } else if (direction_in == DIR_RIGHT) {
        grid_map_[curr_pos_[1]][curr_pos_[0]-1] = GRID_WALL;
      }
    } else if (code == 2) { // mark obstacle on front
      if (direction_in == DIR_TOP) {
        grid_map_[curr_pos_[1]+1][curr_pos_[0]] = GRID_WALL;
      } else if (direction_in == DIR_DOWN) {
        grid_map_[curr_pos_[1]-1][curr_pos_[0]] = GRID_WALL;
      } else if (direction_in == DIR_LEFT) {
        grid_map_[curr_pos_[1]][curr_pos_[0]-1] = GRID_WALL;
      } else if (direction_in == DIR_RIGHT) {
        grid_map_[curr_pos_[1]][curr_pos_[0]+1] = GRID_WALL;
      }
    } else if (code == 3) { // mark obstacle during back tracking on next row
      int diff_x = curr_pos_[0]-prev_pos_[0];
      if(diff_x < 0){
        for (int index = curr_pos_[0]; index <= prev_pos_[0]; index++) grid_map_[curr_pos_[1]+1][index] = GRID_WALL;
      } else {
        for (int index = curr_pos_[0]; index >= prev_pos_[0]; index--) grid_map_[curr_pos_[1]+1][index] = GRID_WALL;
      }
    }
    std::ostringstream s;
    s << "markObstacle at " << curr_pos_[0] << "," << curr_pos_[1] << " direction " << direction_in << " code " << code;
    log_event(s.str());
  }

  void printMapToConsole() {
    std::ostringstream ss;
    ss << "\n=== MAP [" << curr_pos_[0] << "," << curr_pos_[1] << "] ===\n";
    for (int y = 0; y < mapsize_; ++y) {
      for (int x = 0; x < mapsize_; ++x) {
        if (y == curr_pos_[1] && x == curr_pos_[0]) ss << "R ";
        else {
          int v = grid_map_[y][x];
          if (v == GRID_UNKNOWN) ss << "? ";
          else if (v == GRID_FREE) ss << ". ";
          else if (v == GRID_WALL) ss << "# ";
        }
      }
      ss << "\n";
    }
    log_event(ss.str());
  }

  void saveMapToFile() {
    std::ofstream f("map_output.txt");
    if (!f.is_open()) {
      RCLCPP_WARN(this->get_logger(), "Unable to open map_output.txt for writing");
      log_event("Unable to open map_output.txt for writing");
      return;
    }
    for (int y = 0; y < mapsize_; ++y) {
      for (int x = 0; x < mapsize_; ++x) {
        int v = grid_map_[y][x];
        if (v == GRID_FREE) f << ". ";
        else if (v == GRID_WALL) f << "# ";
        else f << "? ";
      }
      f << "\n";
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
      case MapperState::IDLE: return "IDLE";
      case MapperState::MOVE_FORWARD: return "MOVE_FORWARD";
      case MapperState::CHECK_CORNER: return "CHECK_CORNER";
      case MapperState::FIND_SPACE: return "FIND_SPACE";
      case MapperState::RE_ENTRY_RECOVERY: return "RE_ENTRY_RECOVERY";
      case MapperState::MOVE_DOWN: return "MOVE_DOWN";
      case MapperState::NEXT_ROW: return "NEXT_ROW";
      case MapperState::STOPPED: return "STOPPED";
      default: return "UNKNOWN";
    }
  }

  void stateMachineStep() {
    if (state_ != prev_state_) {
      std::ostringstream s;
      s << "FSM TRANSITION: " << stateToString(prev_state_) << " -> " << stateToString(state_);
      log_event(s.str());
      RCLCPP_INFO(this->get_logger(), "FSM TRANSITION: %s -> %s", stateToString(prev_state_).c_str(), stateToString(state_).c_str());
      prev_state_ = state_;
    }

    switch (state_) {
      case MapperState::IDLE:
        break;

      case MapperState::MOVE_FORWARD: {
        // Use separate thresholds: front must be > min_safe_dist_, sides > min_safe_dist_front
        if (front_dist_ > min_safe_dist_ && front_left_dist_ > min_safe_dist_front_ && front_right_dist_ > min_safe_dist_front_) {
          moveForwardOneBlock();
          obstacle_confirm_count_ = 0;
        } else {
          // Obstacle detected - reconfirm
          moveRobot(0.0, 0.0);
          obstacle_confirm_count_++;
          if (obstacle_confirm_count_ >= OBSTACLE_CONFIRM_TICKS) {
            RCLCPP_INFO(this->get_logger(), "[MOVE_FORWARD] Wall hit confirmed (dist=%.3f) after %d blocks. Checking corner...", front_dist_, blocks_moved_);
            log_event("[MOVE_FORWARD] Wall hit (confirmed); switching to CHECK_CORNER or RE_ENTRY_RECOVERY");
             log_event("[MOVE_FORWARD] Wall hit (confirmed); switching to CHECK_CORNER or RE_ENTRY_RECOVERY");
             updateMapSegment(true);
             commitPrevPos();
            if (re_entry) state_ = MapperState::RE_ENTRY_RECOVERY;
            else state_ = MapperState::CHECK_CORNER;
            servo_wait_ = 0;
            obstacle_confirm_count_ = 0;
          } else {
             // Waiting for confirmation
             log_event("[MOVE_FORWARD] Potential obstacle (dist=" + std::to_string(front_dist_) + "), confirming... " + std::to_string(obstacle_confirm_count_));
          }
        }
        break;
      }

      case MapperState::CHECK_CORNER: {
        // No dependency on servo angle for decision: we sample left/right directly
        servo_wait_++;
        if (servo_wait_ == 1) {
          // still command servo for realism but don't use it for logic
          if (direction_ == DIR_RIGHT) { lookRight(); log_event("CHECK_CORNER: visual lookRight()"); }
          else { lookLeft(); log_event("CHECK_CORNER: visual lookLeft()"); }
        }

        // use direct laser angles for side distance
        if (servo_wait_ == SERVO_SETTLE_TICKS) {
          double side_dist = (direction_ == DIR_RIGHT) ? right_dist_ : left_dist_;
          dist_check_ = side_dist;
          std::ostringstream s; 
          s << "CHECK_CORNER: sampled side_dist=" << side_dist << " (left=" << left_dist_ << ", right=" << right_dist_ << ")";
          log_event(s.str());
          lookForward();
          log_event("CHECK_CORNER: commanded visual lookForward()");
        }

        if (servo_wait_ > 2*SERVO_SETTLE_TICKS) {
          if (dist_check_ < iterable_dist_) {
            RCLCPP_WARN(this->get_logger(), "[CHECK_CORNER] Blocked (dist=%.3f < %.3f) -> Finding space...", dist_check_, iterable_dist_);
            log_event("[CHECK_CORNER] Blocked (dist=" + std::to_string(dist_check_) + " < " + std::to_string(iterable_dist_) + ") -> FIND_SPACE");
            log_event("Direction= " + std::to_string(direction_));
            log_event("prev_direction= " + std::to_string(prev_direction_));
            log_event("front_dist= " + std::to_string(front_dist_));
            log_event("front_left_dist= " + std::to_string(front_left_dist_));
            log_event("front_right_dist= " + std::to_string(front_right_dist_));
            log_event("right_dist= " + std::to_string(right_dist_));
            log_event("left_dist= " + std::to_string(left_dist_));
            if (direction_ == DIR_RIGHT) target_yaw_ = normalizeTarget(M_PI);
            else target_yaw_ = normalizeTarget(0.0);
            prev_direction_ = direction_;
            direction_ = (direction_ == DIR_RIGHT) ? DIR_LEFT : DIR_RIGHT;
            state_ = MapperState::FIND_SPACE;
            ticks_ = 0;
            backtracked_blocks_ = 0;
            servo_wait_ = 0;
            // ensure any pending find movement is reset
            find_move_ticks_remaining_ = 0;
            find_backtracking_mode_ = false;
          } else {
            ticks_ = 0;
            RCLCPP_INFO(this->get_logger(), "[CHECK_CORNER] Clear (dist=%.3f >= %.3f) -> Descending row...", dist_check_, iterable_dist_);
             log_event("[CHECK_CORNER] Clear (dist=" + std::to_string(dist_check_) + " >= " + std::to_string(iterable_dist_) + ") -> MOVE_DOWN");
            target_yaw_ = normalizeTarget(-M_PI_2);
            state_ = MapperState::MOVE_DOWN;
          }
        }
        break;
      }


      case MapperState::FIND_SPACE: {

        /* 1. Finish the 180° turn */
        if (!performImuTurn(target_yaw_)) {
            scan_wait_ = 0;
            return;
        }
        
        /* 1b. Wait for sensor to update (stale data prevention) */
        scan_wait_++;
        if (scan_wait_ < WAIT_SCAN_TICKS) {
            moveRobot(0.0, 0.0);
            return;
        }

        /* 2. Safety check */
        if (front_dist_ <= min_safe_dist_) {
          log_event("FIND_SPACE: front blocked -> stopping mapping");
          stopMapping();
          return;
        }

        /* 3. Move forward ONE block */
        if(side_clear_count_ == 0){
          moveForwardOneBlock();
        }

        if (ticks_ != 0)
          return;   // block not completed yet

        /* 4. Commit grid position */
        if(side_clear_count_ == 0){
          // updateMapSegment(false);
          commitPrevPos();

          log_event("FIND_SPACE: moved block → curr_pos=(" +
                    std::to_string(curr_pos_[0]) + "," +
                    std::to_string(curr_pos_[1]) + ")");
        }


        /* 5. Measure side distance */
        std::ostringstream dbg;
        dbg << "FIND_SPACE: Checking side sensors: left=" << left_dist_ << " right=" << right_dist_;
        log_event(dbg.str());
        log_event("Direction= " + std::to_string(direction_));

        double side_dist = (direction_ == DIR_RIGHT)
                             ? right_dist_
                             : left_dist_;

        log_event("FIND_SPACE: side_dist=" + std::to_string(side_dist));

        if (side_dist > iterable_dist_) {
          side_clear_count_++;
          log_event("FIND_SPACE: side_clear_count=" +
                    std::to_string(side_clear_count_));
        } else {
          side_clear_count_ = 0;
        }

        /* 6. Opening confirmed */
        if (side_clear_count_ >= SIDE_CONFIRM_TICKS) {

          log_event("FIND_SPACE: opening confirmed -> turning down");
          
          /* Extra forward motion REMOVED to prevent map distortion */

          /* 7. Transition to MOVE_DOWN */
          servo_wait_ = 0;
          target_yaw_ = normalizeTarget(-M_PI_2);
          state_ = MapperState::MOVE_DOWN;
          return;
        }

        break;
      }


      case MapperState::MOVE_DOWN: {
        if (!performImuTurn(target_yaw_)) {
            scan_wait_ = 0;
            return;
        }
        
        // Wait for scan to stabilize after turn
        scan_wait_++;
        if (scan_wait_ < WAIT_SCAN_TICKS) {
            moveRobot(0.0, 0.0);
            return;
        }

        // Safety check: if blocked, don't just stop, but return to FIND_SPACE
        // UPDATED: Use separate thresholds
        if (front_dist_ <= min_safe_dist_ || front_left_dist_ <= min_safe_dist_side_ || front_right_dist_ <= min_safe_dist_side_) {
             obstacle_confirm_count_++;
             if (obstacle_confirm_count_ >= OBSTACLE_CONFIRM_TICKS) {
                RCLCPP_WARN(this->get_logger(), "[MOVE_DOWN] Blocked confirmed (f=%.2f l=%.2f r=%.2f). Switching to FIND_SPACE.", front_dist_, front_left_dist_, front_right_dist_);
                log_event("[MOVE_DOWN] Blocked confirmed -> FIND_SPACE");
                
                // Restore orientation for FIND_SPACE (along X)
                if (direction_ == DIR_RIGHT) target_yaw_ = normalizeTarget(M_PI);
                else target_yaw_ = normalizeTarget(0.0);
                prev_direction_ = direction_;
                direction_ = (direction_ == DIR_RIGHT) ? DIR_LEFT : DIR_RIGHT;
                state_ = MapperState::FIND_SPACE;
                ticks_ = 0;
                backtracked_blocks_ = 0;
                servo_wait_ = 0;
                obstacle_confirm_count_ = 0;
                // ensure any pending find movement is reset
                find_move_ticks_remaining_ = 0;
                find_backtracking_mode_ = false;
                return;
             } else {
                moveRobot(0.0, 0.0);
                log_event("[MOVE_DOWN] Potential blockage, confirming... " + std::to_string(obstacle_confirm_count_));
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

        moveForwardOneBlock(true);
        if (ticks_ == 0) {
          moveRobot(0.0, 0.0);
          prev_direction_ = direction_;
          direction_ = DIR_DOWN;
          state_ = MapperState::NEXT_ROW;
          servo_wait_ = 0;
          RCLCPP_INFO(this->get_logger(), "[MOVE_DOWN] Moved down to row %d. Preparing for NEXT_ROW.", curr_pos_[1]);
          std::ostringstream s; s << "MOVE_DOWN: new curr_pos=(" << curr_pos_[0] << "," << curr_pos_[1] << ")"; log_event(s.str());
          if (backtracked_blocks_ > 0) {
            // markCurrentObstacle();
            markObstacle(3, direction_);
            backtracked_blocks_ = 0;
          }
        }
        break;
      }

      case MapperState::NEXT_ROW: {
        servo_wait_++;
        double look_angle = (prev_direction_ == DIR_RIGHT) ? SERVO_LEFT : SERVO_RIGHT;
        if (servo_wait_ == 1) {
          publishServo(look_angle); // visual only
          log_event(std::string("NEXT_ROW: commanded visual look_angle=") + std::to_string(look_angle));
        }
        if (servo_wait_ == SERVO_SETTLE_TICKS) {
          // sample opposite side (robot frame)
          dist_check_ = (prev_direction_ == DIR_RIGHT) ? left_dist_ : right_dist_;
          lookForward();
          log_event("NEXT_ROW: sampled dist_check and commanded visual lookForward()");
        }
        if (servo_wait_ > 2*SERVO_SETTLE_TICKS) {
          if (dist_check_ > iterable_dist_) {
            RCLCPP_INFO(this->get_logger(), "[NEXT_ROW] Found re-entry path (dist=%.3f). Resuming %s.", dist_check_, (prev_direction_==DIR_RIGHT)?"RIGHT":"LEFT");
            log_event("NEXT_ROW decision: Found re-entry -> resume previous direction");
            if (prev_direction_ == DIR_RIGHT) target_yaw_ = normalizeTarget(0.0);
            else target_yaw_ = normalizeTarget(M_PI);
            direction_ = prev_direction_;
            
            if (!performImuTurn(target_yaw_)) {
                scan_wait_ = 0;
                return;
            }
            scan_wait_++;
            if (scan_wait_ < WAIT_SCAN_TICKS) {
                moveRobot(0.0, 0.0);
                return;
            }
            
            // Turn complete and scan stable
            state_ = MapperState::MOVE_FORWARD;
            blocks_moved_ = 0;
            updateMapSegment(false);
            commitPrevPos();
            re_entry = true;
            log_event("NEXT_ROW: performImuTurn returned true -> switching to MOVE_FORWARD with re_entry=true");
            
          } else {
            if (prev_direction_ == DIR_RIGHT) {
                target_yaw_ = normalizeTarget(M_PI);
                direction_ = DIR_LEFT;
            } else {
                target_yaw_ = normalizeTarget(0.0);
                direction_ = DIR_RIGHT;
            }
            
            if (!performImuTurn(target_yaw_)) {
                scan_wait_ = 0;
                return;
            }
            scan_wait_++;
            if (scan_wait_ < WAIT_SCAN_TICKS) {
                moveRobot(0.0, 0.0);
                return;
            }

            // Turn complete and scan stable
            RCLCPP_INFO(this->get_logger(), "[NEXT_ROW] No re-entry (dist=%.3f). Flipping direction.", dist_check_);
            log_event("NEXT_ROW: No re-entry -> flipping direction");
            state_ = MapperState::MOVE_FORWARD;
            blocks_moved_ = 0;
            updateMapSegment(false);
            commitPrevPos();
            markObstacle(1, direction_);
          }
        }
        break;
      }

      case MapperState::RE_ENTRY_RECOVERY: {
        log_event("RE_ENTRY_RECOVERY started");
        re_entry = false;
        re_entry_recovery = true;
        if (prev_direction_ == DIR_RIGHT) {
            target_yaw_ = normalizeTarget(M_PI);
            direction_ = DIR_LEFT;
            log_event("RE_ENTRY_RECOVERY: flipping to LEFT for recovery");
        } else {
            target_yaw_ = normalizeTarget(0.0);
            direction_ = DIR_RIGHT;
            log_event("RE_ENTRY_RECOVERY: flipping to RIGHT for recovery");
        }
        if (!performImuTurn(target_yaw_)) {
             scan_wait_ = 0;
             markObstacle(1, direction_);
             return;
        }
        scan_wait_++;
        if (scan_wait_ < WAIT_SCAN_TICKS) {
            moveRobot(0.0, 0.0);
            return;
        }

        log_event("RE_ENTRY_RECOVERY: performImuTurn done");
        while (recovery_blocks_ > 0) {
            if (front_dist_ > min_safe_dist_) {
              moveForwardOneBlock();
            } else {
              log_event("RE_ENTRY_RECOVERY: obstacle on recovery path -> stopMapping()");
              stopMapping();
              break;
            }
        }
        re_entry_recovery = false;
        state_ = MapperState::MOVE_FORWARD;
        blocks_moved_ = 0;
        log_event("RE_ENTRY_RECOVERY finished -> switching to MOVE_FORWARD");
        break;
      }

      case MapperState::STOPPED:
        moveRobot(0.0, 0.0);
        break;
    }
  }

  // // small utility: perform yaw turn using IMU (non-blocking)
  // bool performImuTurn(double target)
  // {
  //   double error = normalizeAngle(target - current_yaw_);
  //   if (std::fabs(error) < YAW_TOLERANCE) {
  //     moveRobot(0.0, 0.0);
  //     std::ostringstream s; s << "performImuTurn: reached target yaw=" << target << " current_yaw=" << current_yaw_;
  //     log_event(s.str());
  //     return true;
  //   }
  //   double sign = (error > 0) ? 1.0 : -1.0;
  //   double turn_cmd = sign * 0.8;
  //   std::ostringstream s; s << "performImuTurn: turning with cmd=" << turn_cmd << " error=" << error;
  //   log_event(s.str());
  //   moveRobot(0.0, turn_cmd);
  //   return false;
  // }

  bool performImuTurn(double target)
  {
    double error = normalizeAngle(target - current_yaw_);
    if (std::fabs(error) < YAW_TOLERANCE) {
      moveRobot(0.0, 0.0);
      std::ostringstream s; s << "performImuTurn: reached target yaw=" << target << " current_yaw=" << current_yaw_;
      log_event(s.str());
      return true;
    }
    double sign = (error > 0) ? 1.0 : -1.0;
    double turn_cmd = std::max(std::fabs(error) * 0.1, 0.2) * sign;
    std::ostringstream s; s << "performImuTurn: turning with cmd=" << turn_cmd << " error=" << error;
    log_event(s.str());
    moveRobot(0.0, turn_cmd);
    return false;
  }


  void performImuCorrection(double target) {
    double error = normalizeAngle(target - current_yaw_);
    moveRobot(speed_, error * 4.0);
    std::ostringstream s; s << "performImuCorrection: target=" << target << " error=" << error;
    log_event(s.str());
  }

  double normalizeAngle(double a) {
    double ang = a;
    while (ang > M_PI) ang -= 2.0 * M_PI;
    while (ang < -M_PI) ang += 2.0 * M_PI;
    return ang;
  }

  double normalizeTarget(double yaw) {
    while (yaw > M_PI) yaw -= 2*M_PI;
    while (yaw < -M_PI) yaw += 2*M_PI;
    return yaw;
  }

  void onTimer() {
    if (!active_) return;
    stateMachineStep();
    static int map_print_counter = 0;
    if (++map_print_counter >= 1200) {
      printMapToConsole();
      map_print_counter = 0;
    }
  }

private:
  // === parameters / tuning ===
  double speed_;
  double min_safe_dist_;
  double min_safe_dist_side_; // NEW
  double min_safe_dist_front_; // NEW
  double iterable_dist_;
  double iterable_dist_find_space_;
  int oneblock_ticks_;
  int turn_ticks_;
  int mapsize_;
  int ref_offset_;

  // === robot sensors & state ===
  double current_dist_; // meters
  double current_yaw_;
  double last_logged_yaw_;
  double target_yaw_;
  double servo_target_;
  double heading_lock_yaw_ = 0.0;
  bool heading_locked_ = false;

  // === mapping data ===
  std::vector<std::vector<int>> grid_map_;
  std::vector<int> curr_pos_{0,0};
  std::vector<int> prev_pos_{0,0};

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

  // counters
  int ticks_;
  int servo_wait_;
  int blocks_moved_;
  int backtracked_blocks_;
  int recovery_blocks_;
  float dist_check_;

  // ---------------------------
  // NEW: non-blocking movement scheduling for FIND_SPACE
  // ---------------------------
  int find_move_ticks_remaining_;  // remaining timer ticks to execute a scheduled move
  bool find_backtracking_mode_;    // true==this scheduled move is a single-block backtrack
  int scan_wait_ = 0;

  // ROS communications
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;  
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr servo_pub_;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr control_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_front_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_front_left_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_front_right_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_left_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_right_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

  rclcpp::TimerBase::SharedPtr timer_;
}; // class UltraMapper
