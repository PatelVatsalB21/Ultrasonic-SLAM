# ROS 2 + Gazebo Environment (`ultra_map_sim`)

This environment runs a single unified ROS 2 Humble bridge node (`ultra_ros_bridge_node`) that wraps the portable C SLAM API in [`core/`](../../core/) (`ultra_api.h` / `ultra_api.cpp`), replacing the legacy monolithic FSM nodes archived in [`legacy/ros2_gazebo/`](../../legacy/ros2_gazebo/).

## Architecture Overview

- **`ultra_ros_bridge_node`**: Subscribes to `/us/{front,front_left,front_right,left,right}`, `/imu`, `/odom`, and control topics (`/start_mapping`, `/start_nav`, `/nav_target`, `/estop`, `/pause_slam`), drives `core/` at 20 Hz on ROS simulation time, and publishes `/cmd_vel`, `/ultra_map`, `/planned_path`, and `/nav_status`.
- **Built-in HTTP + WebSocket Dashboard**: Serves the 4-tab UI (`web/{index.html,app.js,style.css}`) on `http://localhost:8081/` (single-port HTTP + WS `/ws` matching `vehicles/esp32_4wd_v1/data/`), including live `map_delta` streaming, Hybrid `map_chunk` streaming, Calibration primitives/jog, Navigation workflows, and Log console.
- **Modular Vehicle Profiles**: Drop custom chassis/topic/parameter YAMLs into `src/ultra_map_sim/config/vehicles/` and launch with `params_file:=...`.

## Build (Ubuntu 22.04 + ROS 2 Humble)

```bash
cd /path/to/Ultrasonic-SLAM/environments/ros2_gazebo
colcon build --symlink-install
source install/setup.bash
```

Run standalone C++ helper unit tests via `ctest`:

```bash
colcon test --packages-select ultra_map_sim
colcon test-result --verbose
```

## Launch

- **Mapping + Web UI (`http://localhost:8081/`)**:
  ```bash
  ros2 launch ultra_map_sim sim.launch.py world:=square autostart:=true
  ```
- **RViz Visualization + Sim**:
  ```bash
  ros2 launch ultra_map_sim map_view.launch.py world:=curved_o_shape gui:=false
  ```
- **Autonomous Navigation from Saved Map**:
  ```bash
  ros2 launch ultra_map_sim nav.launch.py world:=h_shape_3x map_file:=map_output.txt nav_start_x:=10 nav_start_y:=10
  ```
- **Calibration Playground**:
  ```bash
  ros2 launch ultra_map_sim calib.launch.py world:=calibration
  ```
