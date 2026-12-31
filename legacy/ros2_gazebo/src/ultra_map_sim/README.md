# UltraMapSim: Autonomous Mapping & Navigation System

**ROS 2 & Gazebo Simulation Environment for Platform-Agnostic Grid Mapping and Navigation**

---

## 📌 System & Architectural Overview

The `ultra_map_sim` package provides a standalone simulation, mapping, and navigation stack operating within **ROS 2** and **Gazebo**.

The core mapping and navigation algorithms are designed to be **platform-agnostic**: they do not depend on specific drive configurations, wheel layouts, or vehicle mechanics. Instead, they interact solely through standard, decoupled ROS 2 interfaces:

### Standard ROS 2 Interface Specifications

```
                     +---------------------------------------+
                     |         Simulated Environment         |
                     |           (Gazebo Classic 11)         |
                     +---------------------------------------+
                        |            |            |        ^
           /us/* (Scans)| /odom (Pos)| /imu (Yaw) |        | /cmd_vel
                        v            v            v        |
           +-----------------------------------------------+--+
           |               Mapping & Navigation Logic          |
           |     (ultra_mapper_node  /  ultra_nav_node)        |
           +--------------------------------------------------+
                                   |
                     JSON File / Status Telemetry
                                   v
           +--------------------------------------------------+
           |         Web Dashboard (nav_server.py)            |
           |             http://localhost:8080 / 8081         |
           +--------------------------------------------------+
```

* **Motion Commands (`/cmd_vel`)**: Standard `geometry_msgs/msg/Twist` (`linear.x`, `angular.z`).
* **Position & Distance Feedback (`/odom`)**: Standard `nav_msgs/msg/Odometry` tracking metric displacement.
* **Heading Orientation (`/imu`)**: Standard `sensor_msgs/msg/Imu` providing orientation quaternions converted to planar yaw.
* **Range Perception (`/us/*`)**: Standard `sensor_msgs/msg/LaserScan` range beams (`/us/front`, `/us/front_left`, `/us/front_right`, `/us/left`, `/us/right`).
* **Mapping Trigger (`/start_mapping`)**: `std_msgs/msg/Bool` trigger to initialize autonomous room coverage.
* **Telemetry & Dashboard**: JSON status output consumed by the lightweight `nav_server.py` web dashboard.

---

## 🛠️ Complete Linux Setup Guide (Ubuntu 22.04 LTS + ROS 2 Humble)

This setup is tested and verified for **Ubuntu 22.04 LTS (Jammy Jellyfish)**.

### 1. ROS 2 Humble Desktop Installation
```bash
# Set locale
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Enable Universe repository & add ROS 2 GPG key
sudo apt install -y software-properties-common curl gnupg lsb-release
sudo add-apt-repository universe -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(source /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# Install ROS 2 Humble Desktop and Dev Tools
sudo apt update
sudo apt install -y ros-humble-desktop ros-dev-tools python3-colcon-common-extensions
```

### 2. Gazebo Classic 11 & ROS Plugins Installation
```bash
# Add OSRF Gazebo repository
wget https://packages.osrfoundation.org/gazebo.key -O - | sudo gpg --dearmor -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.ros.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null

sudo apt update
sudo apt install -y gazebo libgazebo-dev \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-ros \
    ros-humble-gazebo-plugins \
    ros-humble-robot-state-publisher \
    ros-humble-xacro \
    ros-humble-joint-state-publisher \
    ros-humble-tf2 \
    ros-humble-tf2-geometry-msgs
```

### 3. Workspace Build & Environment Setup
```bash
# Navigate to workspace
cd ~/ros2_ws

# Setup rosdep
sudo rosdep init 2>/dev/null || true
rosdep update
rosdep install --from-paths src --ignore-src -r -y

# Build package
colcon build --symlink-install --packages-select ultra_map_sim

# Add automatic sourcing to ~/.bashrc
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
echo "export GAZEBO_PLUGIN_PATH=\$GAZEBO_PLUGIN_PATH:/opt/ros/humble/lib" >> ~/.bashrc
source ~/.bashrc
```

---

## 🚀 Variable Run-Time Launch System

The launch files support dynamic parameterization to allow seamless testing across any room world, headless simulation on low-resource machines, and single-command startup.

### 1. `sim.launch.py` (Autonomous Mapper Simulation)
Spawns the simulation environment, starts the mapper node, and optionally triggers mapping and the web dashboard automatically.

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `world` | string | `curved_o_shape` | Target room world (e.g. `maze`, `h_shape_3x`, `plus`, etc.) |
| `gui` | bool | `true` | Set `false` for headless Gazebo (**saves 60-70% CPU / 1GB RAM**) |
| `autostart` | bool | `false` | When `true`, automatically begins mapping after 5s stabilization |
| `dashboard` | bool | `false` | When `true`, automatically launches the web dashboard server |
| `port` | string | `8081` | HTTP port for mapper dashboard |
| `params_file`| string | `config/params.yaml`| Path to custom mapper parameters |
| `x`, `y`, `z`, `Y` | string | *(auto)* | Pose override (defaults to world's pre-calibrated origin) |

**Usage Examples**:
```bash
# All-in-one single command: headless simulation in maze room + auto-start mapping + web dashboard
ros2 launch ultra_map_sim sim.launch.py world:=maze gui:=false autostart:=true dashboard:=true

# Standard visual test in curved_o_shape
ros2 launch ultra_map_sim sim.launch.py world:=curved_o_shape gui:=true
```

### 2. `nav.launch.py` (Autonomous Navigator)
Loads a pre-built map, spawns in any of the 16 simulation worlds with matching coordinates, and starts the path planner.

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `world` | string | `h_shape_3x` | Room world to navigate |
| `gui` | bool | `true` | Headless option (`gui:=false`) |
| `dashboard` | bool | `false` | Launches web dashboard server on port 8080 |
| `port` | string | `8080` | HTTP port for navigator dashboard |
| `map_file` | string | `map_output.txt`| Map grid file to load |
| `params_file`| string | `config/nav_params.yaml` | Nav parameters YAML |
| `x`, `y`, `z`, `Y` | string | *(auto)* | Spawn coordinates override |

**Usage Example**:
```bash
ros2 launch ultra_map_sim nav.launch.py world:=h_shape_3x dashboard:=true gui:=true
```

### 3. `map_view.launch.py` (Simulation + RViz2)
Launches the simulation together with a preconfigured RViz2 display (`ultra_map.rviz` showing RobotModel, TF, LaserScans, and Odometry).
```bash
ros2 launch ultra_map_sim map_view.launch.py world:=square gui:=false
```

---

## 🗺️ Simulated Room Environments & Test Matrix

The package contains 16 simulation worlds, each with automatic pre-calibrated spawn coordinates:

| World Name | Description / Environment Type | Default Spawn `(x, y, z, Yaw)` |
| :--- | :--- | :--- |
| `curved_o_shape` | Curved continuous loop | `(-0.5, 3.1, 0.1, 0.0)` |
| `c_shape_curved` | Curved C-shaped corridor | `(0.0, 3.0, 0.1, 0.0)` |
| `s_shape_curved` | Curved S-shaped corridor | `(0.0, 3.0, 0.1, 0.0)` |
| `h_shape_3x` | Large multi-corridor H-room | `(-5.5, 5.5, 0.1, -1.57)` |
| `h_shape` | Standard H-room | `(1.7, 1.7, 0.1, -1.57)` |
| `maze` | Complex multi-turn maze | `(-2.2, 2.2, 0.1, 0.0)` |
| `plus` | 4-way cross room | `(0.7, 1.5, 0.1, 3.14159)` |
| `plus_obstacle` | Plus room with internal pillar | `(-0.5, 1.5, 0.1, 0.0)` |
| `square` | 4x4m bounded square room | `(-1.7, 1.7, 0.1, 0.0)` |
| `u_shape` | U-bend corridor | `(-1.5, 1.8, 0.1, 0.0)` |
| `s_shape` | Orthogonal S-corridor | `(-1.7, 1.7, 0.1, -1.57)` |
| `t_shape` | T-junction room | `(-1.7, 1.7, 0.1, 0.0)` |
| `o_shape` | Orthogonal O-loop | `(-1.7, 1.7, 0.1, 0.0)` |
| `v_shape` | V-angle room | `(-1.7, 1.7, 0.1, 0.0)` |
| `x_shape` | Diagonal cross room | `(0.0, 1.7, 0.1, 0.0)` |
| `triangle` | Triangular perimeter room | `(-2.3, -2.6, 0.1, 0.0)` |

---

## 🧠 Mapping & Navigation Logic Architecture

The mapping and path planning modules operate as self-contained state machines:

### 1. `ultra_mapper_node` (Autonomous Room Exploration & Mapping)
* **Lattice-Anchored Dead-Reckoning**: Integrates linear displacement along the IMU heading vector to track position on a discrete metric grid (`oneblock_dist_m: 0.30`).
* **State Machine Flow**:
  1. `IDLE`: Awaiting start command on `/start_mapping`.
  2. `CORNER_ALIGN`: Measures surrounding boundary walls to establish a wall-referenced metric origin.
  3. `MOVE_FORWARD`: Drives along the active sweep lane, updating grid cells as `GRID_FREE` and marking parallel walls.
  4. `CHECK_CORNER`: Detects row boundaries or obstacles ahead.
  5. `FIND_SPACE`: Adjusts lane clearance to prepare for row transitions.
  6. `MOVE_DOWN`: Executes adaptive step-down to shift to the adjacent unmapped lane.
  7. `NEXT_ROW`: Rotates 180° via proportional IMU heading control to begin sweeping the next row.
  8. `EXPLORE_UNKNOWN`: Post-sweep frontier exploration targeting isolated unmapped cells using a 4-directional Dijkstra pathfinder.
  9. `STOPPED`: Finalizes the grid map and exports `map_output.txt`.

### 2. `ultra_nav_node` (Path Planning & Navigation)
* **8-Directional Turn-Aware Dijkstra**: Plans shortest paths over the loaded grid map with turn penalties to prioritize straight trajectories.
* **Obstacle Inflation**: Dynamic soft and hard penalties to prevent clipping wall corners.
* **Wall-Snap & Drift Bounding**: Nudges grid reference when confirmed walls are detected in range, maintaining alignment over long runs.

---

## 📦 Archived Simulation Runs (Baseline Records)

The following rooms were mapped using the exact parameters and source code in `src/ultra_map_sim/src` and archived with their full logs, generated maps, status JSONs, and screen recordings:

| Room | Archive Folder | Map Output | Debug Log | Terminal Log | Status JSON | Screen Recording |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `h_shape_3x` | `archive/h_shape_3x_mapping/` | `map_output.txt` | `ultra_debug.log` | `ros_terminal_log.txt` | `mapper_status.json` | — |
| `h_shape` | `archive/h_shape_mapping/` | `map_output.txt` | `ultra_debug.log` | `ros_terminal_log.txt` | `mapper_status.json` | `h_shape_map.mkv` |
| `plus` | `archive/plus_mapping/` | `map_output.txt` | `ultra_debug.log` | `ros_terminal_log.txt` | `mapper_status.json` | `plus_mapping.mkv` |
| `square` | `archive/square_mapping/` | `map_output.txt` | `ultra_debug.log` | — | `mapper_status.json` | `square_mapping.mkv` |
| `s_shape` | `archive/s_shape_mapping/` | `map_output.txt` | `ultra_debug.log` | `ros_terminal_log.txt` | `mapper_status.json` | `s_shape_mapping.mkv` |
| `u_shape` | `archive/u_shape_mapping/` | `map_output.txt` | `ultra_debug.log` | `ros_terminal_log.txt` | `mapper_status.json` | `u_shape_mapping.mkv` |
