# Run `r001_2026-12-13_ros2_baseline` — ROS 2 Humble + Gazebo Validation

Full validation record of [`core/`](../../core/) running inside the unified ROS 2 Humble + Gazebo Classic bridge ([`environments/ros2_gazebo`](../../environments/ros2_gazebo/README.md)) across 7 indoor topologies.

---

## 1. Environment & Vehicle Setup (`ultra_robot`)

<p align="center">
  <img src="images/ultra_robot_layout.png" alt="ultra_robot Center-2WD + 4 Passive Casters & 5x Ray Sensor Geometry" width="900"/>
</p>

| Component | Details | Reference |
| --- | --- | --- |
| **Simulator & Bridge** | ROS 2 Humble + Gazebo Classic (`ultra_ros_bridge_node` ticking `core/` at `20 Hz` on `/clock` sim time) | [`environments/ros2_gazebo/README.md`](../../environments/ros2_gazebo/README.md) |
| **Chassis & Drivetrain** | `0.30 m × 0.20 m × 0.10 m` box (`5.0 kg`, `base_link` at `z = 0.10 m`). **Center 2 wheels (`x = 0.0, y = ±0.12 m`) are the ONLY driven wheels** (`r = 0.05 m`, `0.02 m` wide, `wheel_separation = 0.24 m`, `μ = 1.0`, `100 Nm` max torque) so in-place turns pivot around `base_link`. **Front 2 (`x = +0.11 m, y = ±0.12 m`) and rear 2 (`x = -0.11 m, y = ±0.12 m`) are passive low-friction casters** (`μ = 0.001`) to prevent pitching/toppling without resisting rotation or causing Gazebo ODE 4WD arcing. | [`ultra_robot.urdf.xacro`](../../environments/ros2_gazebo/src/ultra_map_sim/urdf/ultra_robot.urdf.xacro) |
| **Sensor Placement** | **5× Ultrasonic Ray Sensors** (`20 Hz`, `5` rays over `±0.15 rad` / `~17.2°` FOV, `0.02–4.0 m`, `0.01 m` res, mounted at `z = +0.06 m` on `base_link`): `front` (`0°`, `x=+0.15, y=0.0`), `front_left` (`+45°`, `x=+0.14, y=+0.08`), `front_right` (`-45°`, `x=+0.14, y=-0.08`), `left` (`+90°`, `x=-0.05, y=+0.11`), `right` (`-90°`, `x=-0.05, y=-0.11`). **IMU** at `(0, 0, +0.06 m)` (`50 Hz`). | [`ultra_robot.urdf.xacro`](../../environments/ros2_gazebo/src/ultra_map_sim/urdf/ultra_robot.urdf.xacro) · [`ultra_ros_bridge.hpp`](../../environments/ros2_gazebo/src/ultra_map_sim/include/ultra_map_sim/ultra_ros_bridge.hpp) |
| **Configuration** | `oneblock_dist_m: 0.30`, `map_size: 64`, `speed_mps: 0.50`, `turn_kp: 1.50`, `heading_ki: 0.0`, `hybrid_band_cols: 32` | [`params.yaml`](params.yaml) |
| **Web Console** | Built-in HTTP + WebSocket dashboard served on `http://localhost:8081/` (`map_delta`, `map_chunk`, navigation & logs) | [`environments/ros2_gazebo/README.md`](../../environments/ros2_gazebo/README.md) |

---

## 2. Validated Room Scenarios, Maps & Videos

> **Media & Logs:** Full `.mp4`/`.mkv`/`.webm` recordings and `.log` traces ([`r001_ros2_logs.zip`](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/r001_ros2_logs.zip)) are gitignored under `media/` locally and hosted on the **[`v0.1.0` GitHub Release](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/tag/v0.1.0)**.

| World | Topology & Challenge | Mapping Result | Navigation Result | Map File | Videos & Logs (`v0.1.0` Release / Local `media/`) |
| --- | --- | --- | --- | --- | --- |
| [`square`](../../environments/ros2_gazebo/src/ultra_map_sim/worlds/square.world) | Closed `3.6 m × 3.6 m` room — baseline perimeter sweep & return | `144` free cells, `48.289 m` | P2P `(32,32)↔(43,21)` (`10.47 m`) + full-coverage scan (`44.70 m` scan, `55.169 m` total) | [`square_mapping.txt`](maps/square_mapping.txt) | Mapping: [MP4](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/square_mapping.mp4) · [MKV](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/square_mapping.mkv) · [Log](media/square_mapping.log)<br/>Nav: [MP4](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/square_navigation.mp4) · [MKV](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/square_navigation.mkv) · [Log](media/square_navigation.log) |
| [`plus`](../../environments/ros2_gazebo/src/ultra_map_sim/worlds/plus.world) | Symmetric 4-way (`+`) junction — multi-branch corridor exploration | `81` free cells, `29.209 m` | Hybrid (`17×17`) P2P `(35,43)→(32,32)→(39,39)` (`8.819 m`) | [`plus_mapping.txt`](maps/plus_mapping.txt) | Mapping: [MP4](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/plus_mapping.mp4) · [MKV](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/plus_mapping.mkv) · [Log](media/plus_mapping.log)<br/>Nav: [MP4](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/plus_navigation.mp4) · [MKV](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/plus_navigation.mkv) · [Log](media/plus_navigation.log) |
| [`plus_obstacle`](../../environments/ros2_gazebo/src/ultra_map_sim/worlds/plus_obstacle.world) | Plus (`+`) room with `0.6 m × 0.6 m` center obstacle — isolation & full-scan routing | `117` free cells, `46.718 m` | Full-coverage scan (`46.767 m`) | [`plus_obstacle.txt`](maps/plus_obstacle.txt) | Mapping: [MP4](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/plus_obstacle_mapping.mp4) · [MKV](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/plus_obstacle_mapping.mkv) · [Log](media/plus_obstacle_mapping.log)<br/>Nav: [MP4](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/plus_obstacle_navigation.mp4) · [MKV](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/plus_obstacle_navigation.mkv) · [Log](media/plus_obstacle_navigation.log) |
| [`h_shape`](../../environments/ros2_gazebo/src/ultra_map_sim/worlds/h_shape.world) | `H`-shaped dual wings connected by central bridge | `66` free cells, `26.854 m` | Hybrid (`17×17`) P2P `(32,32)→(42,22)→(42,32)` (`12.361 m`) | [`h_mapping.txt`](maps/h_mapping.txt) | Mapping: [MP4](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/h_mapping.mp4) · [MKV](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/h_mapping.mkv) · [Explained WebM](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/h_mapping_explained_sample.webm) · [Log](media/h_mapping.log)<br/>Nav: [MP4](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/h_navigation.mp4) · [MKV](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/h_navigation.mkv) · [Explained WebM](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/h_navigation_explained_sample.webm) · [Log](media/h_navigation.log) |
| [`s_shape`](../../environments/ros2_gazebo/src/ultra_map_sim/worlds/s_shape.world) | `S`-shaped winding corridor — sequential 180° turns | `84` free cells, `36.120 m` | Hybrid (`17×17`) P2P `(32,32)→(43,32)→(33,43)` (`21.468 m`) | [`s_mapping.txt`](maps/s_mapping.txt) | Mapping: [MP4](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/s_mapping.mp4) · [MKV](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/s_mapping.mkv) · [Log](media/s_mapping.log)<br/>Nav: [MP4](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/s_navigation.mp4) · [MKV](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/s_navigation.mkv) · [Log](media/s_navigation.log) |
| [`t_shape`](../../environments/ros2_gazebo/src/ultra_map_sim/worlds/t_shape.world) | `T`-junction — asymmetric branch discovery & frontier completion | `65` free cells, `23.386 m` | Hybrid (`17×17`) P2P `(32,32)→(38,21)` (`5.203 m`) | [`t_mapping.txt`](maps/t_mapping.txt) | Mapping: [MP4](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/t_mapping.mp4) · [MKV](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/t_mapping.mkv) · [Log](media/t_mapping.log)<br/>Nav: [MP4](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/t_navigation.mp4) · [MKV](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/t_navigation.mkv) · [Log](media/t_navigation.log) |
| [`u_shape`](../../environments/ros2_gazebo/src/ultra_map_sim/worlds/u_shape.world) | Non-convex `U`-corridor — dead-end recovery (`FIND_SPACE` / `EXPLORE_UNKNOWN`) | `64` free cells, `27.583 m` | Offline P2P `(32,32)→(43,32)` (`9.444 m`) | [`u_mapping.txt`](maps/u_mapping.txt) | Mapping: [MP4](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/u_mapping.mp4) · [MKV](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/u_mapping.mkv) · [Log](media/u_mapping.log)<br/>Nav: [MP4](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/u_navigation.mp4) · [MKV](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/u_navigation.mkv) · [Log](media/u_navigation.log) |

---

## 3. Room Layouts, Mapping Grids & Navigation Results

Each figure below compares the exact Gazebo `.world` room geometry (frame-aligned to the robot's start heading), the mapped 2-bit occupancy grid (`maps/*.txt`), and the verified navigation path traced from the run logs (`media/*_navigation.log`):

### Square (`square`)
<p align="center">
  <img src="images/square_summary.png" alt="Square Room Geometry, Occupancy Grid, and Full-Coverage Navigation" width="900"/>
</p>

- **Videos:** [Mapping (`square_mapping.mp4`)](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/square_mapping.mp4) | [Navigation (`square_navigation.mp4`)](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/square_navigation.mp4) | **Map:** [`maps/square_mapping.txt`](maps/square_mapping.txt)

### Plus (`plus`)
<p align="center">
  <img src="images/plus_summary.png" alt="Plus Room Geometry, Occupancy Grid, and Hybrid P2P Navigation" width="900"/>
</p>

- **Videos:** [Mapping (`plus_mapping.mp4`)](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/plus_mapping.mp4) | [Navigation (`plus_navigation.mp4`)](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/plus_navigation.mp4) | **Map:** [`maps/plus_mapping.txt`](maps/plus_mapping.txt)

### Plus + Obstacle (`plus_obstacle`)
<p align="center">
  <img src="images/plus_obstacle_summary.png" alt="Plus Obstacle Room Geometry, Occupancy Grid, and Full-Coverage Scan" width="900"/>
</p>

- **Videos:** [Mapping (`plus_obstacle_mapping.mp4`)](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/plus_obstacle_mapping.mp4) | [Navigation (`plus_obstacle_navigation.mp4`)](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/plus_obstacle_navigation.mp4) | **Map:** [`maps/plus_obstacle.txt`](maps/plus_obstacle.txt)

### `H`-Shape (`h_shape`)
<p align="center">
  <img src="images/h_shape_summary.png" alt="H-Shape Room Geometry, Occupancy Grid, and Hybrid P2P Navigation" width="900"/>
</p>

- **Videos:** [Mapping (`h_mapping.mp4`)](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/h_mapping.mp4) ([Explained WebM](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/h_mapping_explained_sample.webm)) | [Navigation (`h_navigation.mp4`)](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/h_navigation.mp4) ([Explained WebM](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/h_navigation_explained_sample.webm)) | **Map:** [`maps/h_mapping.txt`](maps/h_mapping.txt)

### `S`-Shape (`s_shape`)
<p align="center">
  <img src="images/s_shape_summary.png" alt="S-Shape Room Geometry, Occupancy Grid, and Hybrid P2P Navigation" width="900"/>
</p>

- **Videos:** [Mapping (`s_mapping.mp4`)](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/s_mapping.mp4) | [Navigation (`s_navigation.mp4`)](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/s_navigation.mp4) | **Map:** [`maps/s_mapping.txt`](maps/s_mapping.txt)

### `T`-Shape (`t_shape`)
<p align="center">
  <img src="images/t_shape_summary.png" alt="T-Shape Room Geometry, Occupancy Grid, and Hybrid P2P Navigation" width="900"/>
</p>

- **Videos:** [Mapping (`t_mapping.mp4`)](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/t_mapping.mp4) | [Navigation (`t_navigation.mp4`)](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/t_navigation.mp4) | **Map:** [`maps/t_mapping.txt`](maps/t_mapping.txt)

### `U`-Shape (`u_shape`)
<p align="center">
  <img src="images/u_shape_summary.png" alt="U-Shape Room Geometry, Occupancy Grid, and Offline P2P Navigation" width="900"/>
</p>

- **Videos:** [Mapping (`u_mapping.mp4`)](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/u_mapping.mp4) | [Navigation (`u_navigation.mp4`)](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/download/v0.1.0/u_navigation.mp4) | **Map:** [`maps/u_mapping.txt`](maps/u_mapping.txt)
