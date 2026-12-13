# Ultrasonic-SLAM

**Indoor mapping and autonomous navigation without LiDAR or cameras — replacing a \$100+ laser scanner with 5 low-cost ultrasonic sensors inside a deterministic, hardware-agnostic C/C++ SLAM core.**

[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![Core](https://img.shields.io/badge/Core-C%2B%2B17%20%2F%20C%20ABI-informational)](core/include/ultra_api.h)
[![Version](https://img.shields.io/badge/Version-0.1.0-orange)](core/include/ultra_api.h)
[![Targets](https://img.shields.io/badge/Targets-Embedded%20MCU%20%7C%20ROS%202%20Humble%20%7C%20Desktop%20Sim-brightgreen)](#quick-start)

> **Demo:** [Watch Mapping & Navigation Preview (`merged_mapping_preview.mp4`)](docs/media/merged_mapping_preview.mp4)

<p align="center">
  <img src="docs/media/concept_lidar_vs_ultrasonic.jpg" alt="Ultrasonic-SLAM: Replacing LiDAR with 5 Ultrasonic Sensors" width="860"/>
</p>

---

## Why Ultrasonic-SLAM?

Every differential-drive or skid-steer indoor robot already needs wheel odometry and an IMU for basic motion control. The expensive bottleneck in classical SLAM is the **rangefinder**—typically a \$100+ spinning LiDAR or depth camera paired with a Linux SBC to process dense point clouds.

**Ultrasonic-SLAM replaces the LiDAR core—not your robot's drivetrain:**

- **5 Ultrasonic Sensors (`~1 USD` each) instead of LiDAR:** Uses five fixed sensors at `0°`, `±45°`, and `±90°` combined with standard IMU heading and wheel odometry.
- **Runs on Bare-Metal MCUs *and* ROS 2:** Written in dependency-free C++17 behind a clean `extern "C"` API ([`ultra_api.h`](core/include/ultra_api.h)). Zero Arduino, RTOS, or ROS coupling inside [`core/`](core/).
- **Zero Dynamic Runtime Heap:** All occupancy grids (`2 bits/cell` = `4 cells/byte`) and planner buffers are allocated once on mode start and freed on stop—no `std::vector` churn during execution.
- **Deterministic 20 Hz Loop (`50 ms`):** A single non-blocking `ultra_update()` tick drives mapping, drift compensation, obstacle avoidance, and trajectory planning.
- **Offline & Hybrid Modes for Both Mapping and Navigation:** Run completely standalone on-device, or stream map chunks / sliding windows over Wi-Fi/WebSockets to explore rooms larger than microcontroller SRAM.

---

## Concept & Hardware-Agnostic Architecture

Instead of storing thousands of floating-point laser hits, Ultrasonic-SLAM discretizes an indoor space into a **pose-anchored cell lattice** sized to the robot's footprint (`oneblock_dist_m`, e.g., `0.30 m`):

1. **Continuous Intra-Cell Odometry:** Between cell boundaries, signed wheel displacement (`ds`) is integrated along the fused IMU yaw.
2. **Lattice Centering + Drift Layers:** At each block commit, the reference anchor snaps toward the ideal cell center while optional **Corner-Align**, **Wall-Snap**, **Hard Heading Squaring** (wall slope regression), and **Slip Feed-Forward** cancel real-world tyre scrub and gyro drift.

<p align="center">
  <img src="docs/media/concept_drift_compensation.jpg" alt="Pose-Anchored Lattice and Multi-Layer Drift Compensation" width="860"/>
</p>

### Sensor Geometry & HAL Boundary

The core knows nothing about pins, I2C/SPI buses, PWM timers, or ROS topics. Any robot or simulator plugs in through [`ultra_hal_t`](core/include/ultra_hal.h):

```mermaid
flowchart LR
    subgraph Robot["Any Robot or Simulator (HAL Implementer)"]
        direction TB
        US["5x Ultrasonic Sensors<br/>0°, +45°, -45°, +90°, -90°"]
        IMU["IMU Yaw (-π, π] CCW+"]
        ODO["Signed Wheel Odom (m)"]
        DRV["Drivetrain /cmd_vel<br/>(linear m/s, angular rad/s)"]
    end

    subgraph Core["core/ (Portable C++17 + C ABI)"]
        direction TB
        HAL["ultra_hal_t<br/>Callbacks"]
        MAP["UltraMapperCore<br/>Offline &amp; Hybrid"]
        NAV["UltraNavCore<br/>Offline &amp; Hybrid"]
        HAL --> MAP
        HAL --> NAV
    end

    US --> HAL
    IMU --> HAL
    ODO --> HAL
    MAP --> DRV
    NAV --> DRV

    A1["Real Hardware<br/>(e.g. vehicles/esp32_4wd_v1)"] -. "implements" .-> Robot
    A2["ROS 2 + Gazebo<br/>(environments/ros2_gazebo)"] -. "implements" .-> Robot
    A3["Desktop Host Sim<br/>(environments/host_sim)"] -. "implements" .-> Robot
```

---

## How Mapping Works (`UltraMapperCore`)

> Detailed FSM states, transitions, and streaming protocol: **[`docs/mapping.md`](docs/mapping.md)**

Rather than random wandering, the mapper sweeps an unknown room systematically in rows—marking cells as **Free (`.`)**, **Wall (`#`)**, or **Unknown (`?`)**—and automatically recovers into missed corridors or rooms with concave corners (`U`, `H`, `S`, `T`, `+` shapes):

```mermaid
flowchart LR
    CA["CORNER_ALIGN<br/>(Boot squaring)"] --> MF["MOVE_FORWARD<br/>(Sweep row &amp; mark)"]
    MF -->|"Wall / ±45° corner"| CC["CHECK_CORNER"]
    CC -->|"Side blocked"| FS["FIND_SPACE<br/>(Seek gap + overshoot)"]
    CC -->|"Side open"| MD["MOVE_DOWN<br/>(Step row)"]
    FS --> MD
    MD --> NR["NEXT_ROW<br/>(Turn 180° sweep)"]
    NR --> MF
    MF -->|"Branch missed"| EX["EXPLORE_UNKNOWN<br/>(Frontier planner)"]
    EX --> MF
    EX -->|"Done"| STOP(["STOPPED"])
```

- **Offline Mapping (`ULTRA_MODE_MAP_OFFLINE`):** Stores the full `map_size × map_size` 2-bit-packed grid and frontier scratch in device memory.
- **Hybrid Mapping (`ULTRA_MODE_MAP_HYBRID`):** Holds only a narrow **`band_cols × 3` rolling row band** on the microcontroller and streams evicted lines via `hal->map_chunk()` (with back-pressure and optional `hal->region_fetch()` for re-entry into earlier rooms).

<p align="center">
  <img src="docs/media/concept_mapping_lattice.jpg" alt="How Mapping Works — Pose-Anchored Lattice and Serpentine Sweep" width="860"/>
</p>

---

## How Navigation Works (`UltraNavCore`)

> Detailed planner logic, obstacle recovery, and hybrid windowing: **[`docs/navigation.md`](docs/navigation.md)**

Once a room is mapped (adopted directly via `ultra_nav_use_current_map()` or loaded from ASCII `?`/`.`/`#` via `ultra_nav_load_map()`), the navigator plans and executes collision-free routes:

<p align="center">
  <img src="docs/media/concept_navigation_dijkstra.jpg" alt="How Navigation Works — 8-Dir Turn-Aware Dijkstra and Replanning" width="860"/>
</p>

<p align="center">
  <img src="docs/media/concept_nav_coverage.jpg" alt="Full-Coverage Navigation and Cooperative Safety Hooks" width="860"/>
</p>

```mermaid
flowchart LR
    POS["AWAITING_POSITION"] -->|"Set (x, y, yaw)"| IDLE["IDLE"]
    IDLE -->|"Point-to-Point"| PLAN["PLANNING<br/>(8-dir Turn-Aware Dijkstra)"]
    IDLE -->|"Full Coverage"| SCAN["FULL_SCAN_PLANNING"]
    PLAN --> TURN["TURNING"]
    SCAN --> TURN
    TURN --> MOVE["MOVING<br/>(Pose-anchored)"]
    MOVE -->|"Unexpected obstacle"| OBS["OBSTACLE_DETECTED<br/>→ REPLANNING"]
    OBS --> TURN
    MOVE -->|"Goal / Sweep done"| ARR(["ARRIVED / STOPPED"])
```

- **8-Direction Turn-Aware Dijkstra:** Penalizes wall-adjacent cells (`nav_inflate_cost`) and sharp direction changes (`turn_penalty`) to generate smooth, driveable trajectories rather than jagged diagonals.
- **Point-to-Point & Full-Coverage Modes:** Drive to any valid `(x, y)` coordinate (`ultra_nav_set_target()`) or autonomously visit every reachable free cell (`ultra_nav_start_scan()`) for cleaning/inspection robots.
- **Live Obstacle Replanning:** When ultrasonic readings detect a new unmapped object blocking the active path, the navigator marks the cell and immediately replans around it.
- **Offline & Hybrid Navigation:** Run completely on-device, or use `ultra_nav_hybrid_begin()` to hold only a **`(2·win_r + 1)²` local sliding window** on the MCU while a browser/server supplies global waypoints.

---

## Built-In Real-Time Web Console

Both the simulation bridge and the reference embedded firmware serve the same **4-tab WebSocket Dashboard** (`http://localhost:8081/` in simulation, or the device SoftAP on hardware) for live monitoring, wireless calibration, and mission control:

| Live Mapping (`Map`) | Autonomous Pathing (`Navigate`) | Tuning & Primitives (`Calibration`) |
| --- | --- | --- |
| <img src="docs/media/webui_map.png" alt="Web UI Live Mapping Tab"/> | <img src="docs/media/webui_nav.png" alt="Web UI Navigate Tab"/> | <img src="docs/media/webui_calib.png" alt="Web UI Calibration Tab"/> |

| Tab | Capabilities |
| --- | --- |
| **Calibration** | One-click motion primitives (`1 block fwd/rev`, `90° CW/CCW`), live 5-sensor/IMU telemetry, config editor, and OTA firmware upload |
| **Map** | Live occupancy grid rendering (`map_delta` / Hybrid `map_chunk` streaming), Offline vs. Hybrid toggle, start/pause/estop, and map export |
| **Navigate** | Click-to-set robot pose and goal cell, planned path overlay, full-coverage scan trigger, manual jog override, and live obstacle replanning |
| **Log** | Streaming non-blocking diagnostic console with warning/error filtering |

---

## Validated Scenarios (`runs/`)

Seven multi-corridor and obstacle room topologies validated across mapping and navigation in [`runs/r001_2026-12-13_ros2_baseline/`](runs/r001_2026-12-13_ros2_baseline/manifest.md). *(Full `.mkv` recordings are attached to GitHub Releases rather than committed to Git.)*

| Topology | Mapping Output | Navigation Verified | Key Challenge Tested |
| --- | --- | --- | --- |
| Square | [`square_mapping.txt`](runs/r001_2026-12-13_ros2_baseline/maps/square_mapping.txt) | Yes | Baseline closed perimeter & return |
| Plus (`+`) | [`plus_mapping.txt`](runs/r001_2026-12-13_ros2_baseline/maps/plus_mapping.txt) | Yes | Four-way corridor branching & re-entry |
| Plus + Obstacle | [`plus_obstacle.txt`](runs/r001_2026-12-13_ros2_baseline/maps/plus_obstacle.txt) | Yes | Interior obstacle mapping & dynamic detour |
| `H`-Shape | [`h_mapping.txt`](runs/r001_2026-12-13_ros2_baseline/maps/h_mapping.txt) | Yes | Symmetric parallel wings |
| `S`-Shape | [`s_mapping.txt`](runs/r001_2026-12-13_ros2_baseline/maps/s_mapping.txt) | Yes | Sequential 180° corridor bends |
| `T`-Shape | [`t_mapping.txt`](runs/r001_2026-12-13_ros2_baseline/maps/t_mapping.txt) | Yes | Asymmetric junction exploration |
| `U`-Shape | [`u_mapping.txt`](runs/r001_2026-12-13_ros2_baseline/maps/u_mapping.txt) | Yes | Non-convex dead-end & frontier recovery |

<details>
<summary>Sample ASCII Map Output (<code>plus_mapping.txt</code>)</summary>

```text
???????????????????????????????######???????????????????????????
???????????????????????????????#....#???????????????????????????
???????????????????????????????#....#???????????????????????????
??????????????????????????????##....####????????????????????????
???????????????????????????#####....#####???????????????????????
???????????????????????????#............#???????????????????????
???????????????????????????#............#???????????????????????
???????????????????????????#............#???????????????????????
???????????????????????????#............#???????????????????????
???????????????????????????####.....#####???????????????????????
??????????????????????????????##....#####???????????????????????
??????????????????????????????##....#####???????????????????????
??????????????????????????????##....#####???????????????????????
???????????????????????????????##########???????????????????????
```

</details>

> **Tip for showcasing videos:** Convert `.mkv` clips to lightweight speed-up `.gif` or `<10 MB` `.mp4` with `ffmpeg` (`ffmpeg -i input.mkv -vf "setpts=0.2*PTS,scale=800:-2" -c:v libx264 -crf 28 -an out.mp4`) and embed them here via GitHub release assets or drag-and-drop issue attachments.

---

## Quick Start

### 1. Use `core/` as a Library in Your Own Project
- **PlatformIO** (via root [`library.json`](library.json)):
  ```ini
  lib_deps = https://github.com/PatelVatsalB21/Ultrasonic-SLAM.git
  build_unflags = -std=gnu++11
  build_flags = -std=gnu++17
  ```
- **CMake** (via [`core/CMakeLists.txt`](core/CMakeLists.txt)):
  ```cmake
  add_subdirectory(path/to/Ultrasonic-SLAM/core core_build)
  target_link_libraries(your_firmware PRIVATE ultra_slam::core)
  ```
- See [`examples/minimal_hal_example/`](examples/minimal_hal_example) for a complete, runnable starter template.

### 2. Run the Desktop Example & Host Test Harness (No Hardware/ROS Needed)
```bash
cmake -S examples/minimal_hal_example -B examples/minimal_hal_example/build
cmake --build examples/minimal_hal_example/build
./examples/minimal_hal_example/build/minimal_hal_example
```

```bash
cmake -S environments/host_sim -B environments/host_sim/build
cmake --build environments/host_sim/build
./environments/host_sim/build/ultra_host_sim
```

### 3. Run ROS 2 + Gazebo Simulation (Ubuntu 22.04 + ROS 2 Humble)
```bash
cd environments/ros2_gazebo
colcon build --symlink-install
source install/setup.bash
ros2 launch ultra_map_sim sim.launch.py world:=square autostart:=true
```
See [`environments/ros2_gazebo/README.md`](environments/ros2_gazebo/README.md) for navigation, RViz, and calibration launches.

### 4. Build a Reference Real-Car Firmware (ESP32 4WD Example)
```bash
cd vehicles/esp32_4wd_v1
pio run -e esp32dev -t upload        # or -e esp32dev_spi for SPI IMU
pio run -e esp32dev -t uploadfs      # upload LittleFS Web Console
```

---

## Repository Structure

| Path | Purpose |
| --- | --- |
| [`core/`](core/) | Portable C++17 SLAM core (`include/` public C API + `src/` implementation + `CMakeLists.txt`). |
| [`examples/`](examples/) | Minimal runnable starter templates using `ultra_slam::core`. |
| [`environments/`](environments/) | Simulation & test environments (`ros2_gazebo/` and standalone `host_sim/`). |
| [`vehicles/`](vehicles/) | Reference hardware implementations (e.g. `esp32_4wd_v1/`). |
| [`runs/`](runs/) | Numbered, dated validation checkpoints (`params.yaml` + ASCII maps). |
| [`docs/`](docs/) | Architecture, Mapping/Nav FSM guides, HAL porting manual, API reference, and calibration. |
| [`legacy/`](legacy/) | Archived 2022 single-sensor Arduino sketches and legacy monolithic ROS 2 nodes. |

---

## Documentation Index

| Guide | Topic |
| --- | --- |
| [Getting Started](docs/getting-started.md) | Building & running the host harness, ROS 2 Gazebo sim, and ESP32 reference firmware |
| [Architecture](docs/architecture.md) | HAL decoupling, lattice-anchored odometry, drift compensation, and deferred memory model |
| [Mapping (`UltraMapperCore`)](docs/mapping.md) | Mapper FSM, serpentine sweep, corner/gap handling, frontier exploration, and Hybrid streaming |
| [Navigation (`UltraNavCore`)](docs/navigation.md) | 8-dir turn-aware Dijkstra, coverage scan, live obstacle replanning, and Hybrid windowing |
| [Porting to Your Robot (HAL)](docs/porting-hal.md) | Implementing `ultra_hal_t`, sensor layout, sentinels, C++17, and MCU RAM budget |
| [API Reference & App Note](docs/api-reference.md) | Step-by-step integration guide, `ultra_api.h`, `ultra_hal.h`, `ultra_status.h`, `ultra_types.h` |
| [Configuration Reference](docs/config-reference.md) | Every `ultra_config_t` field, default, unit, and effect on Mapper/Nav FSM |
| [Calibration Guide](docs/calibration.md) | Tuning wheel odometry, gyro bias/sign, motor curves, wall-snap, and corner-align |
| [Reference Hardware (ESP32 4WD)](docs/hardware-esp32.md) | Example real-car BOM, GPIO wiring, I2C/SPI IMU, PCA9685 PWM, and single-encoder setup |
| [Original Concept (2022)](docs/legacy-concept.md) | Historical single-sensor time-based concept and diagrams |

---

## License

Licensed under the [Apache License 2.0](LICENSE).
