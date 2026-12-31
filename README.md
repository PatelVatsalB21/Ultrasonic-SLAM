# Ultrasonic-SLAM

**Deterministic indoor mapping and autonomous navigation for resource-constrained microcontrollers and edge robots — built around 5 fixed range sensors, an IMU, and wheel odometry inside a portable C/C++ core.**

[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![Core](https://img.shields.io/badge/Core-C%2B%2B17%20%2F%20C%20ABI-informational)](core/include/ultra_api.h)
[![Version](https://img.shields.io/badge/Version-0.2.0-orange)](core/include/ultra_api.h)
[![Targets](https://img.shields.io/badge/Targets-Embedded%20MCU%20%7C%20ROS%202%20Humble%20%7C%20Desktop%20Sim-brightgreen)](#quick-start)
[![Live Demo](https://img.shields.io/badge/Live%20Simulator-Try%20in%20Browser%20(30s)-0284c7)](https://patelvatsalb21.github.io/Ultrasonic-SLAM/)

> [!TIP]
> **Try Ultrasonic-SLAM in 30 Seconds (Zero Install):** Launch the **[Interactive WebAssembly Browser Simulator](https://patelvatsalb21.github.io/Ultrasonic-SLAM/)** running the exact `core/` C++17 engine—map ROS 2 rooms live, click cells for point-to-point navigation, drop surprise obstacles to watch real-time Dijkstra replanning, or upload your own `.txt` map.

### Real-Hardware Validation (`ESP32-4WD`, Bare-Metal MCU)

| Autonomous Mapping (`ESP32-4WD`) | Point-to-Point Navigation (`ESP32-4WD`) |
| --- | --- |
| <img src="docs/media/esp32_mapping_demo.gif" alt="Real ESP32-4WD Autonomous Bedroom Mapping" width="440"/> | <img src="docs/media/esp32_nav_demo.gif" alt="Real ESP32-4WD Point-to-Point Navigation" width="440"/> |

Autonomous bedroom mapping and point-to-point navigation around bed & box obstacles on a standalone 38-pin ESP32 (`5× HC-SR04`, BMI323 IMU, single wheel encoder).
**Full bedroom layout, hardware BOM/wiring, telemetry logs & annotated MP4 cuts → [Real ESP32-4WD Hardware Validation (`r002_2026-12-27_esp32_real`)](runs/r002_2026-12-27_esp32_real/manifest.md)** · **[Vehicle Hardware Guide (`esp32_4wd_v1`)](vehicles/esp32_4wd_v1/README.md)**

### Multi-Topology Simulation Preview (`ROS 2 Humble + Gazebo`)

https://github.com/user-attachments/assets/17bd1d5e-b5d5-45e2-bd2e-a8b63bc66919

Side-by-side ROS 2 + Gazebo validation across non-convex corridors and obstacle rooms (`merged_mapping_preview.mp4`), running the identical C++17 `core/` via `ultra_ros_bridge_node`.
**All 7 validated room worlds, Gazebo robot URDF, `params.yaml`, ASCII maps & full videos → [ROS 2 + Gazebo Baseline Validation (`r001_2026-12-13_ros2_baseline`)](runs/r001_2026-12-13_ros2_baseline/manifest.md)** · **[`v0.1.0` Release Assets](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases/tag/v0.1.0)**



---

## Why Ultrasonic-SLAM?

Every differential-drive or skid-steer indoor robot already carries wheel odometry and an IMU for motion control, yet classical mapping and navigation pipelines typically assume a Linux-class companion SBC and high-rate scanning optics to process dense point clouds. When operating on **edge compute and resource-limited hardware**, those stacks exceed memory, power, and BOM envelopes.

**Ultrasonic-SLAM** is built to extract the highest practical mapping and navigation capability from minimal sensing and microcontroller-class compute—serving as a **compute-efficient, lightweight alternative to LiDAR-based SLAM** where hardware, power, or compute resources are constrained, **without requiring any changes to your robot's drivetrain:**

- **Zero Drivetrain Changes — Drop-In HAL:** Plugs directly onto any differential-drive or skid-steer base through [`ultra_hal_t`](core/include/ultra_hal.h) using five fixed range readings (`0°`, `±45°`, `±90°`), IMU yaw, wheel odometry, and standard `(linear, angular)` velocity commands. Works with HC-SR04 ultrasonics or any compatible point-range sensor (e.g., single-point ToF).
- **MCU-Native Memory Footprint & Zero Runtime Heap:** Written in dependency-free C++17 behind an `extern "C"` ABI ([`ultra_api.h`](core/include/ultra_api.h)). All occupancy grids (`2 bits/cell` = `4 cells/byte`, e.g., `1024 B` for `64×64`) and Dijkstra planner buffers are allocated once on mode start and freed on stop—no dynamic allocation churn during execution.
- **Deterministic 20 Hz Loop (`50 ms`):** A single non-blocking `ultra_update()` tick drives mapping, multi-layer drift compensation, obstacle detection, and trajectory replanning on bare-metal MCUs as well as ROS 2.
- **Engineered for Minimal-Sensor Tradeoffs:** Rather than chasing centimetre-level point clouds that sparse wide-beam sensors cannot sustain, Ultrasonic-SLAM locks space to a **robot-footprint cell lattice** (`oneblock_dist_m`, default `0.30 m`) with multi-layer drift compensation—trading raw point-cloud density for reliable **1-block (`0.30 m`) accuracy** on lightweight hardware.
- **Standalone & Hybrid Scalability:** Run completely offline in microcontroller SRAM, or stream rolling map chunks and local sliding navigation windows over Wi-Fi/WebSockets to explore spaces larger than device memory.

### Design Tradeoffs & Operating Envelope

| Dimension | Classical Dense SLAM (LiDAR / Depth + SBC) | Ultrasonic-SLAM (`core/` on MCU / Edge) |
| --- | --- | --- |
| **Compute Target** | Linux SBC + dense scan matching | Bare-metal 32-bit MCU (`~5 KB` static + mode buffers) or ROS 2 |
| **Spatial Resolution** | Centimetre-level point clouds | **1-block (`~0.30 m`)** footprint-anchored lattice |
| **Sensing Input** | 360° laser scanner / depth camera | 5 fixed range channels (`0°`, `±45°`, `±90°`) + IMU + odom |
| **Best-Fit Environments** | Unstructured arbitrary geometries | Structured indoor rooms, corridors, and obstacle layouts |

### Minimum Hardware & Runtime Requirements

The following baseline is required to compile and run `core/`:

| Requirement | Minimum Specification | Notes |
| --- | --- | --- |
| **Processor / Architecture** | **32-bit MCU** with `float` support *(hardware FPU recommended)* | Tested on **ESP32** (`240 MHz` dual-core); compatible with **ESP32-S3, RP2040, STM32F4+, Teensy 4.x**, and Linux/Desktop. |
| **Toolchain & C Runtime** | **C++17** (`-std=gnu++17` / `cxx_std_17`), `CMake >= 3.16` (or PlatformIO) | [`ultra_api.h`](core/include/ultra_api.h) exposes an `extern "C"` ABI; [`core/src/ultra_api.cpp`](core/src/ultra_api.cpp) compiles as C++17 and uses standard `libc` (`<cmath>`, `snprintf`, and one-shot `malloc`/`free` on mode start/stop with zero runtime heap churn). |
| **RAM (Mapping)** | **~5 KB** static + mode buffer (`~1–100 KB` typical) | **Offline:** `ceil(map_size² / 4)` grid (`400 B` at `40×40`, `1,024 B` at `64×64`) + `62 × map_size²` explore scratch (`~97 KB` at `40×40` when `explore_unknown_enabled = true`; `0 B` when disabled). **Hybrid (`ULTRA_MODE_MAP_HYBRID`):** `ceil(band_cols × 3 / 4) + 2 × max(band_cols, 3)` (`88 B` at `band_cols = 32`, `+ 8 KB` if explore waypoints enabled). |
| **RAM (Navigation)** | **~5 KB** static + `~22 KB` *(typical `14×12` room)* | Allocates `ceil(nav_ms² / 4) + 113 × nav_ms²` bytes sized to the loaded room (`nav_ms = max(cols, rows)`: e.g. `49 B + 22,148 B` for `14×12`). |
| **Code / Flash (`core/`)** | **~54 KB** compiled core + standard `libc` | `ultra_api.cpp` + `core/src/detail/` only. *(The optional ESP32 reference firmware with Wi-Fi SoftAP + Web Console + LittleFS + OTA is `~1.0 MB`.)* |
| **Control Loop Cadence** | **20 Hz (`50 ms`)** deterministic non-blocking tick | `ultra_update()` requires regular non-starved ticks and async/cached range reads. |
| **Sensors (`ultra_hal_t`)** | **5× range channels** (`0°`, `±45°`, `±90°`) + **1-axis IMU yaw** + **signed wheel odom** | All 5 range channels are required (front + `±45°` corners + `±90°` sides). Wheel odometry must be **signed** (increases forward, decreases in reverse, `0` delta on pure spin); single-encoder drivetrains are supported through the HAL. |
| **Drivetrain & Lattice** | Differential-drive or skid-steer `(linear_mps, angular_radps)` | Robot footprint should match `oneblock_dist_m` (default `0.30 m`). |

---

## Concept & Hardware-Agnostic Architecture

Instead of storing thousands of floating-point hits, Ultrasonic-SLAM discretizes indoor space into a **pose-anchored cell lattice** sized to the robot's footprint (`oneblock_dist_m`, e.g., `0.30 m`):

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
        US["5x Range Sensors<br/>0°, +45°, -45°, +90°, -90°"]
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
- **Point-to-Point & Full-Coverage Modes:** Drive to any valid `(x, y)` coordinate (`ultra_nav_set_target()`) or autonomously visit every reachable free cell (`ultra_nav_start_scan()`) for full-area sweep missions.
- **Live Obstacle Replanning:** When range readings detect a new unmapped object blocking the active path, the navigator marks the cell and immediately replans around it.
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

Each validation manifest collects room geometry, vehicle/sensor setup, configuration, ASCII maps, logs, and video recordings ([overview → `runs/`](runs/README.md)):

| Run | Platform | Scope & Verified Scenarios | Manifest |
| --- | --- | --- | --- |
| **`r002_2026-12-27_esp32_real`** | Real ESP32-4WD (`esp32_4wd_v1`) | Furnished bedroom (`26.34 m` mapped, `75` free cells; `5.42 m` point-to-point navigation around bed & boxes) | [`r002` Manifest](runs/r002_2026-12-27_esp32_real/manifest.md) |
| **`r001_2026-12-13_ros2_baseline`** | ROS 2 Humble + Gazebo (`ultra_robot`) | 7 indoor topologies (`square`, `plus`, `plus_obstacle`, `h_shape`, `s_shape`, `t_shape`, `u_shape`), Offline & Hybrid nav, full-coverage scans, and release videos | [`r001` Manifest](runs/r001_2026-12-13_ros2_baseline/manifest.md) |

---

## Quick Start

> Full build, launch, and flashing walkthroughs: **[`docs/getting-started.md`](docs/getting-started.md)**

### 0. Try in Your Browser (~30 Seconds, Zero Install)
Open the **[Live GitHub Pages Simulator](https://patelvatsalb21.github.io/Ultrasonic-SLAM/)** to test mapping, point-to-point navigation, full-coverage sweeps, dynamic obstacles, and custom `.txt` map uploads directly in WebAssembly.

### 1. Use `core/` as a Library
- **PlatformIO** (via [`library.json`](library.json)):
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
- Starter template: [`examples/minimal_hal_example/`](examples/minimal_hal_example)

### 2. Run Simulators & Reference Firmware
- **Desktop Host Sim & Example:** `cmake -S environments/host_sim -B environments/host_sim/build && cmake --build environments/host_sim/build && ./environments/host_sim/build/ultra_host_sim` *(see [`docs/getting-started.md`](docs/getting-started.md#1-desktop-host-simulator-environmentshost_sim))*
- **ROS 2 + Gazebo (Ubuntu 22.04 Humble):** `cd environments/ros2_gazebo && colcon build --symlink-install && source install/setup.bash && ros2 launch ultra_map_sim sim.launch.py world:=square autostart:=true` *(see [`environments/ros2_gazebo/README.md`](environments/ros2_gazebo/README.md))*
- **ESP32-4WD Firmware (PlatformIO):** `cd vehicles/esp32_4wd_v1 && pio run -e esp32dev -t upload && pio run -e esp32dev -t uploadfs` *(use `-e esp32dev_spi` for BMI323; see [`vehicles/esp32_4wd_v1/README.md`](vehicles/esp32_4wd_v1/README.md))*

---

## Repository Structure

| Path | Purpose |
| --- | --- |
| [`core/`](core/) | Portable C++17 SLAM core (`include/` public C API + `src/` implementation + `CMakeLists.txt`). |
| [`examples/`](examples/) | Minimal runnable starter templates using `ultra_slam::core`. |
| [`environments/`](environments/) | Simulation & test environments (`ros2_gazebo/` and standalone `host_sim/`). |
| [`vehicles/`](vehicles/) | Reference hardware implementations (e.g. `esp32_4wd_v1/`). |
| [`runs/`](runs/) | Numbered, dated validation checkpoints (`params.yaml` / `ultra_config.json` + ASCII maps). |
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
| [Reference Hardware (ESP32 4WD)](vehicles/esp32_4wd_v1/README.md) | Reference car BOM, schematic, GPIO wiring, I2C/SPI IMU, PCA9685 + DRV8871, and single-encoder setup |
| [Original Concept (2022)](docs/legacy-concept.md) | Historical single-sensor time-based concept and diagrams |

---

## License

Licensed under the [Apache License 2.0](LICENSE).
