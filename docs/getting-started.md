# Getting Started

This guide walks through building and running **Ultrasonic-SLAM** in all three supported environments:

1. **Desktop Host Simulator** (fastest way to verify the core algorithm)
2. **ROS 2 + Gazebo Simulation** (full physics & 3D worlds)
3. **ESP32 Reference Hardware** (physical 4WD car)

---

## 1. Desktop Host Simulator (`environments/host_sim`)

The host simulator compiles [`core/`](../core/) directly against a ray-cast test world (`world_sim.h`) with **no ROS, Gazebo, or microcontroller SDK**.

### Using CMake
Requires CMake >= 3.16 and a C++17 compiler (GCC, Clang, or MSVC):

```bash
cd environments/host_sim
cmake -B build
cmake --build build
./build/ultra_host_sim        # On Windows: .\build\ultra_host_sim.exe
```

### Using PlatformIO (`native` env)
```bash
cd vehicles/esp32_4wd_v1
pio run -e native -t exec
```

A successful run executes all self-checks covering the 2-bit packed grid, pose/lattice math, mapper runs, navigation Dijkstra/obstacle avoidance, and hybrid streaming, exiting with code `0`.

---

## 2. ROS 2 + Gazebo Simulation (`environments/ros2_gazebo`)

**Tested platform:** Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic.

### Build
```bash
cd environments/ros2_gazebo
colcon build --symlink-install
source install/setup.bash
```

### Run Unit Tests
```bash
colcon test --packages-select ultra_map_sim
colcon test-result --verbose
```

### Launch Mapping
```bash
ros2 launch ultra_map_sim sim.launch.py world:=square autostart:=true
```
Open the built-in web dashboard at `http://localhost:8081/` to watch live mapping, toggle hybrid streaming, jog/calibrate, or trigger navigation.

Available test worlds in [`environments/ros2_gazebo/src/ultra_map_sim/worlds/`](../environments/ros2_gazebo/src/ultra_map_sim/worlds):
`square`, `plus`, `plus_obstacle`, `h_shape`, `h_shape_3x`, `s_shape`, `s_shape_3x`, `s_shape_curved`, `t_shape`, `u_shape`, `o_shape`, `curved_o_shape`, `c_shape_curved`, `maze`, `triangle`, `v_shape`, `x_shape`, `calibration`.

### Launch Autonomous Navigation
```bash
ros2 launch ultra_map_sim nav.launch.py world:=h_shape_3x map_file:=map_output.txt nav_start_x:=10 nav_start_y:=10
```

See [`environments/ros2_gazebo/README.md`](../environments/ros2_gazebo/README.md) for RViz and calibration launches.

---

## 3. ESP32 Firmware (`vehicles/esp32_4wd_v1`)

**Target board:** 38-pin classic ESP32 (`board = esp32dev`) built with PlatformIO.

### Build & Flash
```bash
cd vehicles/esp32_4wd_v1

# Build with MPU6050 (I2C, default)
pio run -e esp32dev
pio run -e esp32dev -t upload

# Build with BMI323 (SPI)
pio run -e esp32dev_spi
pio run -e esp32dev_spi -t upload

# Upload LittleFS web dashboard (data/index.html, app.js, style.css)
pio run -e esp32dev -t uploadfs
```

> **Note:** Check `upload_port` / `monitor_port` in [`vehicles/esp32_4wd_v1/platformio.ini`](../vehicles/esp32_4wd_v1/platformio.ini) to match your serial port (e.g. `COM3` on Windows or `/dev/ttyUSB0` on Linux).

### Serial-Only Build (Save RAM/Flash)
Wi-Fi SoftAP (`UltraSLAM`) + the AsyncWebServer dashboard are enabled by default (`-D ULTRA_ENABLE_WIFI=1`). To compile serial-only without the web stack, set `-D ULTRA_ENABLE_WIFI=0` in `platformio.ini`.

---

## Next Steps

- [Architecture](architecture.md) — How `core/` decouples from hardware and simulators
- [Application Note & API Reference](api-reference.md) — Integrate `core/` into your own project
- [ESP32 Hardware Guide (`esp32_4wd_v1`)](../vehicles/esp32_4wd_v1/README.md) — Wiring, BOM & pinout for `vehicles/esp32_4wd_v1`
- [Back to Main README](../README.md)
