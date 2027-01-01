# Contributing to Ultrasonic-SLAM

Thank you for helping test, break, port, and improve **Ultrasonic-SLAM**. Real-robot bug reports, weird room layouts that trip up the FSM, and new microcontroller/sensor ports are especially welcome.

---

## High-Impact Ways to Contribute

- **Test & Break the Planner (Zero Hardware Needed):** Run weird or non-convex rooms in the [Live WebAssembly Simulator](https://patelvatsalb21.github.io/Ultrasonic-SLAM/) (you can upload custom `.txt` maps) and open a bug report with the map and target coordinates.
- **Contribute Reference Hardware Examples (`vehicles/`):** While `core/` and `ultra_hal_t` are already MCU- and sensor-agnostic, sharing complete working firmware setups under `vehicles/`—e.g. **RP2040 (Pico)**, **STM32**, **ESP32-S3**, **2WD + caster chassis**, **dual encoders**, or **Time-of-Flight (`VL53L0X` / `VL53L1X`)** arrays—helps others adopt faster. See [`docs/porting-hal.md`](docs/porting-hal.md) and [`examples/minimal_hal_example/`](examples/minimal_hal_example).
- **Share Real-World Validation Runs:** Document tests on your own robot or room under [`runs/`](runs/README.md) with config, ASCII `.txt` maps, and logs.
- **Core Improvements:** Mapping/navigation FSM edge cases, memory reductions, and decoupling the fixed `20 Hz` tick-rate assumption (`v0.3.0` roadmap).

---

## Architecture & Code Rules (`core/`)

Before modifying anything under [`core/`](core/):

1. **Pure C ABI, Zero Dependencies:** Implementation uses C++17 (`std=c++17`), exposed strictly through C headers in [`core/include/`](core/include/) (`ultra_api.h`, `ultra_hal.h`, `ultra_config.h`, `ultra_status.h`, `ultra_types.h`). Do not introduce OS, Arduino, or ROS dependencies into `core/`.
2. **No Runtime Heap Churn:** Scratch buffers and packed `2-bit/cell` grids are allocated once at mode start and freed on stop. Never allocate dynamically inside `ultra_update()` or per-tick helpers.
3. **Hardware-Agnostic `ultra_hal_t`:** Keep sensor wiring, motor trims, single-encoder handling (`ENC_SINGLE_SIDE`), and IMU drivers inside [`vehicles/`](vehicles/) or [`environments/`](environments/) adapters—not inside `core/`.
4. **Leave [`legacy/`](legacy/) Untouched:** Archived 2022 sketches/nodes are kept for historical reference only.

---

## Local Verification Before Opening a PR

Run the same checks that [`.github/workflows/ci.yml`](.github/workflows/ci.yml) runs:

### 1. Minimal Example & ROS Helper Unit Tests (CMake / C++17)
```bash
cmake -S examples/minimal_hal_example -B examples/minimal_hal_example/build
cmake --build examples/minimal_hal_example/build --parallel
./examples/minimal_hal_example/build/minimal_hal_example

g++ -std=c++17 -Wall -Wextra -I core/include -I environments/ros2_gazebo/src/ultra_map_sim/include \
  environments/ros2_gazebo/src/ultra_map_sim/tests/test_ros_helpers.cpp \
  examples/minimal_hal_example/build/core_build/libultra_slam_core.a \
  -o environments/ros2_gazebo/test_ros_helpers
./environments/ros2_gazebo/test_ros_helpers
```

### 2. Host Simulator (CMake)
```bash
cmake -S environments/host_sim -B environments/host_sim/build
cmake --build environments/host_sim/build --parallel
./environments/host_sim/build/ultra_host_sim
```

### 3. ESP32 Reference Firmware & Native Harness (PlatformIO)
```bash
cd vehicles/esp32_4wd_v1
pio run -e esp32dev
pio run -e esp32dev_spi
pio run -e native -t exec
```

### 4. WebAssembly Pages Build (if editing `pages/`)
Test your changes locally using the WASM build steps in [`.github/workflows/pages.yml`](.github/workflows/pages.yml) and verify in a browser.

---

## Conventions for New Runs & Hardware Targets

- **Validation Runs (`runs/rXXX_YYYY-MM-DD_<name>/`):** Include `manifest.md`, configuration (`params.yaml` or `ultra_config.json`), and `maps/*.txt`. Keep large `.mp4`/`.mkv`/`.webm`/`.log`/`.zip` files local (`media/` is gitignored for large recordings) or attach them to a release/issue.
- **New Hardware Targets (`vehicles/<board_or_chassis>/`):** Include pinout/BOM, build config, and `README.md` noting any sensor/encoder assumptions.

---

## License

By contributing, you agree that your contributions are licensed under the [Apache License 2.0](LICENSE).
