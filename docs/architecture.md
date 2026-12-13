# Architecture

**Ultrasonic-SLAM** separates pure SLAM algorithms ([`core/`](../core/)) from vehicle hardware drivers and simulation middleware.

---

## 1. Core vs. Vehicle Adapters

[`core/`](../core/) has **no dependency on Arduino, FreeRTOS, Wi-Fi, STL runtime containers (in the hot path), or ROS 2**. Every vehicle or simulator acts as a thin adapter implementing [`ultra_hal_t`](../core/include/ultra_hal.h):

| Component | Responsibility |
| --- | --- |
| **`core/`** | State machines (`UltraMapperCore`, `UltraNavCore`, `HybridSession`), 2-bit packed occupancy grid, pose/lattice integration, drift compensation, and 8-direction turn-aware Dijkstra. |
| **`vehicles/esp32_4wd_v1/`** | Reads 5× HC-SR04 round-robin, integrates MPU6050/BMI323 gyro yaw, counts left encoder ticks, drives PCA9685 + DRV8871 motors, and serves the Wi-Fi Web UI. |
| **`environments/ros2_gazebo/`** | Subscribes to `/us/*`, `/imu`, `/odom`, drives `core/` at 20 Hz simulation time, and publishes `/cmd_vel`, `/ultra_map`, `/planned_path`, and `/nav_status`. |
| **`environments/host_sim/`** | Ray-cast 2-D kinematic simulator driving `core/` in-memory for fast regression checks. |

---

## 2. Hybrid Lattice-Anchored Odometry

Both mapping and navigation share the same odometry model:

1. **Continuous Pose Integration:** Between cell boundaries, the core integrates signed forward displacement `ds` (from `read_odom_m()`) along the fused IMU heading (`read_yaw_rad()`).
2. **Discrete Lattice Centering:** Controlled by `pose_anchored_blocks` (with optional `lattice_phase_clamp_m`), each committed step snaps the block reference toward the ideal geometric center of the grid cell (`oneblock_dist_m`, default `0.30 m`). This prevents small turn translations, skid, and motor coast from accumulating into grid distortion.

### Drift Compensation Layers
To stay accurate on real hardware with noisy ultrasonic echoes and brushed DC motors, the core supports optional configurable layers in [`ultra_config_t`](../core/include/ultra_config.h):
- **Boot Corner Alignment (`corner_align_*`):** Squares initial orientation/offset against a starting corner.
- **Wall-Snap (`wall_snap_*`):** Complementary filter nudging cross-track (and optionally front) pose error against nearby walls, plus optional linear-regression heading squaring (`wall_snap_hard_mode`).
- **Slip Feed-Forward (`slip_ff_*`):** Learns systematic lateral drift in open space via EWMA.
- **Turn-Skid Compensation (`turn_skid_comp_cw_m`, `turn_skid_comp_ccw_m`):** Accounts for physical pivot offset during 90° turns.

---

## 3. Occupancy Grid & Memory Model

- **Cell Encoding ([`ultra_cell_t`](../core/include/ultra_types.h)):**
  - `CELL_UNKNOWN = 0` (`?`)
  - `CELL_FREE = 1` (`.`)
  - `CELL_WALL = 2` (`#`)
- **2-Bit Packing:** `UltraGrid` packs 4 cells per byte (`width * height / 4` bytes).
- **Deferred Allocation:**
  - `ultra_begin()` allocates **nothing**, allowing Wi-Fi/networking stacks to initialize cleanly with full heap.
  - `ultra_map_alloc(map_size)` allocates only the mapper grid + exploration scratch when mapping starts, and `ultra_map_free()` releases it on stop.
  - `ultra_nav_load_map()` / `ultra_nav_use_current_map()` allocates nav buffers sized to the exact loaded map, and `ultra_nav_free()` releases them on stop.

---

## 4. Offline vs. Hybrid Streaming Mode

- **Offline Mode (`ULTRA_MODE_MAP_OFFLINE`):** Holds the full `map_size × map_size` grid in on-device RAM. Best when the room fits in available SRAM (e.g., `40 × 40` cells on ESP32 alongside Wi-Fi).
- **Hybrid Mode (`ULTRA_MODE_MAP_HYBRID`):** Keeps only a narrow rolling row band (`band_cols × 3`) on the microcontroller and streams evicted rows/columns over `hal->map_chunk()` (paced by `hal->hybrid_can_send()` and optionally re-fetched via `hal->region_fetch()`). Likewise, hybrid navigation keeps only a local `(2*win_r + 1)^2` sliding window on-device while an external host/browser holds the global map and plans waypoints.

---

## Related Documentation

- [Mapping (`UltraMapperCore`)](mapping.md) — Serpentine sweep, frontier recovery & Hybrid streaming
- [Navigation (`UltraNavCore`)](navigation.md) — 8-dir Dijkstra, full coverage & obstacle replanning
- [Porting to Your Robot (HAL)](porting-hal.md) — Implement `ultra_hal_t` for your hardware
- [Application Note & API Reference](api-reference.md) | [Configuration Reference](config-reference.md)
- [Back to Main README](../README.md)
