# Porting to Your Robot (HAL Guide)

To run [`core/`](../core/) on your own robot chassis or simulator, you implement the Hardware Abstraction Layer struct [`ultra_hal_t`](../core/include/ultra_hal.h) and call `ultra_update()` at **20 Hz** (`ULTRA_TIMER_MS = 50 ms`).

---

## 1. Mandatory Ultrasonic Sensor Layout

All **5 logical sensors** are required ([`ultra_sensor_id_t`](../core/include/ultra_types.h)):

| Enum ID | Index | Mounting Angle | Role |
| --- | --- | --- | --- |
| `US_FRONT` | `0` | `0°` (straight ahead) | Front wall / obstacle detection |
| `US_FRONT_LEFT` | `1` | `+45°` (front-left) | Diagonal corner detection |
| `US_FRONT_RIGHT` | `2` | `-45°` (front-right) | Diagonal corner detection |
| `US_LEFT` | `3` | `+90°` (left) | Left wall tracking & opening detection |
| `US_RIGHT` | `4` | `-90°` (right) | Right wall tracking & opening detection |

### Range Sentinel Contract (`read_distance_m`)
`read_distance_m(ultra_sensor_id_t sensor)` must return metres as a `float`, **never block**, and honour these sentinels:

- **Open space / no echo / beyond max range:** return `ULTRA_RANGE_OPEN_M` (`1.0f` or out-of-range sentinel expected by `ultra_types.h`—see [`ultra_types.h`](../core/include/ultra_types.h#L32-L40)).
- **Wall clip / below minimum valid range (`< ULTRA_RANGE_MIN_VALID_M` = `0.02 m`):** return `ULTRA_RANGE_WALL_M` (`0.01f`).
- **Valid measurement:** return the distance in **metres**.

> **Important (Non-Blocking Budget):** Do **not** call blocking `pulseIn()` inside `read_distance_m()`. Five sensors × 25 ms timeout would stall the 50 ms loop. Trigger sensors asynchronously via interrupts or round-robin (one sensor per tick) and return the cached reading.

---

## 2. Required Callbacks in `ultra_hal_t`

| Callback | Units & Sign Convention | Notes |
| --- | --- | --- |
| `read_distance_m(user, sensor)` | Metres (`float`) | Non-blocking cached range for `0..4`. |
| `read_yaw_rad(user)` | Radians in `(-π, π]`, **CCW positive** | REP-103 convention. Typically gyro-Z (or tilt-compensated gyro) fused with boot bias calibration. |
| `read_odom_m(user)` | **Signed** metres since power-on | Increases moving forward, **decreases** in reverse. During in-place turns, forward distance should remain constant (`0` delta). |
| `set_velocity(user, lin, ang)` | `lin` in `m/s`, `ang` in `rad/s` (CCW+) | Called once per tick. Map to your motor driver PWM/PID. |

---

## 3. Optional Callbacks

- `log_line(user, line)`: Non-blocking, non-allocating log sink (serial, ring buffer, or WebSocket).
- `map_chunk(user, ...)` + `hybrid_can_send(user)` + `region_fetch(user, ...)`: Required only if using `ULTRA_MODE_MAP_HYBRID`.
- `user`: Optional `void *` context pointer passed as the first argument to every callback above.

---

## 4. Minimal Integration Loop

```c
#include "ultra_api.h"

void setup() {
  ultra_config_t cfg;
  ultra_config_default(&cfg);

  // Override chassis-specific geometry & calibration:
  cfg.car_width_m = 0.26f;
  cfg.car_length_m = 0.30f;
  cfg.wheel_base_m = 0.24f;
  cfg.oneblock_dist_m = 0.30f;
  cfg.speed_mps = 0.25f;

  ultra_hal_t hal = {0};
  hal.read_distance_m = my_us_read_m;
  hal.read_yaw_rad    = my_yaw_rad;
  hal.read_odom_m     = my_odom_m;
  hal.set_velocity    = my_drive_cmd;
  hal.log_line        = my_log_sink; // optional

  if (!ultra_begin(&cfg, &hal)) {
    // Handle invalid args
  }
}

void loop() {
  static uint32_t last_ms = 0;
  uint32_t now = millis();
  if (now - last_ms >= ULTRA_TIMER_MS) { // 50 ms = 20 Hz
    last_ms += ULTRA_TIMER_MS;
    ultra_update();
  }
}
```

### Compiler Requirement
While [`ultra_api.h`](../core/include/ultra_api.h) is pure C-compatible (`extern "C"`), [`core/src/ultra_api.cpp`](../core/src/ultra_api.cpp) and the internal core headers compile as **C++17** (`-std=c++17` / `-std=gnu++17`).

---

## 5. Minimum MCU & Memory Budget

- **Target MCUs:** 32-bit microcontrollers with hardware `float` and C++17 toolchain support (e.g., **ESP32**, **ESP32-S3**, **RP2040**, **STM32F4+**, **Teensy 4.x**).
- **8-bit AVR MCUs (Arduino Uno / Nano — 2 KB SRAM):** **Not supported**—the occupancy grid and exploration/Dijkstra scratch buffers exceed 2 KB SRAM.
- **RAM Sizing (`ULTRA_MODE_MAP_OFFLINE`):**
  - 2-bit packed grid uses `ceil((map_size * map_size) / 4)` bytes (e.g., `40 × 40` = `400 B`).
  - Frontier exploration (`explore_unknown_enabled = true`) allocates the main scratch buffer (~`105 KB` at `map_size = 40`, which fits on a 320 KB ESP32 alongside Wi-Fi with headroom).
  - If RAM is tight, either lower `cfg.map_size` or use **`ULTRA_MODE_MAP_HYBRID`** (`ultra_hybrid_begin()`), which holds only a `band_cols × 3` rolling row band on-device and streams chunks over `hal->map_chunk`.

See [`examples/minimal_hal_example/`](../examples/minimal_hal_example) for a complete, runnable starter template.

---

## Related Documentation

- [Application Note & API Reference](api-reference.md) — Full `ultra_api.h`, `ultra_hal_t`, `ultra_status_t`, and `ultra_types.h` guide
- [Configuration Reference](config-reference.md) — Tuning `ultra_config_t` for your chassis
- [Calibration Guide](calibration.md) — Step-by-step physical calibration
- [ESP32 Hardware Guide](hardware-esp32.md) — Reference hardware implementation
- [Back to Main README](../README.md)
