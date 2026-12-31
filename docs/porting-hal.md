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

## 2. HAL Contract (`ultra_hal_t`) & Minimal Integration

To keep the 20 Hz (`50 ms`) loop deterministic, `read_distance_m()` must return cached readings non-blockingly, `read_yaw_rad()` must be CCW-positive in `(-π, π]`, and `read_odom_m()` must return **signed** forward distance (increasing forward, decreasing in reverse, `0` delta during in-place turns).

- **Full Callback Signatures, Types & Step-by-Step Lifecycle (`ultra_begin`, `ultra_update`, Hybrid callbacks):** see **[`docs/api-reference.md`](api-reference.md#3-ultra_halh--hardware-abstraction-callbacks-ultra_hal_t)**.
- **Complete Runnable Starter Template:** see **[`examples/minimal_hal_example/`](../examples/minimal_hal_example)**.

### Compiler Requirement
While [`ultra_api.h`](../core/include/ultra_api.h) exposes an `extern "C"` ABI, [`core/src/ultra_api.cpp`](../core/src/ultra_api.cpp) and the internal core headers compile as **C++17** (`-std=c++17` / `-std=gnu++17`).

---

## 3. Minimum MCU & Memory Budget

- **Target MCUs:** 32-bit microcontrollers with `float` support (hardware FPU recommended) and C++17 toolchain support (e.g., **ESP32**, **ESP32-S3**, **RP2040**, **STM32F4+**, **Teensy 4.x**).
- **Static & Code Footprint (`core/`):** `~54 KB` compiled `.text`/`.rodata` + `~5 KB` static `.data`/`.bss` (plus standard `libc`).
- **RAM Sizing (`ULTRA_MODE_MAP_OFFLINE`):**
  - 2-bit packed grid uses `ceil((map_size * map_size) / 4)` bytes (`400 B` for `40 × 40`; `1,024 B` for `64 × 64`).
  - Frontier exploration (`explore_unknown_enabled = true`) allocates `62 × map_size²` bytes of scratch (`99,200 B` / `~97 KB` at `map_size = 40`; `0 B` when `explore_unknown_enabled = false`).
  - If RAM is tight, lower `cfg.map_size`, disable `explore_unknown_enabled`, or use **`ULTRA_MODE_MAP_HYBRID`** (`ultra_hybrid_begin()`), which holds only a `band_cols × 3` rolling row band (`ceil(band_cols × 3 / 4) + 2 × max(band_cols, 3)` bytes, e.g. `88 B` at `band_cols = 32`, `+ 8 KB` when explore waypoints are enabled).
- **RAM Sizing (Navigation):**
  - Allocates `ceil(nav_ms² / 4)` grid + `113 × nav_ms²` Dijkstra scratch where `nav_ms = max(cols, rows)` (`49 B + 22,148 B ≈ 22 KB` for a `14 × 12` room).

See [`examples/minimal_hal_example/`](../examples/minimal_hal_example) for a complete, runnable starter template.

---

## Related Documentation

- [Application Note & API Reference](api-reference.md) — Full `ultra_api.h`, `ultra_hal_t`, `ultra_status_t`, and `ultra_types.h` guide
- [Configuration Reference](config-reference.md) — Tuning `ultra_config_t` for your chassis
- [Calibration Guide](calibration.md) — Step-by-step physical calibration
- [ESP32 Hardware Guide (`esp32_4wd_v1`)](../vehicles/esp32_4wd_v1/README.md) — Reference hardware implementation
- [Back to Main README](../README.md)
