# ESP32 4WD Reference Vehicle (`vehicles/esp32_4wd_v1`)

Production hardware adapter and firmware for running [`core/`](../../core/) on a **4-wheel-drive 12V skid-steer ESP32 robot**—no ROS or Gazebo required.

<p align="center">
  <img src="car_layout.jpg" alt="ESP32 4WD Reference Car Physical and Electrical Layout" width="880"/>
</p>

---

## 1. Hardware Bill of Materials

| Qty | Component | Role in Vehicle |
| --- | --- | --- |
| **1×** | **38-pin ESP32 DevKit (`esp32dev`)** | Dual-core MCU running `core/` at 20 Hz (Core 1) + Wi-Fi/WebSocket console (Core 0) |
| **2×** | **DRV8871 H-Bridge Motor Drivers** | Dual-channel motor drive (Left pair & Right pair; upgraded from earlier L298N modules) |
| **1×** | **PCA9685 (16-ch I2C PWM Expander)** | Isolates motor PWM generation onto a dedicated secondary I2C bus (`Wire1`, `0x40`, `1000 Hz`) |
| **1×** | **BMI323 IMU** *(or MPU6050)* | 3-axis gyro yaw tracking (`USE_SPI_GYRO=1` for BMI323 SPI; `0` for MPU6050 I2C) |
| **5×** | **HC-SR04 Ultrasonic Sensors** | Fixed 5-sensor ring (`0°`, `+45°`, `-45°`, `+90°`, `-90°`) polled round-robin |
| **2×** | **5V ↔ 3.3V Logic Level Shifters** | Steps down 5V `HC-SR04` `ECHO` signals safely to 3.3V ESP32 GPIOs |
| **2×** | **LM393 IR Speed Encoders** | Wheel rotation sensing (Left on `GPIO25` active; Right on `GPIO32` disconnected via `ENC_SINGLE_SIDE=1`) |
| **1×** | **MP1584 DC-DC Buck Converter** | Regulates 3S Li-Ion battery down to clean 5V for ESP32, ultrasonic sensors, and logic |
| **4×** | **12V Metal-Gear DC Motors** | 4WD skid-steer drivetrain powered directly from the 12V battery rail via DRV8871 |
| **1×** | **3S 18650 Li-Ion Battery Pack + SPST Switch** | Main unregulated ~11.1–12.6V power source |

> **Single-Encoder Configuration (`ENC_SINGLE_SIDE = 1`):** On the current car, only the **left encoder (`GPIO25`)** is wired; the right encoder (`GPIO32`) is physically disconnected. Leaving `ENC_SINGLE_SIDE=1` prevents floating-pin EMI on `GPIO32` from inflating odometry, and `hal_read_odom_m()` ignores encoder pulses during in-place turns (`g_drive_sign == 0`).

---

## 2. Platform & Build Details (PlatformIO)

Built with **PlatformIO** (`framework = arduino`, `board = esp32dev`). Configuration lives in [`platformio.ini`](platformio.ini) and pulls [`core/`](../../core/) via [`scripts/add_core_src.py`](scripts/add_core_src.py).

### Available Environments

| Env | Target | Command |
| --- | --- | --- |
| `esp32dev_spi` | ESP32 + **BMI323 (Hardware SPI)** | `pio run -e esp32dev_spi -t upload` |
| `esp32dev` | ESP32 + **MPU6050 (Software I2C, default)** | `pio run -e esp32dev -t upload` |
| `native` | Desktop host test harness (`environments/host_sim`) | `pio run -e native -t exec` |

Upload the LittleFS Web Console (`data/index.html`, `app.js`, `style.css`):

```bash
pio run -e esp32dev -t uploadfs
```

### Key Platform Flags & Dependencies
- **C++17 Required:** `build_unflags = -std=gnu++11` + `-std=gnu++17` (Arduino-ESP32 defaults to C++11, while `core/` requires C++17).
- **Dual-Core Isolation:** `-D CONFIG_ASYNC_TCP_RUNNING_CORE=0` pins AsyncTCP / WebSocket traffic to Core 0 so Wi-Fi never stalls the 20 Hz SLAM loop on Core 1.
- **Libraries (`lib_deps`):**
  - `bblanchon/ArduinoJson @ ^7` (config & WebSocket telemetry)
  - `mathieucarbou/ESPAsyncWebServer @ ^3` (HTTP + WebSocket + LittleFS + OTA)
  - `adafruit/Adafruit PWM Servo Driver Library @ ^3` (PCA9685 driver)
- **Compile-Time Feature Switches:**
  - `USE_SPI_GYRO` (`0` = MPU6050 I2C, `1` = BMI323 SPI)
  - `USE_TILT_COMP_GYRO` (`1` = 3-axis tilt-compensated yaw, `0` = legacy Z-only)
  - `ENC_SINGLE_SIDE` (`1` = left encoder only, `0` = dual encoders)
  - `ULTRA_ENABLE_WIFI` (`1` = SoftAP + Web UI enabled; set `0` for serial-only builds to save ~250 KB flash & ~40 KB RAM)
  - `IMU_SPI_HZ` (`1000000UL` default; lower to `500000` for noisy harnesses)

---

## 3. Firmware Architecture ([`src/firmware_main.cpp`](src/firmware_main.cpp))

The firmware implements [`ultra_hal_t`](../../core/include/ultra_hal.h) and ticks `ultra_update()` every `ULTRA_TIMER_MS` (`50 ms` / `20 Hz`):

1. **Non-Blocking Round-Robin Ultrasonic Sensing:** Pings one `HC-SR04` per tick (echo captured via ISR) so 5 sensors never block the 50 ms loop. Returns `ULTRA_RANGE_OPEN_M` / `ULTRA_RANGE_WALL_M` sentinels.
2. **IMU & Cooperative Bias Recalibration:**
   - Initializes the selected IMU (`BMI323` at `100 Hz`, `±250 dps`, ODR/4 bandwidth, chip ID `0x0043`, or `MPU6050`) and performs stationary boot bias calibration.
   - Supports 3-axis tilt compensation (`USE_TILT_COMP_GYRO=1`) and periodic in-mission gyro bias recalibration using `ultra_request_pause()` → waits for motionless encoders & quiet gyro (`< 0.015 rad/s`) → 600 ms bias sampling → `ultra_resume()` with zero odometry loss.
3. **PCA9685 + DRV8871 Motor Mixing & Per-Motor Calibration:**
   - Converts `{linear_mps, angular_radps}` into per-motor 8-bit PWM magnitudes mapped through individual `[min_pwm, max_pwm]` transfer curves, additive trims, startup hold-off delays (`motor_*_start_delay_ms`), and early-cut coast delays (`motor_*_stop_delay_ms`).
   - All tuned curves and calibration constants persist across reboots in ESP32 NVS (`Preferences`).
4. **Wi-Fi SoftAP, Web Console & OTA:**
   - Hosts SoftAP **`UltraSLAM`** (password `ultraslam`) serving the 4-tab LittleFS dashboard (`data/`) over HTTP + WebSocket (`/ws`).
   - Supports wireless OTA updates via `POST /update` for both `firmware.bin` and `littlefs.bin`.

---

## 4. GPIO & Bus Pinout

### Ultrasonic Sensors (`5× HC-SR04`)
| Role | Angle | `TRIG` GPIO | `ECHO` GPIO *(3.3V via Level Shifter)* |
| --- | --- | --- | --- |
| `US_FRONT` | `0°` | `4` | `36` *(input-only)* |
| `US_FRONT_LEFT` | `+45°` | `5` | `39` *(input-only)* |
| `US_FRONT_RIGHT` | `-45°` | `16` | `34` *(input-only)* |
| `US_LEFT` | `+90°` | `17` | `35` *(input-only)* |
| `US_RIGHT` | `-90°` | `18` | `27` |

### IMU Bus (`GPIO21/22/26/33`)
| ESP32 GPIO | BMI323 (`esp32dev_spi`) | MPU6050 (`esp32dev`) | Notes |
| --- | --- | --- | --- |
| `21` | `SCK` / `SCX` | `SCL` | Shared clock line (connect one IMU at a time) |
| `22` | `MOSI` / `SDX` | `SDA` | Shared data line |
| `26` | `MISO` / `SDO` | Reserved (NC) | Required in 4-wire SPI |
| `33` | `CS` / `CSB` | Reserved (NC) | Active-low chip select (optional 10 kΩ pull-up to 3.3V) |
| `3V3` / `GND` | `3V3` / `GND` | `3V3` / `GND` | Keep `BMI323` `IT1`/`IT2` unconnected |

### Motor Expander (`PCA9685` on Secondary `Wire1`) & Encoders
| Function | ESP32 GPIO | Details |
| --- | --- | --- |
| `PCA_SDA` / `PCA_SCL` | `19` / `23` | `Wire1` dedicated to `PCA9685` (`0x40`, `1000 Hz`) |
| `SPEED_LEFT` | `25` | Active left `LM393` encoder ISR |
| `SPEED_RIGHT` | `32` | Disconnected when `ENC_SINGLE_SIDE=1` |

#### PCA9685 → Dual `DRV8871` Channel Map
| Motor | `IN1` (FWD PWM) | `IN2` (REV PWM) |
| --- | --- | --- |
| Front-Left (`L1`) | `CH1` | `CH0` |
| Rear-Left (`L1`) | `CH2` | `CH3` |
| Rear-Right (`L2`) | `CH4` | `CH5` |
| Front-Right (`L2`) | `CH7` | `CH6` |

*(DRV8871 uses 2 PWM inputs per motor: `IN1=PWM, IN2=0` forward; `IN1=0, IN2=PWM` reverse; `0, 0` coast; `4095, 4095` brake. Legacy `CH8–CH11` ENA/ENB channels are silenced to `0`.)*

---

## 5. Electrical & Noise Hygiene Checklist

- **Power Isolation:** Run `12V` battery power directly to the `DRV8871` motor drivers and `MP1584` buck input; feed regulated `5V` from `MP1584` to the ESP32 `5V/VIN`, `HC-SR04`, and logic HV rails. Return sensor/IMU grounds cleanly to the ESP32 star-ground, not through high-current motor returns.
- **Decoupling & Motor Suppression:** Keep `100 nF` ceramic capacitors across each brushed motor's terminals, twist motor power leads, and place `100 nF` + `4.7–10 µF` decoupling close to the IMU supply pins.
- **SPI Harness (`BMI323`):** Keep IMU wires short and away from motor leads/buck converters/sonar wiring. Do **not** put I2C pull-ups or ground capacitors on `SCK`/`MOSI`/`MISO`. If using cables >10–15 cm, pair each SPI signal with a dedicated ground conductor.
- **Bring-up Verification:** Keep the car still at boot for gyro bias calibration, rotate **CCW** and verify yaw increases (`GYRO_Z_SIGN = +1.0f`), then verify 90° turns and calibration primitives from the Web Console before mapping.

> **Historical Note:** [`updated_esp_32_car_tester_final_pinmap.ino`](updated_esp_32_car_tester_final_pinmap.ino) in this folder is an older direct-motor tester sketch excluded from PlatformIO builds and does not reflect the `PCA9685 + DRV8871` production wiring above.

---

## Related Documentation

- [Main Repository README](../../README.md)
- [Calibration Guide](../../docs/calibration.md)
- [Application Note & C API Reference](../../docs/api-reference.md)
- [Configuration Reference (`ultra_config_t`)](../../docs/config-reference.md)
