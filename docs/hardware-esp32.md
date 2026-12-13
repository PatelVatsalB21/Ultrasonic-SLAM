# ESP32 4WD Reference Hardware (`vehicles/esp32_4wd_v1`)

This page documents the production pinout and wiring used by [`vehicles/esp32_4wd_v1/src/firmware_main.cpp`](../vehicles/esp32_4wd_v1/src/firmware_main.cpp) on a **38-pin classic ESP32 (`esp32dev`)**.

---

## 1. Bill of Materials

- **MCU:** 38-pin ESP32 DevKit (`board = esp32dev`)
- **Ultrasonic Sensors:** 5× HC-SR04 (mounted at `0°`, `+45°`, `-45°`, `+90°`, `-90°`) + resistor dividers / level shifters on `ECHO` (`5 V → 3.3 V`)
- **IMU:** MPU6050 (I2C, default `esp32dev` env) **or** BMI323 (SPI, `esp32dev_spi` env)
- **Motor Control:** PCA9685 16-channel I2C PWM expander + dual DRV8871 (or L298N) H-bridge motor drivers + 4× DC gear motors
- **Wheel Encoder:** LM393 speed encoder (single left-wheel configuration; see note below)

---

## 2. GPIO Pinout

### Ultrasonic Sensors (5× HC-SR04)
| Role | Angle | `TRIG` GPIO | `ECHO` GPIO (3.3 V shifted) |
| --- | --- | --- | --- |
| `US_FRONT` | `0°` | `4` | `36` |
| `US_FRONT_LEFT` | `+45°` | `5` | `39` |
| `US_FRONT_RIGHT` | `-45°` | `16` | `34` |
| `US_LEFT` | `+90°` | `17` | `35` |
| `US_RIGHT` | `-90°` | `18` | `27` |

> `GPIO36`, `GPIO39`, `GPIO34`, and `GPIO35` are input-only on ESP32—ideal for `ECHO`. All HC-SR04 `ECHO` lines must be level-shifted from 5 V down to 3.3 V.

### IMU (MPU6050 I2C or BMI323 SPI)
| ESP32 GPIO | MPU6050 (`esp32dev`) | BMI323 (`esp32dev_spi`) |
| --- | --- | --- |
| `21` | `SCL` | `SCK` |
| `22` | `SDA` | `MOSI` |
| `26` | Reserved | `MISO` (`SDO`) |
| `33` | Reserved | `CS` |

### Motor Driver (PCA9685 on Secondary I2C Bus `Wire1`)
| Function | ESP32 GPIO |
| --- | --- |
| `PCA_SDA` | `19` |
| `PCA_SCL` | `23` |

`PCA9685` (`0x40`, `1000 Hz`) drives both DRV8871 motor boards (`CH0–CH7`), isolating motor PWM switching from the ESP32 direct pins.

### Wheel Encoder (`ENC_SINGLE_SIDE = 1`)
| Function | ESP32 GPIO | Status |
| --- | --- | --- |
| `SPEED_LEFT` | `25` | Active ISR |
| `SPEED_RIGHT` | `32` | Disconnected (`ENC_SINGLE_SIDE=1`) |

> **Single-Encoder Note:** On the reference car, the right encoder is physically disconnected (`ENC_SINGLE_SIDE=1`). `firmware_main.cpp` relies solely on the left encoder (`GPIO25`) for forward/reverse distance and discards ticks during in-place turns. Leaving `GPIO32` disabled prevents floating-pin EMI from inflating odometry.

---

## 3. Web Console Access

With `ULTRA_ENABLE_WIFI=1` (default), the ESP32 starts a SoftAP:
- **SSID:** `UltraSLAM`
- **Password:** `ultraslam`

Upload the LittleFS UI (`pio run -e esp32dev -t uploadfs`) and connect to the SoftAP to access live mapping, calibration sliders, manual jog controls, and log streaming.

---

## Related Documentation

- [Calibration Guide](calibration.md) — Tuning `ENC_METRES_PER_TICK`, `GYRO_Z_SIGN`, and motor PWM curves
- [Getting Started](getting-started.md) — PlatformIO build & flash commands
- [Porting to Your Robot (HAL)](porting-hal.md) — Writing a HAL for a different MCU or sensor suite
- [Back to Main README](../README.md)
