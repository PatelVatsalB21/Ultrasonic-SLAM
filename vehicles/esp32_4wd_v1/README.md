# `embedded/` — ESP32 port of the Ultrasonic-SLAM core

This tree is the **ROS-free, ESP32-targeted** port of the algorithms that live in
`src/ultra_map_sim/src/ultra_mapper.hpp` and `ultra_nav.hpp`. It is built and driven
**without ROS or Gazebo**.

> Read the design first: `docs/09` (feasibility + HAL/data contract), `docs/10` (phased
> plan), `docs/13` (drift suite — ported as baseline), `docs/15` (optimization rules).
> This README is the map of the code; those docs are the *why*.

## Layout (PlatformIO project)

```
embedded/
├── platformio.ini        # 2 envs: `native` (host harness) + `esp32dev` (firmware)
├── core/                 # the algorithm core — NO rclcpp, NO Arduino, NO WiFi, NO STL containers
│   ├── ultra_types.h     # enums + constants: modes, sensor IDs, cell values, sentinels
│   ├── ultra_config.h    # ultra_config_t — every tunable (mirrors params.yaml / nav_params.yaml)
│   ├── ultra_hal.h       # ultra_hal_t — the user-supplied sensor/motor callbacks (engineering units)
│   ├── ultra_status.h    # ultra_status_t — what the web/debug layer reads each tick
│   └── ultra_api.h       # the extern "C" public API (ultra_begin/update/...)
│                         # (.c/.cpp implementations are added as the extraction proceeds)
├── src/
│   ├── host_main.cpp     # `native` env entry — scripted-world driver + map dump (?/./#)
│   └── firmware_main.cpp # `esp32dev` env entry — Arduino setup()/loop(), non-blocking tick
└── host_sim/             # CMake FALLBACK only (builds the same ../src/host_main.cpp)
    └── CMakeLists.txt
```

Target board: **38-pin classic ESP32** (dual-core, WiFi+BT) → `board = esp32dev`.

## The two hard rules (see `docs/15` §0)

1. **The `core/` never includes ROS, Arduino, WiFi, or STL containers.** It consumes
   engineering units via `ultra_hal_t` and produces grid writes + a velocity command.
   If the core ever needs `#include <WiFi.h>` or `<vector>`, the design is wrong — push it
   to the adapter (ESP32 sketch) or use a fixed buffer.
2. **The ROS sim is the golden reference.** Every piece extracted into `core/` is proven
   behaviour-identical to the sim via the `host_sim` harness (map-diff + decision-trace +
   float/double + zero-alloc gates — `docs/15` §2). Nothing is kept unverified.

## Status

**Scaffolding only (2026-06-26).** The interface headers and harness skeleton exist and
should compile; **no algorithm logic has been ported yet.** Extraction order (per `docs/10`
Phase 1): grid + pose/lattice math → sensor reduction → state machine → drift suite →
Dijkstra (nav). Each step lands behind these interfaces and is harness-verified.

## Building

**PlatformIO (primary)** — open `embedded/` in VS Code with the PlatformIO extension:
```sh
pio run -e native -t exec     # build + run the host harness (verification loop)
pio run -e esp32dev           # build the ESP32 firmware
pio run -e esp32dev -t upload # flash the 38-pin ESP32
```

**CMake (fallback, no PlatformIO needed)** — any box with CMake + a C++17 compiler:
```sh
cd embedded/host_sim
cmake -B build && cmake --build build
./build/ultra_host_sim        # currently prints a scaffold self-check
```
Both build the same `src/host_main.cpp`. No ROS / Gazebo required — that is the point.


## IMU selection and current car wiring (2026-10-31)

The production firmware is `src/firmware_main.cpp`. `USE_SPI_GYRO=0` (default)
keeps the existing MPU6050 software I2C driver and its bus recovery. Set
`USE_SPI_GYRO=1` to use a **BMI323** on primary 4-wire hardware SPI:

```sh
pio run -e esp32dev       # MPU6050, software I2C
pio run -e esp32dev_spi   # BMI323, hardware SPI; adds -D USE_SPI_GYRO=1
```

Both builds use the same GPIO allocation. The previous unused SPI placeholder
assigned CS to GPIO25, conflicting with the left encoder. **CS is now GPIO33**;
GPIO25 stays the left encoder. No existing production-car wire needs moving for
I2C operation. Reserve GPIO26 and GPIO33 now for the future SPI sensor. Explicit
SPI routing avoids default VSPI GPIO18/19/23, already used by sonar/PCA9685.

| ESP32 GPIO | MPU6050 (I2C build) | BMI323 (SPI build) |
| --- | --- | --- |
| 21 | SCL | SCK / SCX (clock) |
| 22 | SDA | MOSI / SDX (sensor data input) |
| 26 | Reserved, unconnected | MISO / SDO (sensor data output) |
| 33 | Reserved, unconnected | CS / CSB (active low) |
| 3V3 | Module supply compatible with 3.3 V | ESP32 3V3 → board 3V3 (recommended) |
| GND | GND; AD0 to GND for address 0x68 | GND |

For the 7Semi header specifically, `VIN` may instead be connected to the ESP32
5 V/VIN rail, because the board listing specifies a 3.6–5 V input. In that
alternative wiring leave the board `3V3` pin unconnected. Do not power both
`VIN` and `3V3`, and never connect 5 V to `3V3`. The SPI signal pins remain
3.3 V logic; verify the breakout is populated as the 7Semi regulated board
before using VIN.

The header labels `IT1`/`IT2` are interrupt outputs (`INT1`/`INT2`). They are
not required by the current polling driver and should remain unconnected:

| BMI323 header | ESP32 GPIO | Current use |
| --- | --- | --- |
| INT1 / IT1 | NC | Reserved for a future data-ready interrupt |
| INT2 / IT2 | NC | Reserved for a future interrupt |

`SDO` is required in four-wire SPI and is the sensor-to-controller data line:
connect BMI323 `SDO` / `MISO` to ESP32 **GPIO26**. The firmware already routes
GPIO26 as `IMU_SPI_MISO`; it is not optional and no driver change is required.

### SPI wiring noise checklist

Use short connections and keep the IMU and its wires away from L298N modules,
motor leads, the PCA9685, DC/DC converters, and ultrasonic wiring. Mount the
IMU firmly to the chassis, near its rotation centre if practical; loose mounts
and chassis flex appear as real gyro motion.

For a cable longer than roughly 10–15 cm, use twisted pairs with **ground as
the mate for each signal**, rather than twisting two SPI signals together:

| Twisted pair | Notes |
| --- | --- |
| 3V3 – GND | Supply pair; preferred power connection for this breakout |
| SCL/SCK (GPIO21) – GND | Most important signal pair |
| SDA/MOSI (GPIO22) – GND | Use a separate ground conductor if available |
| SDO/MISO (GPIO26) – GND | Use a separate ground conductor if available |
| CS (GPIO33) – GND | Use a separate ground conductor if available |

CAT5/CAT6 is practical: dedicate one pair to 3V3/GND and the remaining pairs
to SCK/GND, MOSI/GND, and MISO/GND; keep CS short beside a ground. For a long
harness, use shielded cable with the shield connected to ground at the ESP32
end only. Do not use the motor supply return as the sensor ground path: return
the IMU ground to the ESP32 power-entry/star-ground area.

Add a **100 nF ceramic capacitor and 4.7–10 uF ceramic bulk capacitor** between
the breakout `3V3` and `GND`, physically at the board header, if the existing
board capacitors or cable placement are insufficient. Do not add capacitors from
SCK, MOSI, MISO, or CS to ground: they round SPI edges and can cause failures.
Keep 100 nF capacitors directly across each brushed motor's terminals, use the
motor driver's recommended supply bulk capacitance, and twist each motor's two
power leads.

SPI uses push-pull signals, so do **not** fit I2C-style pull-ups on SCK, MOSI,
or MISO. Fit one optional **10 kOhm pull-up from CS to 3V3** near the BMI323 so
it stays deselected while the ESP32 reboots. Do not add a pull-up/pull-down to
MISO. For ringing on a wired harness, fit **33 Ohm series resistors** close to
the ESP32 on SCK, MOSI, and CS; use 22–47 Ohm as the tuning range. Do not fit
them by default on a short (<10 cm) connection. MISO normally needs none; if a
scope shows a MISO reflection, add 22–33 Ohm at the BMI323 end.

The firmware runs SPI at 1 MHz, far below the breakout's stated 10 MHz maximum.
For diagnosis of a long or noisy harness, rebuild with `-D IMU_SPI_HZ=500000`;
retain the lowest rate that is reliable. The BMI323 is configured for a 100 Hz
gyro output rate and ODR/4 bandwidth. Keep the car still for boot calibration,
then repeat the 90-degree turn test after changing wiring.

Use one IMU at a time: disconnect the MPU6050 before using SPI on the shared
21/22 wires. MPU6050 SDA/SCL need external pull-ups to **3.3 V** (often already
on the breakout). Do not use pull-ups to 5 V. BMI323 SPI needs no I2C pull-ups;
remove any breakout jumper that hard-ties CS high. A 10 kOhm CS pull-up to 3.3 V
keeps the sensor deselected during ESP32 boot. Leave BMI323 INT1/INT2 unused;
use the breakout's SCK/MOSI/MISO/CS pins, not its Qwiic connector.
Use short wiring, common ground, and local supply decoupling (100 nF near the
sensor; follow the breakout manufacturer's supply requirements).

Other production-car connections, identical in both builds:

| Function | ESP32 GPIO |
| --- | --- |
| PCA9685 SDA / SCL (separate motor I2C bus) | 19 / 23 |
| Left / right encoder OUT | 25 / 32 |
| Sonar TRIG: front, front-left, front-right, left, right | 4, 5, 16, 17, 18 |
| Sonar ECHO: same order | 36, 39, 34, 35, 27 |

HC-SR04 ECHO outputs require division/level shifting to 3.3 V. GPIO36/39/34/35
are input-only. Motor control stays on PCA9685 channels defined in the firmware.
The old root-level pin-map document and `updated_esp_32_car_tester_final_pinmap.ino`
are historical direct-motor tester wiring, **not this production wiring**; that
standalone tester is excluded by PlatformIO and still MPU6050-only.

### SPI behavior and bring-up

The BMI323 driver uses Arduino hardware SPI at 1 MHz, mode 0, MSB first, with
explicit transaction/CS boundaries. The device also accepts mode 3, but mode 0
is used consistently for the ESP32. BMI323 SPI reads are 16-bit little-endian
and require a dummy byte; the driver performs the required initial dummy read
after power-up and after every soft reset. It verifies chip ID 0x0043, configures
the gyroscope for 100 Hz, +/-250 dps, high-performance mode, ODR/4 bandwidth,
and converts gyro Z at 131.072 LSB per degree/s. Accelerometer/FIFO are unused.
Configuration/error and gyro-data-ready checks prevent integration of invalid
samples; BMI323's 0x8000 invalid-data word is rejected. Repeated raw values are
valid at rest and are not treated as a fault. Failed/unready reads return NAN to
the existing yaw hold/turn-failure logic. A detected configuration loss requires
reinitialization (the existing loop-freeze recovery reinitializes the selected
IMU); SPI has no CRC or ACK, so it cannot detect every corrupted sample.

SPI is master-clocked and has no slave-held SCL/ACK wait, so the MPU6050's I2C
bus-stuck workaround is unnecessary for this connection. It does not eliminate
power/EMI faults, software/peripheral failures, or task stalls. The existing motor
watchdog remains enabled; the PCA9685 still uses its own hardware I2C timeout.
Register and electrical reference: [Bosch BMI323 datasheet, BST-BMI323-DS000](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi323-ds000.pdf).

Before driving, keep the car still during boot calibration, verify the selected
IMU initializes, then rotate the chassis counterclockwise and confirm positive
yaw. Adjust `GYRO_Z_SIGN` if the new board is mounted differently. Validate bias,
90-degree turns, unplugged sensor behavior, and motor-noise performance on the
actual car; compilation cannot establish electrical reliability.

Driver regression checks (desktop Python + g++):

```sh
python tests/check_spi_driver.py
```

These run the production SPI code against a register-level fake and cover wrong
identity, reset timeout, configuration loss, data readiness, byte order/sign/scale,
legitimate repeated samples, and saturation of the consecutive-failure counter.
They supplement the two firmware builds; they do not simulate electrical faults.
