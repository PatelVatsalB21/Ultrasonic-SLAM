# Original Concept (2022)

> **Historical Note:** This page preserves the original 2022 single-sensor, time-based Ultrasonic-SLAM concept (now archived under [`legacy/`](../legacy/)). The current [`core/`](../core/) library extends these ideas with 5 fixed ultrasonic sensors, IMU gyro yaw, encoder odometry, and 8-direction Dijkstra navigation.

---

## Concept Overview

Ultrasonic-SLAM was originally conceived as a minimal-hardware indoor mapping approach for microcontrollers (Arduino/ESP) without LiDAR or wheel encoders.

![Concept](media/UltraSLAM%20Intro.png)

A room of dimensions $R_L \times R_W$ is discretized into blocks matching the robot's footprint ($L \times W$), turning the environment into an $m \times n$ grid traversed at calibrated velocity $S$.

### Horizontal & Vertical Motion Timing

| Horizontal (`Moving_h`) | Vertical (`Moving_v`) |
| --- | --- |
| ![Moving Horizontally](media/Moving_h.png) | ![Moving Vertically](media/Moving_v.png) |

Using board uptime (`millis()`) and calibrated speed $S$, travel time per block was derived from robot length $L$ and width $W$.

---

## Early Mapping & Edge Cases

![Basics of Mapping](media/Mapping_b.png)

![Mapping Algorithm](media/Mapping.png)

![Detailed Mapping Case](media/Mapping_2.png)

![Result of Mapping](media/Results_m.png)

The robot began at a reference corner and swept row-by-row, recording `l`, `b`, and `r` spans into a compact 2D array that could be printed over serial, stored in EEPROM, or transmitted over Wi-Fi/Bluetooth.

---

## Localisation, Path Tracing & Dynamic Obstacles

![Localisation](media/Localisation.png)

![Path Tracing](media/Path%20Tracing.png)

![Dynamic Obstacles](media/Dynamic%20Obstacles.png)

- **Localisation:** Tracked estimated position and heading to compute angle and distance to target coordinates.
- **Path Tracing:** Re-followed the mapping sweep for coverage tasks (e.g., floor cleaning or patrol).
- **Dynamic Obstacles:** Used a bypass ("delta") maneuver to measure obstacle edge distance and length, navigate around it, and return to the planned trajectory.

### Legacy Circuit Diagram (2022 Single-Servo Prototype)
![Legacy Circuit](media/Circuit%20Diagram.jpg)

---

## Related Documentation

- [Architecture](architecture.md) — Current HAL-decoupled `core/` design
- [Mapping (`UltraMapperCore`)](mapping.md) — Modern 5-sensor lattice mapper
- [Navigation (`UltraNavCore`)](navigation.md) — Modern 8-dir Dijkstra navigator
- [Back to Main README](../README.md)
