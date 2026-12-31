# Run `r002_2026-12-27_esp32_real` — Real ESP32-4WD Hardware Validation

End-to-end validation of [`core/`](../../core/) running **standalone on a bare-metal ESP32** inside a furnished bedroom—no Linux companion computer, no ROS, no external cameras or LiDAR.

| Autonomous Mapping (`ESP32-4WD`) | Point-to-Point Navigation (`ESP32-4WD`) |
| --- | --- |
| <img src="../../docs/media/esp32_mapping_demo.gif" alt="Real ESP32-4WD Autonomous Bedroom Mapping" width="440"/> | <img src="../../docs/media/esp32_nav_demo.gif" alt="Real ESP32-4WD Point-to-Point Navigation" width="440"/> |

---

## 1. Test Environment (Real Furnished Bedroom)

- **Floor & Dimensions:** Glossy ceramic-tiled indoor bedroom (`14×12` active cells at `0.30 m/cell` ≈ `4.2 m × 3.6 m` bounding box).
- **Real-World Obstacles & Features:**
  - Perimeter painted walls and dark wooden doorway corner (`CORNER_ALIGN` origin anchor) with a black granite threshold step
  - Sliding wardrobe wall along the main corridor (with recessed toe-kick)
  - Double bed frame forming an interior `~7×6` obstacle (`BED`) with slight upper-frame overhang, splitting the room before opening into a narrow corridor behind it
  - Stacked cardboard boxes (`BOX`) and panel in the far corner behind the bed

### Room Preview (Annotated Map & Multiple Angles)

<p align="center">
  <img src="images/room_overview_annotated.png" alt="Real Bedroom Test Arena Annotated Map, Nav Path & Multi-Angle Viewpoints" width="900"/>
</p>

<details>
<summary>Full-Resolution Bedroom Photos (4 Angles)</summary>

| Main Corridor (Doorway Anchor & Wardrobe) | Top-Down Main Corridor (`BED` ↔ Wardrobe) |
| --- | --- |
| <img src="../../docs/media/room/20261229_114532.jpg" alt="Real Bedroom Main Corridor Low Angle" width="430"/> | <img src="../../docs/media/room/20261229_114838.jpg" alt="Top-Down View of Main Corridor" width="430"/> |

| Rear Corridor Behind Bed & Corner Boxes | Full Room Length (Bed, Wardrobe & Far Boxes) |
| --- | --- |
| <img src="../../docs/media/room/20261229_114903.jpg" alt="Top-Down View Behind Bed and Corner Boxes" width="430"/> | <img src="../../docs/media/room/20261229_114501.jpg" alt="Wide Side View of Bedroom Test Arena" width="430"/> |

</details>

---

## 2. Vehicle & Configuration (`esp32_4wd_v1`)

For complete wiring, GPIO pinout, BOM, and electrical schematic, see **[`vehicles/esp32_4wd_v1/README.md`](../../vehicles/esp32_4wd_v1/README.md)** and **[`car_layout.jpg`](../../vehicles/esp32_4wd_v1/car_layout.jpg)**.

| Electrical & Physical Layout | PoC Chassis (Top-Down) |
| --- | --- |
| <img src="../../vehicles/esp32_4wd_v1/car_layout.jpg" alt="ESP32 4WD Car Physical and Electrical Layout" width="430"/> | <img src="../../docs/media/car/20261230_171737.jpg" alt="Real ESP32-4WD PoC Chassis Top View" width="430"/> |

| Recessed Corner Sensors vs. Protruding Wheels | Motor-Shaft Encoder Disc + LM393 Sensor |
| --- | --- |
| <img src="../../docs/media/car/20261230_171748.jpg" alt="Front View Showing Inboard Sensors and Outboard Wheels" width="430"/> | <img src="../../docs/media/car/20261230_171447.jpg" alt="Slotted Encoder Disc Mounted on Motor Shaft" width="430"/> |

*(More angles including rear-left shaft encoder alignment and isometric battery/driver layout are available in [`docs/media/car/`](../../docs/media/car/) and [`vehicles/esp32_4wd_v1/README.md`](../../vehicles/esp32_4wd_v1/README.md).)*

| Component | Specification | Reference |
| --- | --- | --- |
| **Vehicle Platform** | 4WD 12V PoC skid-steer chassis (`0.29 m × 0.30 m`, `0.29 m` wheelbase); 200 RPM front + 60 RPM rear gear motors matched via per-motor PWM curves | [`vehicles/esp32_4wd_v1/README.md`](../../vehicles/esp32_4wd_v1/README.md) |
| **Microcontroller** | 38-pin ESP32 DevKit (`240 MHz` dual-core: Core 1 = `20 Hz` SLAM, Core 0 = Wi-Fi SoftAP + WebSocket console) | [`vehicles/esp32_4wd_v1/README.md`](../../vehicles/esp32_4wd_v1/README.md#L11-L26) |
| **Range Sensors** | 5× HC-SR04 ultrasonics (`0°`, `±45°`, `±90°`) with `5V → 3.3V` level shifters, polled non-blocking round-robin (`30 ms`) | [`vehicles/esp32_4wd_v1/README.md`](../../vehicles/esp32_4wd_v1/README.md#L92-L101) |
| **IMU** | Bosch BMI323 (`esp32dev_spi`, `100 Hz`, 3-axis tilt-compensated yaw, `imu_gyro_scale: 1.0035`) + cooperative `PAUSED` `600 ms` periodic bias recalibration | [`vehicles/esp32_4wd_v1/README.md`](../../vehicles/esp32_4wd_v1/README.md#L103-L111) |
| **Wheel Encoder** | Single rear-left LM393 optical sensor (`GPIO25`, 11-slot 3D-printed disc on motor shaft, `0.021418 m/tick`); right encoder disconnected (`ENC_SINGLE_SIDE=1`) | [`vehicles/esp32_4wd_v1/README.md`](../../vehicles/esp32_4wd_v1/README.md#L113-L119) |
| **Drivetrain Control** | `PCA9685` (`Wire1`, `0x40`) + 2× `DRV8871` H-bridges + `3S 18650` battery pack + `MP1584` 5V buck | [`vehicles/esp32_4wd_v1/README.md`](../../vehicles/esp32_4wd_v1/README.md) |
| **Run Parameters** | `oneblock_dist_m: 0.30`, `map_size: 64`, `explore_unknown_enabled: false`, `speed_mps: 0.25`, `turn_kp: 4.5`, `heading_ki: 1.2` | [`ultra_config.json`](ultra_config.json) |

---

## 3. Results & Behaviors Verified

| Phase | Scope & Distance | Memory Allocated | Key Outcomes |
| --- | --- | --- | --- |
| **Autonomous Mapping** | `26.344 m` traveled (`1,511` left ticks), rows `32–41`, **`75` free cells** | `1,024 B` packed `64×64` grid (`explore=no`) | Boot `CORNER_ALIGN` locked origin `(-0.159, +0.007) m`; serpentine sweep mapped perimeter walls, doorway, wardrobe, bed frame, and corner boxes; `CHECK_CORNER` → `FIND_SPACE` recovered missed gaps before clean `STOPPED` (`yaw=-1.33°`); cooperative `PAUSED` `600 ms` `GYRO_RECAL` cycles ran mid-mission with zero odometry loss. |
| **Point-to-Point Navigation** | `5.419 m` path (`337` left ticks), `(1,1) → (10,10)` | `49 B` trimmed `14×12` grid + `22,148 B` Dijkstra scratch | `CORNER_ALIGN` locked anchor `(-0.154, +0.008) m`; 8-dir turn-aware Dijkstra routed around the bed obstacle; `WALL_SNAP` and `WALL_SNAP_HARD` (`+0.86°` correction on `2.15°` tilt) held corridor tracking; 2× cooperative `PAUSED` `GYRO_RECAL` cycles ran safely; front sensor confirmed far wall (`F=0.10–0.11 m`) → `OBSTACLE_DETECTED` → `ARRIVED`. |

### Generated Room Map ([`maps/real_room_map.txt`](maps/real_room_map.txt))

```text
???????????????????????????????##############???????????????????
???????????????????????????????#............#???????????????????
???????????????????????????????##...........#???????????????????
???????????????????????????????##.....#######???????????????????
???????????????????????????????#......#######???????????????????
???????????????????????????????#.....########???????????????????
???????????????????????????????#.....########???????????????????
???????????????????????????????#.....########???????????????????
???????????????????????????????#......#######???????????????????
???????????????????????????????#..........###???????????????????
???????????????????????????????#..........###???????????????????
???????????????????????????????##############???????????????????
```

---

## 4. Full-Length Videos & Telemetry Logs

> **Note:** Full `.mp4` videos and `.log` traces are gitignored in [`media/`](media/) for repository size hygiene and hosted on **[GitHub Releases](https://github.com/PatelVatsalB21/Ultrasonic-SLAM/releases)**. Links below point directly to local `media/` files when cloned locally:

| Mission | Explained Dashboard (1080p) | Full-Length Raw Camera Feed (`1×`) | Telemetry Log & Map |
| --- | --- | --- | --- |
| **Autonomous Mapping** | [`media/esp32_mapping_explained.mp4`](media/esp32_mapping_explained.mp4) (`70 s`, floor video + live grid + sensors + logs) | [`media/20261227_223615_1x_960x544.mp4`](media/20261227_223615_1x_960x544.mp4) (`303 s`, full run) | [`media/Real_room_mapping.log`](media/Real_room_mapping.log) · [`maps/real_room_map.txt`](maps/real_room_map.txt) |
| **Point-to-Point Navigation** | [`media/esp32_nav_explained.mp4`](media/esp32_nav_explained.mp4) (`58 s`, floor video + Dijkstra path + sensors + logs) | [`media/20261227_170935_1x_960x544.mp4`](media/20261227_170935_1x_960x544.mp4) (`108 s`, full run) | [`media/Real_room_nav.log`](media/Real_room_nav.log) |

---

## 5. Observed Challenges & Proof-of-Concept Chassis Limitations

Because `esp32_4wd_v1` was built as a rapid proof-of-concept chassis to validate `core/` on real hardware, several mechanical, electrical, and acoustic imperfections still affect raw sensor quality and produce minor map artifacts—such as the **1-block row-to-row parity / edge offset** visible in [`real_room_map.txt`](maps/real_room_map.txt) (e.g. `##` vs. `#` along the left edge and `6–7` cell width variation along the bed boundary):

- **Recessed Corner Sensors vs. Protruding Wheels:** As shown in the front view above, the `±45°` corner HC-SR04 sensors sit inboard on the deck while the wheels extend outside the chassis footprint (`0.29 m` width). When turning or passing close to inward/concave corners, an outer wheel can graze or clip the corner before the recessed diagonal sensor reads close range. Firmware `inward_corner` guards and safety margins reduce this, but cannot completely eliminate a physical wheel overhang.
- **Gyro Drift & Bias Wander:** Even with `BMI323` on SPI, 3-axis tilt compensation, and periodic `PAUSED` `600 ms` `GYRO_RECAL` cycles, thermal/rate drift still leaves small heading error across long sweeps (mapping ended at `-1.33°`; navigation `WALL_SNAP_HARD` corrected `+0.86°` out of a `2.15°` tilt).
- **Single-Side Encoder Instability & 4WD Skid-Steer Scrub:** Only the rear-left wheel is instrumented (`ENC_SINGLE_SIDE=1`), using a 3D-printed 11-slot disc mounted on the motor shaft. Mechanical shaft play/disc wobble, zero encoder feedback during in-place turns, and 4WD tire scrub across glossy floor tiles introduce sub-cell odometry variance that can shift row transitions by up to ±1 block.
- **Ultrasonic Instability, Wide Beam & Multi-Height Room Geometry:** HC-SR04 modules exhibit rapid tick-to-tick range fluctuations, `~15–30°` acoustic beam spread, and oblique specular reflections off smooth tiles and painted walls. In the real bedroom, overhanging bed edges, recessed wardrobe kickplates, stacked boxes, and the low granite doorway threshold reflect at slightly different planes than ideal flat walls. Firmware mitigates spikes via `30 ms` round-robin polling, single-spike holdback, median filtering, and `wait_scan_ticks = 8` / `obstacle_confirm_ticks = 8`, yet boundary jitter persists.
- **EMI Signal Noise on Jumper Harnesses:** Long unshielded jumper wires routed near 12V motor leads and `DRV8871` PWM switching couple switching noise onto HC-SR04 `ECHO` and `LM393` lines (mitigated via `150 µs` ISR blanking, RC filtering, twisted power leads, and `100 nF` decoupling caps, though not zero on a breadboard-style harness).
- **Ground Bounce & Supply Sag on Motor Start/Surge:** Simultaneous 4-motor starts and direction reversals create inductive ground bounce (`V = L · di/dt`) and 12V/5V rail ripple across shared chassis returns (mitigated with star wiring, `1000 µF` bulk caps on `DRV8871` inputs, `100 nF` motor snubbers, and a `2.5 m/s²` soft-start ramp).
- **Mismatched Motor Gearboxes & Battery Sag:** Balancing 200 RPM front motors against 60 RPM rear motors via per-motor PWM curves/trims helps straight tracking, though speed matching shifts slightly as the `3S` Li-Ion pack discharges (`12.6 V → ~11.1 V`).
- **Offline Frontier Exploration Disabled at `map_size = 64`:** With Wi-Fi SoftAP active, `exploreScratchBytes(64)` (`~248 KB`) exceeds free ESP32 heap, so this `64×64` run used `explore_unknown_enabled: false` (`explore=no`), relying purely on serpentine sweep + `FIND_SPACE` backtracking (sufficient for this layout; complex multi-branch pockets on ESP32 require `map_size <= 40` or `ULTRA_MODE_MAP_HYBRID`).
