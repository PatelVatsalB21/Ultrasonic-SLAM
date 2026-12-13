# Mapping (`UltraMapperCore`)

`UltraMapperCore` explores an **unknown** indoor environment using 5 ultrasonic sensors (`0°`, `±45°`, `±90°`), IMU heading, and signed wheel odometry, building a 2-D occupancy grid (`?` unknown, `.` free, `#` wall).

---

## 1. Core Mapping Concept

![Ultrasonic-SLAM Mapping Concept](media/concept_mapping_lattice.jpg)

Rather than accumulating noisy raw point clouds, the mapper discretizes space into a **pose-anchored lattice** of grid cells (`oneblock_dist_m`, default `0.30 m`). Between block commits, continuous odometry (`ds` along fused IMU yaw) tracks motion; at each block boundary, the pose anchor snaps toward the ideal lattice cell center while optional **wall-snap**, **slip feed-forward**, and **hard heading squaring** suppress drift.

![Pose-Anchored Lattice & Multi-Layer Drift Compensation](media/concept_drift_compensation.jpg)

---

## 2. Mapper State Machine (`MapperState`)

```mermaid
flowchart TD
    IDLE(["IDLE"]) --> CA["CORNER_ALIGN<br/>(optional boot squaring)"]
    CA --> MF["MOVE_FORWARD<br/>(sweep row &amp; mark cells)"]
    IDLE --> MF

    MF -->|"wall / corner ahead"| CC["CHECK_CORNER<br/>(front + ±45° confirm)"]
    CC -->|"wall on side"| FS["FIND_SPACE<br/>(seek side opening + overshoot)"]
    CC -->|"open side"| MD["MOVE_DOWN<br/>(step to next row)"]
    FS --> MD
    MD --> NR["NEXT_ROW<br/>(turn into new sweep direction)"]
    NR --> MF

    NR -->|"no sweep space"| RE["RE_ENTRY_RECOVERY"]
    MF -->|"sweep exhausted"| EX["EXPLORE_UNKNOWN<br/>(frontier path planning)"]
    RE --> MF
    EX --> MF
    EX -->|"all reachable explored"| STOP(["STOPPED"])

    MF -.->|"ultra_request_pause()"| PAUSE(["PAUSED"])
    PAUSE -.->|"ultra_resume()"| MF
```

### State Summary
| State | Role |
| --- | --- |
| `CORNER_ALIGN` | Optional startup calibration that probes nearby corner walls to establish initial alignment. |
| `MOVE_FORWARD` | Drives straight along the current cardinal direction with closed-loop heading hold, writing `CELL_FREE` / `CELL_WALL` every block. |
| `CHECK_CORNER` | Confirms front and diagonal (`±45°`) wall closures before deciding whether to step down or search for a gap. |
| `FIND_SPACE` | Travels along a blocking wall until a side sensor detects an opening, adding `find_space_overshoot_m` so the rear bumper clears the corner before turning. |
| `MOVE_DOWN` | Advances orthogonally into the next row. |
| `NEXT_ROW` | Rotates into the next sweep direction and resumes `MOVE_FORWARD`. |
| `RE_ENTRY_RECOVERY` | Handles re-entering previously visited regions cleanly when returning from islands or narrow corridors. |
| `EXPLORE_UNKNOWN` | Finds remaining reachable `?` frontier cells adjacent to mapped `.` cells and navigates to them to finish non-convex rooms (e.g., `U`, `H`, `plus`, `S`). |
| `PAUSED` / `STOPPED` | Safe cooperative pause at block boundaries (`PAUSED`) or mission completion (`STOPPED`). |

---

## 3. Offline vs. Hybrid Streaming Mode

| Mode | API | Memory & Behavior |
| --- | --- | --- |
| **Offline** | `ULTRA_MODE_MAP_OFFLINE` + `ultra_map_alloc(map_size)` | Holds the full `map_size × map_size` 2-bit grid + frontier scratch in device RAM. Stops if the bounded arena fills. |
| **Hybrid** | `ULTRA_MODE_MAP_HYBRID` + `ultra_hybrid_begin(band_cols)` | Keeps only a **`band_cols × 3` rolling row band** in device RAM. As the robot advances rows, evicted lines stream out via `hal->map_chunk()` (paced by `hal->hybrid_can_send()`). If `hal->region_fetch()` is also provided, re-entering earlier rows fetches history back from the host/browser. |

---

## Related Documentation

- [Navigation (`UltraNavCore`)](navigation.md) — Path planning & execution on mapped grids
- [Application Note & API Reference](api-reference.md) — Calling mapper functions from C/C++
- [Configuration Reference](config-reference.md) — All `map_*`, `wall_snap_*`, `slip_*`, and `explore_*` knobs
- [Back to Main README](../README.md)
