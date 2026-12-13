# Navigation (`UltraNavCore`)

`UltraNavCore` navigates an **already-mapped** environment (either loaded from ASCII via `ultra_nav_load_map()` or adopted directly from the mapper via `ultra_nav_use_current_map()`), supporting both **point-to-point** travel and **full-coverage room sweeps** with live obstacle replanning.

---

## 1. Path Planning: 8-Direction Turn-Aware Dijkstra

![Navigation & Localisation Concept](media/concept_navigation_dijkstra.jpg)

Instead of shortest Euclidean paths that scrape walls or zigzag unnecessarily, the planner runs an **8-direction (cardinal + diagonal) turn-aware Dijkstra**:
- **Wall Inflation (`nav_inflate_cost` / `nav_inflate_no_diag`):** Penalizes cells adjacent to walls (`#`) and prevents diagonal corner cutting across wall corners.
- **Turn Penalty (`turn_penalty`):** Biases paths toward straight segments and minimal rotations—critical for wheeled robots with skid or turn-skid drift.

![Full-Coverage Navigation & Cooperative Safety Hooks](media/concept_nav_coverage.jpg)

---

## 2. Navigator State Machine (`NavState`)

```mermaid
flowchart TD
    AW(["AWAITING_POSITION"]) -->|"ultra_nav_set_position()"| IDLE(["IDLE"])
    IDLE -->|"ultra_nav_set_target()"| PLAN["PLANNING<br/>(8-dir Dijkstra)"]
    IDLE -->|"ultra_nav_start_scan()"| FSP["FULL_SCAN_PLANNING<br/>(coverage sweep)"]

    PLAN --> TURN["TURNING<br/>(align to next waypoint)"]
    FSP --> TURN
    TURN --> MOVE["MOVING<br/>(pose-anchored drive)"]

    MOVE -->|"dynamic obstacle ahead"| OBS["OBSTACLE_DETECTED"]
    OBS --> REPLAN["REPLANNING<br/>(mark wall &amp; re-run Dijkstra)"]
    REPLAN --> TURN

    MOVE -->|"target reached"| ARR(["ARRIVED"])
    MOVE -->|"scan finished"| RET["RETURNING_TO_BASE"]
    RET --> STOP(["STOPPED"])

    MOVE -.->|"ultra_request_pause()"| PAUSE(["PAUSED"])
    PAUSE -.->|"ultra_resume()"| MOVE
```

### State Summary
| State | Role |
| --- | --- |
| `AWAITING_POSITION` | Map is loaded; waiting for `ultra_nav_set_position(x, y, map_yaw_rad)` (and optional `CORNER_ALIGN`). |
| `IDLE` | Pose known; ready for a point-to-point target or full-coverage scan command. |
| `PLANNING` / `FULL_SCAN_PLANNING` | Computes optimal collision-free trajectory across `.` free cells. |
| `TURNING` | Rotates smoothly in place to face the next waypoint (with configurable creep zone and timeout). |
| `MOVING` | Drives waypoint-to-waypoint with closed-loop heading hold and pose-anchored block tracking. |
| `OBSTACLE_DETECTED` / `REPLANNING` | When ultrasonic sensors detect an unmapped obstacle blocking the path, marks the obstacle cell and replans an alternate route around it. |
| `ARRIVED` / `RETURNING_TO_BASE` / `STOPPED` | Target arrival notification (`ultra_nav_take_event() == 1`), return-to-origin after full scan, or halted (`2` if completely blocked). |

---

## 3. Offline vs. Hybrid Navigation Mode

| Mode | API | Memory & Behavior |
| --- | --- | --- |
| **Offline** | `ultra_nav_load_map()` / `ultra_nav_use_current_map()` | Holds the trimmed map grid and Dijkstra scratch directly in device RAM. |
| **Hybrid** | `ultra_nav_hybrid_begin(global_w, global_h, win_r)` | Stores only a **`(2·win_r + 1)²` local sliding window** on-device while a host/browser holds the full global map and supplies waypoint paths (`ultra_nav_hybrid_set_path()`). Newly discovered obstacles on-device stream back via `ultra_nav_hybrid_take_cell_update()`. |

---

## Related Documentation

- [Mapping (`UltraMapperCore`)](mapping.md) — How rooms are mapped before navigation
- [Application Note & API Reference](api-reference.md) — `ultra_nav_*` calls and event polling
- [Configuration Reference](config-reference.md) — `nav_inflate_*`, `turn_penalty`, `reaim_*`, and `noise_tolerance_blocks`
- [Back to Main README](../README.md)
