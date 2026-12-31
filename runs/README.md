# Validation Runs (`runs/`)

Each directory under `runs/` records a numbered, dated validation checkpoint with its configuration (`params.yaml`), generated ASCII occupancy maps (`maps/*.txt`), and a `manifest.md` summarizing the run.

> **Note on Video & Logs:** Large `.mkv` recordings and `.log` traces are stored locally in `<run>/media/` (ignored by `.gitignore`) and attached to the corresponding GitHub Release.

| Run ID | Date | Target / Environment | Notes |
| --- | --- | --- | --- |
| [`r001_2026-12-13_ros2_baseline`](r001_2026-12-13_ros2_baseline/manifest.md) | 2026-12-13 | ROS 2 Humble + Gazebo (`ultra_map_sim`) | Baseline mapping & navigation across 7 worlds (`square`, `plus`, `plus_obstacle`, `h`, `s`, `t`, `u`) |
| [`r002_2026-12-27_esp32_real`](r002_2026-12-27_esp32_real/manifest.md) | 2026-12-27 | Real ESP32-4WD Hardware (`esp32_4wd_v1`) | Real bedroom mapping (`75` free cells, `26.34 m`) & point-to-point navigation (`5.42 m`) around bed & obstacles |
