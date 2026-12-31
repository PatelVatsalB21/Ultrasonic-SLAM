# Calibration Guide

Good mapping and navigation depend on matching [`ultra_config_t`](../core/include/ultra_config.h) and firmware hardware constants to your physical chassis. Calibrate in order from Stage 1 to Stage 5.

---

## Stage 1 — Geometry & Encoder Scale

Measure physically and update in `ultra_config_t` (or `firmware_main.cpp`):

- `car_width_m`, `car_length_m`, `wheel_base_m`
- `oneblock_dist_m`: Grid cell size in metres (default `0.30 m`).
- `corner_align_front_mount_m`: Distance from robot center to the front ultrasonic sensor face.
- `wall_snap_side_mount_m`: Lateral offset of the side sensors from robot center.
- `ENC_METRES_PER_TICK` / `metres_per_tick`: Drive the car straight for a known distance $D$ (e.g., `2.0 m`), count left encoder ticks $N$, and set `metres_per_tick = D / N`.

---

## Stage 2 — IMU Orientation & Gyro Bias

1. Mount the IMU rigidly near the center of rotation with Z-axis pointing **up**.
2. Keep the car completely still during boot so startup gyro bias calibration completes.
3. Rotate the car **counterclockwise (CCW)**: `read_yaw_rad()` must **increase** (REP-103 convention). If it decreases, flip `GYRO_Z_SIGN` (`-1.0f`) in `firmware_main.cpp`.
4. Run a 90° turn test (`1.5708 rad`) and tune `imu_gyro_scale` if turns consistently under- or over-rotate.

---

## Stage 3 — Motor Deadband, Trim & Startup/Coast Compensation

Real brushed 4WD motors rarely break away or coast identically. `ultra_config_t` provides per-motor calibration (also tunable from the ESP32 Web UI and persisted to NVS):

- **`motor_{fl,rl,fr,rr}_min_pwm` / `max_pwm`:** Minimum PWM floor where each wheel starts spinning reliably, and ceiling PWM.
- **`motor_{left,right}_trim` & `motor_{fl,rl,fr,rr}_trim`:** Additive PWM offset if the car pulls left/right while driving straight.
- **`motor_*_start_delay_ms`:** Hold faster-starting motors briefly at `0` PWM on `stop → run` so all four wheels break away together.
- **`motor_*_stop_delay_ms`:** Cut high-inertia gearboxes early on `run → stop` so all wheels settle together.

---

## Stage 4 — Motion & Turn Tuning

- `speed_mps`: Forward cruise speed (`m/s`). Lower speeds give cleaner ultrasonic readings on tight turns.
- `turn_kp`, `turn_max_vel`, `turn_creep_zone`, `turn_creep_vel`, `turn_stable_ticks`: Controls 90° in-place turns and heading hold while driving straight.
- `find_space_overshoot_m`: Extra forward distance after a side sensor detects an opening so the rear bumper clears the corner before turning (default ~`0.13 m` for a `0.30 m` car).

---

## Stage 5 — Drift Compensation Layers

Once basic straight runs and 90° turns are repeatable:

1. **Corner-Align (`corner_align_enable`, `corner_align_wall_conv_m`):** Squares the car at boot when starting near a corner. Ensure `corner_align_wall_conv_m` matches between mapping and navigation.
2. **Wall-Snap (`wall_snap_enable`, `wall_snap_k`, `wall_snap_front`):** Gently corrects cross-track and front drift against detected walls.
3. **Hard Heading Squaring (`wall_snap_hard_mode`, `wall_snap_hard_k`):** Fits wall slope across side sensor samples to correct gradual gyro heading drift.
4. **Slip Feed-Forward (`slip_ff_enable`, `slip_ff_k`):** Compensates systematic lateral drift in open rooms.

---

## Related Documentation

- [Configuration Reference](config-reference.md) — Full list of all `ultra_config_t` fields, defaults & FSM effects
- [Application Note & API Reference](api-reference.md) — Using `ultra_apply_config()` for live tuning
- [ESP32 Hardware Guide (`esp32_4wd_v1`)](../vehicles/esp32_4wd_v1/README.md) — Reference car BOM, GPIO pins, IMU orientation & Web Console
- [Back to Main README](../README.md)
