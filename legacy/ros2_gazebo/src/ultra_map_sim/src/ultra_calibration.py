#!/usr/bin/env python3
"""
ultra_calibration.py — Arrow-key teleop + labeled sensor CSV logging.

Key behaviour
─────────────
 Hold ↑/↓       forward / backward
 Hold ←/→       rotate CCW / CW
 Space           explicit stop
 L               set / change scenario label
 Q / Ctrl-C     quit

Run AFTER launching Gazebo + robot:
  Terminal 1:  ros2 launch ultra_map_sim calib.launch.py
  Terminal 2:  python3 src/ultra_map_sim/src/ultra_calibration.py
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, Imu

import sys, os, tty, termios, threading, csv, time, select, math

# ──────────────────────────────────────────────────────────────────────────────
# Tunables
# ──────────────────────────────────────────────────────────────────────────────
LINEAR_SPEED  = 0.25          # m/s
ANGULAR_SPEED = 0.80          # rad/s
KEY_TIMEOUT   = 0.15          # seconds — auto-stop after key release
LOG_FILE      = os.path.join(os.getcwd(), "sensor_log.csv")
CSV_HEADERS   = ["timestamp", "scenario",
                 "front", "front_left", "front_right", "left", "right", "imu_yaw"]

ARROW_UP    = b"\x1b[A"
ARROW_DOWN  = b"\x1b[B"
ARROW_RIGHT = b"\x1b[C"
ARROW_LEFT  = b"\x1b[D"


# ──────────────────────────────────────────────────────────────────────────────
# Key reader (works reliably in raw mode)
# ──────────────────────────────────────────────────────────────────────────────
def read_key_bytes(fd, timeout=0.05):
    """
    Poll stdin for up to `timeout` seconds.
    Returns the raw bytes of the key pressed, or b'' on timeout.
    Uses os.read(fd) — bypasses Python buffering entirely.
    """
    ready, _, _ = select.select([fd], [], [], timeout)
    if not ready:
        return b""
    ch = os.read(fd, 1)
    if ch == b"\x1b":
        # Try to grab the rest of the CSI sequence
        r2, _, _ = select.select([fd], [], [], 0.02)
        if r2:
            rest = os.read(fd, 4)
            return ch + rest
    return ch


# ──────────────────────────────────────────────────────────────────────────────
# Terminal output helper (raw mode needs \r\n)
# ──────────────────────────────────────────────────────────────────────────────
def rprint(text=""):
    sys.stdout.write(text + "\r\n")

def clear_screen():
    sys.stdout.write("\033[2J\033[H")
    sys.stdout.flush()


# ──────────────────────────────────────────────────────────────────────────────
# ROS2 node
# ──────────────────────────────────────────────────────────────────────────────
class UltraCalibration(Node):
    def __init__(self):
        super().__init__("ultra_calibration")

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        for topic, name in [
            ("/us/front",       "front"),
            ("/us/front_left",  "front_left"),
            ("/us/front_right", "front_right"),
            ("/us/left",        "left"),
            ("/us/right",       "right"),
        ]:
            self.create_subscription(
                LaserScan, topic,
                lambda m, n=name: self._scan_cb(n, m), qos)

        self.create_subscription(Imu, "/imu", self._imu_cb, qos)

        # ── state ──────────────────────────────────────────────────────────────
        self._sensors = {k: 0.0 for k in
                         ["front", "front_left", "front_right", "left", "right"]}
        self._yaw          = 0.0
        self._scenario     = "default"
        self._rows_logged  = 0
        self._lock         = threading.Lock()

        # Key-timeout tracking
        self._last_key_time = 0.0
        self._moving        = False
        self._lin           = 0.0
        self._ang           = 0.0

        # ── CSV ────────────────────────────────────────────────────────────────
        write_header = not os.path.exists(LOG_FILE)
        self._csv_file   = open(LOG_FILE, "a", newline="")
        self._csv_writer = csv.DictWriter(self._csv_file, fieldnames=CSV_HEADERS)
        if write_header:
            self._csv_writer.writeheader()
            self._csv_file.flush()

        # 20 Hz: log sensor data + watchdog for key release
        self.create_timer(0.05, self._timer_tick)

    # ── Sensor callbacks ───────────────────────────────────────────────────────
    def _scan_cb(self, name, msg):
        vals = [r for r in msg.ranges if 0.02 < r < 1e6 and r == r]
        with self._lock:
            self._sensors[name] = sorted(vals)[len(vals)//2] if vals else 0.0

    def _imu_cb(self, msg):
        q = msg.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        with self._lock:
            self._yaw = math.atan2(siny, cosy)

    # ── Timer: CSV log + key-release watchdog ─────────────────────────────────
    def _timer_tick(self):
        now = time.time()

        # Watchdog: stop if key held longer than KEY_TIMEOUT ago
        with self._lock:
            if self._moving and (now - self._last_key_time) > KEY_TIMEOUT:
                self._moving = False
                self._lin    = 0.0
                self._ang    = 0.0
                self._publish(0.0, 0.0)

        # CSV row
        with self._lock:
            row = {
                "timestamp":   f"{now:.3f}",
                "scenario":    self._scenario,
                "front":       f"{self._sensors['front']:.4f}",
                "front_left":  f"{self._sensors['front_left']:.4f}",
                "front_right": f"{self._sensors['front_right']:.4f}",
                "left":        f"{self._sensors['left']:.4f}",
                "right":       f"{self._sensors['right']:.4f}",
                "imu_yaw":     f"{self._yaw:.4f}",
            }
        self._csv_writer.writerow(row)
        self._csv_file.flush()
        self._rows_logged += 1

    # ── Motion ─────────────────────────────────────────────────────────────────
    def _publish(self, lin, ang):
        msg = Twist()
        msg.linear.x  = lin
        msg.angular.z = ang
        self._cmd_pub.publish(msg)

    def drive(self, lin, ang):
        """Call on each keypress. Refreshes the key-timeout window."""
        with self._lock:
            self._last_key_time = time.time()
            self._moving        = True
            self._lin           = lin
            self._ang           = ang
        self._publish(lin, ang)

    def stop(self):
        """Explicit stop."""
        with self._lock:
            self._moving = False
            self._lin    = 0.0
            self._ang    = 0.0
        self._publish(0.0, 0.0)

    # ── Scenario label ─────────────────────────────────────────────────────────
    def set_scenario(self, name):
        with self._lock:
            self._scenario = name

    def current_scenario(self):
        with self._lock:
            return self._scenario

    def snapshot(self):
        with self._lock:
            return dict(self._sensors), self._yaw, self._moving

    def rows_logged(self):
        return self._rows_logged

    def cleanup(self):
        self.stop()
        self._csv_file.close()


# ──────────────────────────────────────────────────────────────────────────────
# Display
# ──────────────────────────────────────────────────────────────────────────────
def render(node):
    sensors, yaw, moving = node.snapshot()
    yaw_deg = math.degrees(yaw)
    status  = "\u25b6 MOVING " if moving else "\u25a0 STOPPED"

    clear_screen()
    rprint("╔══════════════════════════════════════════╗")
    rprint("║        ULTRA CALIBRATION SUITE           ║")
    rprint("╠══════════════════════════════════════════╣")
    rprint(f"║  Scenario : {node.current_scenario():<29}║")
    rprint(f"║  Status   : {status:<29}║")
    rprint("╠══════════════════════════════════════════╣")
    rprint(f"║  FRONT      : {sensors['front']:>8.3f} m                ║")
    rprint(f"║  FRONT_LEFT : {sensors['front_left']:>8.3f} m                ║")
    rprint(f"║  FRONT_RIGHT: {sensors['front_right']:>8.3f} m                ║")
    rprint(f"║  LEFT       : {sensors['left']:>8.3f} m                ║")
    rprint(f"║  RIGHT      : {sensors['right']:>8.3f} m                ║")
    rprint(f"║  YAW  {yaw:>+8.4f} rad  ({yaw_deg:>+7.2f} deg)       ║")
    rprint("╠══════════════════════════════════════════╣")
    rprint(f"║  Rows logged : {node.rows_logged():<26}║")
    rprint(f"║  Log        : {os.path.basename(LOG_FILE):<27}║")
    rprint("╠══════════════════════════════════════════╣")
    rprint("║  Hold ↑/↓  fwd/back   Hold ←/→  rotate  ║")
    rprint("║  SPACE stop   L label   Q quit           ║")
    rprint("╚══════════════════════════════════════════╝")
    sys.stdout.flush()


# ──────────────────────────────────────────────────────────────────────────────
# Label prompt (temporarily restores echo)
# ──────────────────────────────────────────────────────────────────────────────
def prompt_label(fd, old_settings):
    termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    sys.stdout.write("\r\nEnter scenario label: ")
    sys.stdout.flush()
    label = ""
    try:
        label = input().strip()
    except Exception:
        pass
    finally:
        tty.setraw(fd)
    return label or None


# ──────────────────────────────────────────────────────────────────────────────
# Main
# ──────────────────────────────────────────────────────────────────────────────
def main():
    rclpy.init()
    node = UltraCalibration()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    tty.setraw(fd)

    last_render = 0.0

    try:
        while True:
            now = time.time()
            if now - last_render >= 0.10:
                render(node)
                last_render = now

            key = read_key_bytes(fd)   # blocks ≤ 50 ms; returns b'' on timeout

            if   key == ARROW_UP:    node.drive( LINEAR_SPEED,  0.0)
            elif key == ARROW_DOWN:  node.drive(-LINEAR_SPEED,  0.0)
            elif key == ARROW_LEFT:  node.drive( 0.0,  ANGULAR_SPEED)
            elif key == ARROW_RIGHT: node.drive( 0.0, -ANGULAR_SPEED)
            elif key == b" ":        node.stop()
            elif key.lower() == b"l":
                label = prompt_label(fd, old_settings)
                if label:
                    node.set_scenario(label)
            elif key in (b"q", b"Q", b"\x03"):
                break

    finally:
        node.stop()
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        clear_screen()
        sys.stdout.write(f"\nCalibration ended. {node.rows_logged()} rows → {LOG_FILE}\n")
        node.cleanup()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
