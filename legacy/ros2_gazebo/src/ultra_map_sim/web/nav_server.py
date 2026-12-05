#!/usr/bin/env python3
"""
nav_server.py — Lightweight HTTP server for Ultra Nav dashboard.
No ROS dependency. Communicates with ultra_nav_node and ultra_mapper_node
via JSON files.

Usage: python3 nav_server.py [--port 8080] [--data-dir /path/to/nav/data]

Endpoints:
  GET  /                → serves nav_dashboard.html
  GET  /status          → returns nav_status.json (nav node status)
  GET  /mapper-status   → returns mapper_status.json (mapper node status)
  POST /command         → writes nav_command.json (nav commands)
  POST /mapper-command  → writes mapper_command.json (mapper commands)
"""

import os
import sys
import json
import time
import argparse
from http.server import HTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse

# Defaults
DEFAULT_PORT = 8080
DEFAULT_DATA_DIR = os.getcwd()
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DASHBOARD_HTML = os.path.join(SCRIPT_DIR, "nav_dashboard.html")

# How many seconds since last write before we declare the ROS node dead
ROS_LIVENESS_TIMEOUT = 5.0


def inject_liveness(data: dict, timestamp_key: str = "timestamp") -> dict:
    """
    Given a parsed JSON dict that contains a unix timestamp field,
    inject 'ros_alive' and 'server_time' fields.
    ros_alive = True if the timestamp is within ROS_LIVENESS_TIMEOUT seconds.
    """
    now = time.time()
    data["server_time"] = now
    ts = data.get(timestamp_key)
    if ts is None:
        data["ros_alive"] = False
    else:
        data["ros_alive"] = (now - float(ts)) < ROS_LIVENESS_TIMEOUT
    return data


class NavRequestHandler(BaseHTTPRequestHandler):
    """Handle HTTP requests for the navigation dashboard."""

    data_dir = DEFAULT_DATA_DIR

    def do_GET(self):
        parsed = urlparse(self.path)
        path = parsed.path

        if path == "/" or path == "/index.html":
            self._serve_file(DASHBOARD_HTML, "text/html")

        elif path == "/status":
            self._serve_json_file("nav_status.json",
                default={
                    "state": "WAITING", "mode": "idle",
                    "car_x": -1, "car_y": -1, "map": [],
                    "path": [], "map_rows": 0, "map_cols": 0,
                    "timestamp": 0
                })

        elif path == "/mapper-status":
            self._serve_json_file("mapper_status.json",
                default={
                    "state": "IDLE", "active": False,
                    "direction": "RIGHT", "blocks_moved": 0,
                    "curr_x": 0, "curr_y": 0,
                    "map_size": 0, "free_cells": 0,
                    "wall_cells": 0, "unknown_cells": 0,
                    "front_dist": 0.0, "left_dist": 0.0, "right_dist": 0.0,
                    "yaw": 0.0, "map": [],
                    "timestamp": 0
                })

        else:
            self._send_response(404, "Not Found", "text/plain")

    def do_POST(self):
        parsed = urlparse(self.path)
        path = parsed.path

        if path == "/command":
            self._handle_command("nav_command.json")
        elif path == "/mapper-command":
            self._handle_command("mapper_command.json")
        else:
            self._send_response(404, "Not Found", "text/plain")

    def do_OPTIONS(self):
        """Handle CORS preflight."""
        self.send_response(200)
        self._add_cors_headers()
        self.end_headers()

    def _serve_json_file(self, filename: str, default: dict):
        """Read a JSON file, inject liveness info, and serve it."""
        status_file = os.path.join(self.data_dir, filename)
        try:
            if os.path.exists(status_file):
                with open(status_file, "r") as f:
                    data = json.load(f)
            else:
                data = default.copy()
            data = inject_liveness(data)
            self._send_response(200, json.dumps(data), "application/json")
        except Exception as e:
            self._send_response(500, json.dumps({"error": str(e)}), "application/json")

    def _handle_command(self, filename: str):
        content_length = int(self.headers.get("Content-Length", 0))
        body = self.rfile.read(content_length).decode("utf-8")
        try:
            cmd = json.loads(body)
            command_file = os.path.join(self.data_dir, filename)
            with open(command_file, "w") as f:
                json.dump(cmd, f)
            self._send_response(200, json.dumps({"status": "ok", "command": cmd}), "application/json")
        except json.JSONDecodeError as e:
            self._send_response(400, json.dumps({"error": "Invalid JSON: " + str(e)}), "application/json")
        except Exception as e:
            self._send_response(500, json.dumps({"error": str(e)}), "application/json")

    def _serve_file(self, filepath, content_type):
        if not os.path.exists(filepath):
            self._send_response(404, f"File not found: {filepath}", "text/plain")
            return
        with open(filepath, "r", encoding="utf-8") as f:
            content = f.read()
        self._send_response(200, content, content_type)

    def _send_response(self, code, body, content_type):
        try:
            encoded = body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(encoded)))
            self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
            self.send_header("Pragma", "no-cache")
            self.send_header("Expires", "0")
            self._add_cors_headers()
            self.end_headers()
            self.wfile.write(encoded)
        except (BrokenPipeError, ConnectionResetError):
            # Browser closed the connection before we finished writing
            # (e.g. page refresh, tab close). This is harmless — suppress it.
            pass

    def _add_cors_headers(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def log_message(self, format, *args):
        """Suppress default request logging for cleaner output."""
        pass


def main():
    parser = argparse.ArgumentParser(description="Ultra Nav Web Server")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT,
                        help=f"HTTP port (default: {DEFAULT_PORT})")
    parser.add_argument("--data-dir", type=str, default=DEFAULT_DATA_DIR,
                        help="Directory containing nav_status.json / mapper_status.json")
    args = parser.parse_args()

    NavRequestHandler.data_dir = args.data_dir

    server = HTTPServer(("0.0.0.0", args.port), NavRequestHandler)
    print(f"╔════════════════════════════════════════════════╗")
    print(f"║  Ultra Nav Dashboard                          ║")
    print(f"║  http://localhost:{args.port}                     ║")
    print(f"║  Data dir: {args.data_dir:<36s} ║")
    print(f"╚════════════════════════════════════════════════╝")

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down server...")
        server.shutdown()


if __name__ == "__main__":
    main()
