"""Local preview server for the GitHub Pages interactive demo.

Compiles pages/sim_engine.cpp + core/src/ultra_api.cpp with g++ and serves
pages/ + /assets/ + /api/* on http://localhost:8085/ so you can test the
exact GitHub Pages experience locally before committing or pushing.
"""
import http.server
import os
import subprocess
import threading
import urllib.parse

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PAGES_DIR = os.path.join(ROOT, "pages")
ASSETS_DIR = os.path.join(ROOT, "docs", "media")
BIN_PATH = os.path.join(ROOT, "build", "pages_sim.exe")


def build_sim_binary():
    os.makedirs(os.path.dirname(BIN_PATH), exist_ok=True)
    cmd = [
        "g++", "-std=c++17", "-O2",
        f"-I{os.path.join(ROOT, 'core', 'include')}",
        f"-I{os.path.join(ROOT, 'core', 'src')}",
        f"-I{os.path.join(ROOT, 'environments', 'host_sim')}",
        os.path.join(PAGES_DIR, "sim_engine.cpp"),
        os.path.join(ROOT, "core", "src", "ultra_api.cpp"),
        "-o", BIN_PATH,
    ]
    print("Compiling C++17 core simulator:", " ".join(cmd))
    subprocess.check_call(cmd)


class SimProc:
    def __init__(self):
        self.lock = threading.Lock()
        self.proc = subprocess.Popen(
            [BIN_PATH],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
        )

    def send(self, line: str) -> str:
        with self.lock:
            self.proc.stdin.write(line + "\n")
            self.proc.stdin.flush()
            return self.proc.stdout.readline().strip()


SIM = None


class Handler(http.server.SimpleHTTPRequestHandler):
    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path.startswith("/api/"):
            cmd_name = parsed.path[len("/api/"):]
            qs = urllib.parse.parse_qs(parsed.query)
            if cmd_name == "init":
                line = f"INIT {qs.get('world', ['u_shape'])[0]}"
            elif cmd_name == "map":
                line = "MAP"
            elif cmd_name == "nav":
                line = "NAV"
            elif cmd_name == "target":
                line = f"TARGET {qs.get('x', ['1'])[0]} {qs.get('y', ['1'])[0]}"
            elif cmd_name == "scan":
                line = "SCAN"
            elif cmd_name == "pause":
                line = "PAUSE"
            elif cmd_name == "resume":
                line = "RESUME"
            elif cmd_name == "obs":
                line = f"OBS {qs.get('x', ['1.0'])[0]} {qs.get('y', ['1.0'])[0]}"
            elif cmd_name == "step":
                line = f"STEP {qs.get('n', ['1'])[0]}"
            else:
                self.send_error(404)
                return
            out = SIM.send(line)
            body = out.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        super().do_GET()

    def do_POST(self):
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path == "/api/upload":
            clen = int(self.headers.get("Content-Length", "0"))
            if clen <= 0 or clen > 65536:
                self.send_error(400, "Invalid upload size")
                return
            raw = self.rfile.read(clen)
            out = SIM.send("UPLOAD_HEX " + raw.hex())
            body = out.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        self.send_error(404)

    def translate_path(self, path):
        clean = urllib.parse.urlparse(path).path
        if clean.startswith("/assets/"):
            rel = clean[len("/assets/"):].lstrip("/")
            return os.path.join(ASSETS_DIR, rel)
        rel = clean.lstrip("/") or "index.html"
        return os.path.join(PAGES_DIR, rel)

    def log_message(self, fmt, *args):
        pass


if __name__ == "__main__":
    build_sim_binary()
    SIM = SimProc()
    port = 8085
    server = http.server.ThreadingHTTPServer(("127.0.0.1", port), Handler)
    print(f"Serving Ultrasonic-SLAM live simulator at http://127.0.0.1:{port}/")
    server.serve_forever()
