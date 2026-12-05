#!/usr/bin/env python3
"""
mock_server.py — Development mock server for the Ultrasonic-SLAM real-car dashboard.
Streams realistic status/log/map_delta/event messages over WebSocket and serves
HTTP endpoints mirroring the ESP32 web layer (docs/14 §4–§5).

Usage:
    python web/mock_server.py [--host 0.0.0.0] [--port 8080]
    Then open http://localhost:8080 in your browser.

Requirements:
    pip install websockets aiohttp
"""
import asyncio
import json
import math
import os
import random
import struct
import sys
import time
import argparse
import uuid
from pathlib import Path

# ── Try to import deps ──────────────────────────────────────────────────────
try:
    import websockets
    from websockets.exceptions import ConnectionClosed
    from aiohttp import web
except ImportError:
    print("ERROR: Missing dependencies. Install with:")
    print("  pip install websockets aiohttp")
    sys.exit(1)

# ── Server config ────────────────────────────────────────────────────────────
WEB_DIR   = Path(__file__).parent / '..' / 'embedded' / 'data'
WS_PORT   = 8765
HTTP_PORT = 8080
TICK_HZ   = 10      # status push rate
TICK_MS   = 1.0 / TICK_HZ

# ── Simulated car state ──────────────────────────────────────────────────────
class CarState:
    def __init__(self):
        self.mode        = 'idle'       # idle|map_offline|map_hybrid|nav
        self.state_name  = 'IDLE'
        self.estopped    = False
        self.controller_id = None

        # Pose
        self.cell_x      = 5
        self.cell_y      = 5
        self.heading_deg = 90.0
        self.heading_rad = math.pi / 2

        # Sensors (metres)
        self.us = {'front':0.83,'front_left':1.20,'front_right':0.41,'left':0.18,'right':2.50}

        # Odometry
        self.yaw_rad  = math.pi / 2
        self.yaw_deg  = 90.0
        self.odom_m   = 0.0
        self.enc_ticks = {'left':0,'right':0}
        self.cmd_lin   = 0.0
        self.cmd_ang   = 0.0

        # Map
        self.map_w = 20
        self.map_h = 20
        self.blocks_mapped = 0
        self.map_full = False
        self.flush_in_flight = False

        # Nav
        self.nav_active    = False
        self.nav_target    = None
        self.nav_coverage  = False
        self.nav_path_len  = 0
        self.nav_arrived   = False
        self.nav_replanning= False

        # Grid (flat list, 0=unknown 1=free 2=wall)
        self.grid = [0] * (self.map_w * self.map_h)
        self._seed_grid()

        self._tick = 0
        self._mapping = False
        self._flush_timer = 0

    def _seed_grid(self):
        """Create a simple demo maze-like map."""
        w, h = self.map_w, self.map_h
        for y in range(h):
            for x in range(w):
                if x == 0 or y == 0 or x == w-1 or y == h-1:
                    self.grid[y*w+x] = 2  # border walls
                elif (x % 6 == 0 and y > 2 and y < h-3):
                    self.grid[y*w+x] = 2  # vertical walls with gaps
                else:
                    self.grid[y*w+x] = 1  # free

        # Mark start area as known free
        for y in range(3,8):
            for x in range(3,10):
                self.grid[y*w+x] = 1

    def tick(self):
        """Advance simulated physics one tick."""
        self._tick += 1
        t = self._tick * TICK_MS

        # Simulate slow cell drift
        if self._mapping and not self.estopped:
            if self._tick % 5 == 0:
                self.odom_m += 0.015
                self.enc_ticks['left']  += 12
                self.enc_ticks['right'] += 11
                if self._tick % 40 == 0:
                    self.cell_x = max(1, min(self.map_w-2, self.cell_x + random.choice([-1,0,1])))
                    self.cell_y = max(1, min(self.map_h-2, self.cell_y + random.choice([-1,0,1])))
                    self.blocks_mapped = min(self.map_w*self.map_h-4, self.blocks_mapped + 1)
                    self.state_name = random.choice(['MOVE_FORWARD','FIND_SPACE','CORNER_ALIGN','WALL_SNAP'])
            # Sensors jitter
            for s in self.us:
                v = self.us[s]
                if 0.05 < v < 9.0:
                    self.us[s] = max(0.05, min(9.9, v + random.gauss(0, 0.01)))

            # Heading drift
            self.heading_deg = (self.heading_deg + random.gauss(0, 0.05)) % 360
            self.heading_rad = math.radians(self.heading_deg)
            self.yaw_deg = self.heading_deg
            self.yaw_rad = self.heading_rad

            # Hybrid flush simulation
            if self.mode == 'map_hybrid':
                self._flush_timer += 1
                if self._flush_timer >= 100:   # every 10s
                    self._flush_timer = 0
                    return 'hybrid_flush'

        return None

    def to_status(self):
        return {
            'type': 'status',
            'ts': time.time(),
            'mode': self.mode,
            'state': self.state_name,
            'estopped': self.estopped,
            'controller_id': self.controller_id,
            'pose': {
                'cell_x': self.cell_x,
                'cell_y': self.cell_y,
                'heading_deg': round(self.heading_deg, 2),
                'heading_rad': round(self.heading_rad, 4),
            },
            'telemetry': {
                'us': {k: round(v,3) for k,v in self.us.items()},
                'yaw_rad': round(self.yaw_rad, 4),
                'yaw_deg': round(self.yaw_deg, 2),
                'odom_m':  round(self.odom_m, 4),
                'enc_ticks': self.enc_ticks.copy(),
                'cmd': {'lin': round(self.cmd_lin,3), 'ang': round(self.cmd_ang,3)},
                'margins': {
                    'min_safe_front': 0.20,
                    'min_safe_side':  0.10,
                    'brake': 0.05,
                    'coast': 0.04,
                }
            },
            'map': {
                'w': self.map_w, 'h': self.map_h,
                'blocks_mapped': self.blocks_mapped,
                'full': self.map_full,
                'flush_in_flight': self.flush_in_flight,
            },
            'nav': {
                'active':     self.nav_active,
                'target':     self.nav_target,
                'coverage':   self.nav_coverage,
                'path_len':   self.nav_path_len,
                'arrived':    self.nav_arrived,
                'replanning': self.nav_replanning,
            },
            'links': {'wifi_dbm': -58, 'free_heap': 142000},
        }

    def map_snapshot_json(self):
        return {
            'w': self.map_w,
            'h': self.map_h,
            'cells': self.grid,   # flat array
        }

    def map_delta_for_cell(self, x, y):
        v = self.grid[y * self.map_w + x]
        return {'type':'map_delta','w':self.map_w,'h':self.map_h,'cells':[{'x':x,'y':y,'v':v}]}


# ── Global state ─────────────────────────────────────────────────────────────
car = CarState()
connected_clients = {}   # client_id -> ws

DEFAULT_CONFIG = {
    'car_width_m': 0.18,
    'car_length_m': 0.22,
    'wheel_base_m': 0.155,
    'oneblock_dist_m': 0.30,
    'metres_per_tick': 0.00188,
    'encoder_ticks_per_rev': 840,
    'distance_per_rev_m': 0.1979,
    'corner_align_front_mount_m': 0.11,
    'wall_snap_side_mount_m': 0.0,
    'corner_detect_m': 0.12,
    'corner_align_enable': True,
    'corner_align_wall_conv_m': 0.15,
    'corner_align_settle_ticks': 6,
    'wall_snap_enable': True,
    'wall_snap_k': 0.25,
    'wall_snap_min_m': 0.06,
    'wall_snap_max_m': 0.35,
    'wall_snap_gate_m': 0.08,
    'wall_snap_max_corr_cells': 0.35,
    'wall_snap_front': True,
    'slip_ff_enable': True,
    'slip_ff_k': 0.55,
    'slip_ewma_alpha': 0.12,
    'slip_min_samples': 8,
    'slip_max_per_m': 0.25,
    'slip_skip_after_turn': 3,
    'slip_ff_max_corr_cells': 0.25,
    'turn_skid_comp_cw_m': 0.0,
    'turn_skid_comp_ccw_m': 0.0,
    'lock_perp_axis': True,
    'lock_perp_monitor_enable': True,
    'lock_perp_budget_m': 0.045,
    'speed_mps': 0.30,
    'turn_kp': 3.5,
    'turn_max_vel': 2.8,
    'turn_creep_zone': 15.0,
    'turn_creep_vel': 0.6,
    'turn_stable_ticks': 3,
    'yaw_tolerance': 0.045,
    'heading_correction_kp': 1.2,
    'heading_max_correction': 1.0,
    'use_proportional_turn': True,
    'pose_anchored_blocks': True,
    'realign_yaw_threshold_deg': 8.0,
    'reaim_yaw_threshold': 0.18,
    'reaim_lookahead_cells': 2,
    'min_safe_dist': 0.12,
    'min_safe_dist_side': 0.10,
    'min_safe_dist_front': 0.20,
    'iterable_dist': 0.35,
    'iterable_dist_find_space': 0.30,
    'side_confirm_ticks': 3,
    'reentry_hysteresis': 0.05,
    'overshoot_tolerance': 0.06,
    'overshoot_ignore_ratio': 0.25,
    'forward_brake_margin_m': 0.05,
    'reverse_brake_margin_m': 0.04,
    'wall_near_dist': 0.20,
    'turn_front_margin': 0.25,
    'free_max_side_dist': 0.55,
    'parallel_extra_margin': 0.02,
    'corner_front_block_max': 0.18,
    'motor_left_trim': 0.0,
    'motor_right_trim': 0.0,
    'imu_gyro_bias_radps': 0.0,
    'map_size': 20,
    'initial_mapsize': 20,
    'explore_unknown_enabled': True,
    'explore_pose_anchored': False,
    'explore_turn_penalty': 5,
    'nav_inflate_cost': 3.0,
    'nav_inflate_no_diag': False,
    'turn_penalty': 4.0,
    'noise_tolerance_blocks': 1,
}

current_config = DEFAULT_CONFIG.copy()

LOG_TEMPLATES = [
    ('info',  'MAIN',       'tick {n}'),
    ('state', 'FIND_SPACE', 'entering FIND_SPACE, front={f:.2f} left={l:.2f}'),
    ('info',  'WALL_SNAP',  'snap correction +{d:.4f} m cross-track'),
    ('warn',  'SENSOR',     'front ultrasonic clipped at {f:.2f} m'),
    ('state', 'MOVE_FWD',   'block complete, odom={o:.3f} m'),
    ('info',  'SLIP_FF',    'slip estimate {s:.4f} cells/m'),
    ('state', 'CORNER',     'corner align settled in {t} ticks'),
    ('info',  'ENCODER',    'L={el} R={er} ticks'),
    ('warn',  'HEADING',    'yaw drift {dy:.2f} deg, realigning'),
    ('state', 'NAV',        'path planned {p} cells to target'),
]

# ── WebSocket handler ────────────────────────────────────────────────────────
async def ws_handler(websocket, path='/ws'):
    client_id = None
    print(f"[WS] Client connected: {websocket.remote_address}")
    try:
        async for raw in websocket:
            try:
                msg = json.loads(raw)
            except Exception:
                continue
            mtype = msg.get('type', '')

            if mtype == 'hello':
                client_id = msg.get('client_id', str(uuid.uuid4()))
                connected_clients[client_id] = websocket
                # Send initial ack
                await websocket.send(json.dumps({'type':'ack','ref':'hello','ok':True,'msg':''}))
                print(f"[WS] hello from {client_id[:8]}…")

            elif mtype == 'take_control':
                car.controller_id = client_id
                await websocket.send(json.dumps({'type':'ack','ref':'take_control','ok':True,'msg':''}))
                print(f"[WS] {client_id[:8]} took control")

            elif mtype == 'release_control':
                if car.controller_id == client_id:
                    car.controller_id = None
                await websocket.send(json.dumps({'type':'ack','ref':'release_control','ok':True,'msg':''}))

            elif mtype == 'estop':
                car.estopped = True
                car._mapping = False
                car.cmd_lin = 0; car.cmd_ang = 0
                car.state_name = 'STOPPED'
                await _broadcast({'type':'event','kind':'estop_latched','msg':'E-stop engaged'})
                await websocket.send(json.dumps({'type':'ack','ref':'estop','ok':True,'msg':''}))
                print("[WS] ESTOP ENGAGED")

            elif mtype == 'clear_estop':
                if car.controller_id == client_id:
                    car.estopped = False
                    car.state_name = 'IDLE'
                    await websocket.send(json.dumps({'type':'ack','ref':'clear_estop','ok':True,'msg':''}))
                else:
                    await websocket.send(json.dumps({'type':'ack','ref':'clear_estop','ok':False,'msg':'Not controller'}))

            elif mtype == 'set_mode':
                if car.controller_id != client_id:
                    await websocket.send(json.dumps({'type':'ack','ref':'set_mode','ok':False,'msg':'Not controller'}))
                else:
                    mode = msg.get('mode','idle')
                    car.mode = mode
                    car.state_name = 'IDLE'
                    car._mapping = False
                    await websocket.send(json.dumps({'type':'ack','ref':'set_mode','ok':True,'msg':''}))
                    print(f"[WS] mode → {mode}")

            elif mtype == 'calib_cmd':
                if car.controller_id != client_id:
                    await websocket.send(json.dumps({'type':'ack','ref':'calib_cmd','ok':False,'msg':'Not controller'}))
                elif car.mode != 'idle':
                    await websocket.send(json.dumps({'type':'ack','ref':'calib_cmd','ok':False,'msg':'Not in idle mode'}))
                else:
                    cmd = msg.get('cmd','')
                    car.state_name = 'MOVE_FORWARD' if 'move' in cmd else 'TURNING'
                    await websocket.send(json.dumps({'type':'ack','ref':'calib_cmd','ok':True,'msg':''}))
                    # Simulate primitive completing after 2s
                    asyncio.create_task(_sim_primitive(websocket, cmd))

            elif mtype == 'jog':
                car.cmd_lin = msg.get('lin', 0.0)
                car.cmd_ang = msg.get('ang', 0.0)
                await websocket.send(json.dumps({'type':'ack','ref':'jog','ok':True,'msg':''}))

            elif mtype == 'config_apply':
                cfg = msg.get('config', {})
                current_config.update(cfg)
                await websocket.send(json.dumps({'type':'ack','ref':'config_apply','ok':True,'msg':''}))

            elif mtype == 'config_get':
                await websocket.send(json.dumps({'type':'config','config': current_config}))

            elif mtype in ('map_start','map_stop'):
                if car.controller_id != client_id:
                    await websocket.send(json.dumps({'type':'ack','ref':mtype,'ok':False,'msg':'Not controller'}))
                else:
                    car._mapping = (mtype == 'map_start')
                    if car._mapping:
                        car.state_name = 'MOVE_FORWARD'
                    else:
                        car.state_name = 'STOPPED'
                    await websocket.send(json.dumps({'type':'ack','ref':mtype,'ok':True,'msg':''}))

            elif mtype in ('nav_start','nav_stop'):
                if car.controller_id != client_id:
                    await websocket.send(json.dumps({'type':'ack','ref':mtype,'ok':False,'msg':'Not controller'}))
                else:
                    car.nav_active = (mtype == 'nav_start')
                    car.state_name = 'NAV_MOVE' if car.nav_active else 'STOPPED'
                    await websocket.send(json.dumps({'type':'ack','ref':mtype,'ok':True,'msg':''}))

            elif mtype == 'nav_set_start':
                car.cell_x = msg.get('x', car.cell_x)
                car.cell_y = msg.get('y', car.cell_y)
                await websocket.send(json.dumps({'type':'ack','ref':'nav_set_start','ok':True,'msg':''}))

            elif mtype == 'nav_set_target':
                car.nav_target = {'x': msg.get('x'), 'y': msg.get('y')}
                car.nav_path_len = random.randint(5, 20)
                await websocket.send(json.dumps({'type':'ack','ref':'nav_set_target','ok':True,'msg':''}))

            elif mtype == 'nav_coverage':
                car.nav_coverage = msg.get('enable', False)
                await websocket.send(json.dumps({'type':'ack','ref':'nav_coverage','ok':True,'msg':''}))

            elif mtype == 'log_filter':
                await websocket.send(json.dumps({'type':'ack','ref':'log_filter','ok':True,'msg':''}))

    except ConnectionClosed:
        pass
    finally:
        if client_id:
            connected_clients.pop(client_id, None)
            if car.controller_id == client_id:
                # Auto-release after >10s (simulated instantly here)
                car.controller_id = None
        print(f"[WS] Client disconnected")

async def _sim_primitive(ws, cmd):
    await asyncio.sleep(2.0)
    if 'move' in cmd:
        car.odom_m += 0.30 + random.gauss(0, 0.01)
        car.enc_ticks['left']  += 160 + random.randint(-5,5)
        car.enc_ticks['right'] += 160 + random.randint(-5,5)
    elif 'turn' in cmd:
        delta = 90.0 if 'cw' in cmd else -90.0
        car.heading_deg = (car.heading_deg + delta) % 360
        car.heading_rad = math.radians(car.heading_deg)
        car.yaw_deg = car.heading_deg
        car.yaw_rad = car.heading_rad
    car.state_name = 'STOPPED'

async def _broadcast(msg):
    dead = []
    for cid, ws in connected_clients.items():
        try:
            await ws.send(json.dumps(msg))
        except Exception:
            dead.append(cid)
    for cid in dead:
        connected_clients.pop(cid, None)

# ── Background tasks ─────────────────────────────────────────────────────────
async def status_broadcaster():
    """Push status at TICK_HZ to all connected clients."""
    while True:
        await asyncio.sleep(TICK_MS)
        if not connected_clients:
            continue
        event = car.tick()
        status = car.to_status()
        await _broadcast(status)

        # Emit log every ~2s
        if car._tick % (TICK_HZ * 2) == 0:
            tmpl = random.choice(LOG_TEMPLATES)
            msg = tmpl[2].format(
                n=car._tick, f=car.us['front'], l=car.us['left'],
                d=random.uniform(-0.01,0.01), o=car.odom_m,
                s=random.uniform(-0.005,0.005), t=random.randint(3,8),
                el=car.enc_ticks['left'], er=car.enc_ticks['right'],
                dy=random.uniform(-3,3), p=car.nav_path_len
            )
            await _broadcast({'type':'log','ts':time.time(),'level':tmpl[0],'tag':tmpl[1],'msg':msg})

        # Emit map_delta occasionally when mapping
        if car._mapping and car._tick % 5 == 0 and car.blocks_mapped > 0:
            x = random.randint(1, car.map_w-2)
            y = random.randint(1, car.map_h-2)
            v = random.choice([1,1,1,2])   # mostly free, occasional wall
            car.grid[y * car.map_w + x] = v
            await _broadcast({
                'type':'map_delta', 'w':car.map_w, 'h':car.map_h,
                'cells':[{'x':x,'y':y,'v':v}]
            })

        # Hybrid flush event
        if event == 'hybrid_flush':
            await _broadcast({'type':'event','kind':'hybrid_flush','msg':f'chunk flushed, arena cleared'})

# ── HTTP handlers ─────────────────────────────────────────────────────────────
async def http_index(request):
    index_path = WEB_DIR / 'index.html'
    if index_path.exists():
        return web.FileResponse(index_path)
    return web.Response(text='<h1>Dashboard not found — build index.html first.</h1>', content_type='text/html')

async def http_map_txt(request):
    """Return ASCII ?/./# map."""
    w, h = car.map_w, car.map_h
    lines = []
    for y in range(h):
        row = ''
        for x in range(w):
            v = car.grid[y*w+x]
            row += ('#' if v==2 else '.' if v==1 else '?')
        lines.append(row)
    return web.Response(text='\n'.join(lines), content_type='text/plain',
                        headers={'Content-Disposition':'attachment; filename="map.txt"'})

async def http_map_json(request):
    return web.json_response(car.map_snapshot_json())

async def http_map_upload(request):
    data = await request.read()
    text = data.decode('utf-8', errors='replace')
    valid_chars = set('?.#\r\n ')
    if not all(c in valid_chars for c in text):
        return web.json_response({'ok':False,'msg':'Invalid ?/./# map'}, status=400)
    # Parse and load grid
    lines = [l for l in text.replace('\r','').split('\n') if l.strip()]
    if lines:
        h = len(lines)
        w = max(len(l) for l in lines)
        car.map_w = w; car.map_h = h
        car.grid = [0] * (w*h)
        for y,line in enumerate(lines):
            for x,c in enumerate(line):
                if c == '#': car.grid[y*w+x] = 2
                elif c == '.': car.grid[y*w+x] = 1
    return web.json_response({'ok':True,'msg':''})

async def http_config_json(request):
    return web.json_response(current_config)

async def http_config_import(request):
    data = await request.read()
    try:
        cfg = json.loads(data)
        current_config.update(cfg)
        return web.json_response({'ok':True,'msg':''})
    except Exception as e:
        return web.json_response({'ok':False,'msg':str(e)}, status=400)

async def http_config_export(request):
    # Return JSON with both the config and a C initializer comment
    c_lines = ['ultra_config_t cfg = {']
    for k,v in current_config.items():
        if isinstance(v, bool):
            c_lines.append(f'    .{k} = {"true" if v else "false"},')
        elif isinstance(v, int):
            c_lines.append(f'    .{k} = {v},')
        else:
            c_lines.append(f'    .{k} = {v:.6g}f,')
    c_lines.append('};')
    payload = {
        'config': current_config,
        'c_initializer': '\n'.join(c_lines),
    }
    headers = {'Content-Disposition': 'attachment; filename="ultra_config.json"'}
    return web.Response(text=json.dumps(payload, indent=2), content_type='application/json', headers=headers)

async def http_log_download(request):
    # Return a synthetic log
    lines = [f"[{time.strftime('%H:%M:%S')}] INFO  [MOCK] Mock server log\n"]
    for i in range(50):
        lines.append(f"[00:00:{i:02d}.000] INFO  [SIM] tick {i}\n")
    return web.Response(text=''.join(lines), content_type='text/plain',
                        headers={'Content-Disposition':'attachment; filename="ultra_debug.log"'})

async def http_estop(request):
    car.estopped = True
    car._mapping = False
    car.cmd_lin = 0; car.cmd_ang = 0
    car.state_name = 'STOPPED'
    await _broadcast({'type':'event','kind':'estop_latched','msg':'HTTP E-stop'})
    return web.json_response({'ok':True,'msg':'E-stop latched'})

async def http_static(request):
    """Serve any file from the web directory."""
    filename = request.match_info.get('filename', 'index.html')
    filepath = WEB_DIR / filename
    if filepath.exists() and filepath.is_file():
        return web.FileResponse(filepath)
    return web.Response(status=404, text='Not found')

# ── Main ─────────────────────────────────────────────────────────────────────
async def main(host, http_port, ws_port):
    # HTTP app
    app = web.Application()
    app.router.add_get('/',                http_index)
    app.router.add_get('/map.txt',         http_map_txt)
    app.router.add_get('/map.json',        http_map_json)
    app.router.add_post('/map/upload',     http_map_upload)
    app.router.add_get('/config.json',     http_config_json)
    app.router.add_post('/config/import',  http_config_import)
    app.router.add_get('/config/export',   http_config_export)
    app.router.add_get('/log/download',    http_log_download)
    app.router.add_post('/estop',          http_estop)
    app.router.add_get('/{filename}',      http_static)   # serve style.css, app.js etc.

    runner = web.AppRunner(app)
    await runner.setup()
    site = web.TCPSite(runner, host, http_port)
    await site.start()
    print(f"[HTTP] Serving on http://{host}:{http_port}/")
    print(f"       Assets from: {WEB_DIR.resolve()}")

    # WebSocket server
    ws_server = await websockets.serve(ws_handler, host, ws_port)
    print(f"[WS]  Listening on ws://{host}:{ws_port}/ws")
    print()
    print("Open your browser at:  http://localhost:8080")
    print("WebSocket URL:         ws://localhost:8765/ws")
    print("Press Ctrl+C to stop.")
    print()

    # Start background task
    asyncio.create_task(status_broadcaster())

    await asyncio.gather(ws_server.wait_closed())

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Ultrasonic-SLAM mock server')
    parser.add_argument('--host', default='0.0.0.0', help='Bind host')
    parser.add_argument('--http-port', type=int, default=HTTP_PORT)
    parser.add_argument('--ws-port',   type=int, default=WS_PORT)
    args = parser.parse_args()
    try:
        asyncio.run(main(args.host, args.http_port, args.ws_port))
    except KeyboardInterrupt:
        print("\n[STOP] Server stopped.")
