(function () {
  "use strict";

  const worldCanvas = document.getElementById("world-canvas");
  const gridCanvas = document.getElementById("grid-canvas");
  const wctx = worldCanvas.getContext("2d");
  const gctx = gridCanvas.getContext("2d");

  const worldSelect = document.getElementById("world-select");
  const speedSelect = document.getElementById("speed-select");
  const btnMap = document.getElementById("btn-map");
  const btnNav = document.getElementById("btn-nav");
  const btnScan = document.getElementById("btn-scan");
  const btnPause = document.getElementById("btn-pause");
  const btnReset = document.getElementById("btn-reset");
  const btnModeGoal = document.getElementById("btn-mode-goal");
  const btnModeObs = document.getElementById("btn-mode-obs");
  const fileMapUpload = document.getElementById("file-map-upload");
  const gridPane = document.getElementById("grid-pane");
  const gridPaneSub = document.getElementById("grid-pane-sub");
  const btnDlMap = document.getElementById("btn-dl-map");
  const btnDlLog = document.getElementById("btn-dl-log");
  const runtimeBadge = document.getElementById("runtime-badge");
  const fsmBadge = document.getElementById("fsm-badge");
  const hintText = document.getElementById("hint-text");

  let backend = null; // "wasm" | "http"
  let wasmApi = null;
  let simState = null;
  let running = false;
  let paused = false;
  let clickMode = "goal"; // "goal" | "obs"
  let loopBusy = false;
  let logHistory = [];

  // Store canvas transforms for click coordinate mapping
  let worldXform = { ox: 20, oy: 20, scale: 100, xmin: 0, ymin: 0 };
  let gridXform = { ox: 20, oy: 20, cell: 12, minx: 0, miny: 0, vw: 14, vh: 12 };

  async function initBackend() {
    if (typeof window.UltraWasmModule === "function") {
      try {
        const mod = await window.UltraWasmModule();
        wasmApi = {
          init: (w) => { mod.ccall("sim_init", null, ["string"], [w]); return JSON.parse(mod.ccall("sim_get_state_json", "string", [], [])); },
          map: () => { mod.ccall("sim_start_map", null, [], []); return JSON.parse(mod.ccall("sim_get_state_json", "string", [], [])); },
          nav: () => { mod.ccall("sim_switch_to_nav", "number", [], []); return JSON.parse(mod.ccall("sim_get_state_json", "string", [], [])); },
          target: (x, y) => { mod.ccall("sim_nav_target", "number", ["number", "number"], [x, y]); return JSON.parse(mod.ccall("sim_get_state_json", "string", [], [])); },
          scan: () => { mod.ccall("sim_nav_scan", "number", [], []); return JSON.parse(mod.ccall("sim_get_state_json", "string", [], [])); },
          pause: () => { mod.ccall("sim_pause", null, [], []); return JSON.parse(mod.ccall("sim_get_state_json", "string", [], [])); },
          resume: () => { mod.ccall("sim_resume", null, [], []); return JSON.parse(mod.ccall("sim_get_state_json", "string", [], [])); },
          obs: (x, y) => { mod.ccall("sim_add_block", null, ["number", "number"], [x, y]); return JSON.parse(mod.ccall("sim_get_state_json", "string", [], [])); },
          step: (n) => { mod.ccall("sim_step", null, ["number"], [n]); return JSON.parse(mod.ccall("sim_get_state_json", "string", [], [])); },
          upload: (ascii) => { mod.ccall("sim_load_custom_map", "number", ["string"], [ascii]); return JSON.parse(mod.ccall("sim_get_state_json", "string", [], [])); },
        };
        backend = "wasm";
        runtimeBadge.textContent = "WASM C++17 Core Active";
        runtimeBadge.className = "pill pill-green";
        return;
      } catch (e) {
        console.warn("WASM init failed, trying HTTP local preview:", e);
      }
    }

    backend = "http";
    runtimeBadge.textContent = "Local C++17 Core Bridge";
    runtimeBadge.className = "pill pill-blue";
  }

  async function apiCall(cmd, params = {}) {
    if (backend === "wasm") {
      if (cmd === "init") return wasmApi.init(params.world);
      if (cmd === "map") return wasmApi.map();
      if (cmd === "nav") return wasmApi.nav();
      if (cmd === "target") return wasmApi.target(params.x, params.y);
      if (cmd === "scan") return wasmApi.scan();
      if (cmd === "pause") return wasmApi.pause();
      if (cmd === "resume") return wasmApi.resume();
      if (cmd === "obs") return wasmApi.obs(params.x, params.y);
      if (cmd === "step") return wasmApi.step(params.n || 1);
      if (cmd === "upload") return wasmApi.upload(params.ascii || "");
    }
    if (cmd === "upload") {
      const res = await fetch("/api/upload", { method: "POST", body: params.ascii || "" });
      return await res.json();
    }
    const q = new URLSearchParams(params).toString();
    const res = await fetch(`/api/${cmd}${q ? "?" + q : ""}`);
    return await res.json();
  }

  function renderWorld(st) {
    const W = worldCanvas.width, H = worldCanvas.height;
    wctx.clearRect(0, 0, W, H);

    const [xmin, ymin, xmax, ymax] = st.bounds;
    const pad = 24;
    const scale = Math.min((W - 2 * pad) / (xmax - xmin), (H - 2 * pad) / (ymax - ymin));
    const ox = (W - (xmax - xmin) * scale) / 2;
    const oy = (H - (ymax - ymin) * scale) / 2;
    worldXform = { ox, oy, scale, xmin, ymin };

    const toX = (wx) => ox + (wx - xmin) * scale;
    const toY = (wy) => oy + (wy - ymin) * scale;

    // Floor grid (0.30m aligned to ROS2 grid_origin)
    const [gx0, gy0] = st.grid_origin || [xmin, ymin];
    wctx.strokeStyle = "#162033";
    wctx.lineWidth = 1;
    for (let x = gx0; x <= xmax + 0.001; x += 0.30) {
      if (x >= xmin - 0.001) {
        wctx.beginPath(); wctx.moveTo(toX(x), toY(ymin)); wctx.lineTo(toX(x), toY(ymax)); wctx.stroke();
      }
    }
    for (let y = gy0; y <= ymax + 0.001; y += 0.30) {
      if (y >= ymin - 0.001) {
        wctx.beginPath(); wctx.moveTo(toX(xmin), toY(y)); wctx.lineTo(toX(xmax), toY(y)); wctx.stroke();
      }
    }

    // Walls
    wctx.fillStyle = "#334155";
    for (const [x0, y0, x1, y1] of st.rects) {
      wctx.fillRect(toX(x0), toY(y0), (x1 - x0) * scale, (y1 - y0) * scale);
    }

    // Dynamic obstacles
    wctx.fillStyle = "#d97706";
    for (const [x0, y0, x1, y1] of st.dyn) {
      wctx.fillRect(toX(x0), toY(y0), (x1 - x0) * scale, (y1 - y0) * scale);
    }

    // Goal marker on Physical Room (mirrors Occupancy Grid goal)
    if (st.mode === 3 && st.target && st.target[0] >= 0) {
      const [nox, noy] = st.nav_origin || st.grid_origin || [xmin, ymin];
      const tx = toX(nox + st.target[0] * 0.30);
      const ty = toY(noy + st.target[1] * 0.30);
      const cs = 0.30 * scale;
      wctx.fillStyle = "rgba(74, 222, 128, 0.22)";
      wctx.fillRect(tx + 2, ty + 2, cs - 4, cs - 4);
      wctx.strokeStyle = "#4ade80";
      wctx.lineWidth = 3;
      wctx.strokeRect(tx + 2, ty + 2, cs - 4, cs - 4);
      wctx.beginPath();
      wctx.arc(tx + cs * 0.5, ty + cs * 0.5, Math.max(3, cs * 0.14), 0, Math.PI * 2);
      wctx.fillStyle = "#4ade80";
      wctx.fill();
    }

    // Trail
    if (st.trail.length >= 2) {
      wctx.strokeStyle = "rgba(56, 189, 248, 0.7)";
      wctx.lineWidth = 2;
      wctx.beginPath();
      st.trail.forEach(([tx, ty], i) => {
        if (i === 0) wctx.moveTo(toX(tx), toY(ty));
        else wctx.lineTo(toX(tx), toY(ty));
      });
      wctx.stroke();
    }

    // 5 Ultrasonic beams from URDF mounts (ultra_robot.urdf.xacro)
    const mounts = [
      [0.15, 0.00, 0.0],
      [0.14, 0.08, Math.PI / 4],
      [0.14, -0.08, -Math.PI / 4],
      [-0.05, 0.11, Math.PI / 2],
      [-0.05, -0.11, -Math.PI / 2],
    ];
    const rx = toX(st.wx), ry = toY(st.wy);
    const cyaw = Math.cos(st.wyaw), syaw = Math.sin(st.wyaw);
    for (let i = 0; i < 5; i++) {
      const [mx, my, ma] = mounts[i];
      const oxm = st.wx + mx * cyaw - my * syaw;
      const oym = st.wy + mx * syaw + my * cyaw;
      const dist = Math.min(1.5, st.us[i]);
      const ang = st.wyaw + ma;
      const hx = oxm + dist * Math.cos(ang);
      const hy = oym + dist * Math.sin(ang);
      wctx.strokeStyle = st.us[i] < 0.28 ? "rgba(239,68,68,0.85)" : "rgba(34,197,94,0.65)";
      wctx.lineWidth = 2;
      wctx.beginPath();
      wctx.moveTo(toX(oxm), toY(oym));
      wctx.lineTo(toX(hx), toY(hy));
      wctx.stroke();
    }

    // Robot body (0.28m square footprint)
    const rrad = 0.13 * scale;
    wctx.save();
    wctx.translate(rx, ry);
    wctx.rotate(st.wyaw);
    wctx.fillStyle = "#38bdf8";
    wctx.strokeStyle = "#ffffff";
    wctx.lineWidth = 2;
    wctx.fillRect(-rrad, -rrad, rrad * 2, rrad * 2);
    wctx.strokeRect(-rrad, -rrad, rrad * 2, rrad * 2);
    wctx.beginPath();
    wctx.moveTo(0, 0);
    wctx.lineTo(rrad * 1.5, 0);
    wctx.strokeStyle = "#facc15";
    wctx.lineWidth = 3;
    wctx.stroke();
    wctx.restore();
  }

  function renderGrid(st) {
    const W = gridCanvas.width, H = gridCanvas.height;
    gctx.clearRect(0, 0, W, H);
    const gw = st.gw, gh = st.gh;
    if (!gw || !gh) return;

    // Tight viewport on known cells (or full grid in nav)
    let minx = gw, maxx = -1, miny = gh, maxy = -1;
    for (let y = 0; y < gh; y++) {
      for (let x = 0; x < gw; x++) {
        if (st.grid[y * gw + x] !== "?") {
          minx = Math.min(minx, x); maxx = Math.max(maxx, x);
          miny = Math.min(miny, y); maxy = Math.max(maxy, y);
        }
      }
    }
    if (maxx < 0) {
      minx = Math.max(0, st.cell[0] - 6); maxx = Math.min(gw - 1, st.cell[0] + 6);
      miny = Math.max(0, st.cell[1] - 5); maxy = Math.min(gh - 1, st.cell[1] + 5);
    } else if (st.mode !== 3) {
      minx = Math.max(0, minx - 2); maxx = Math.min(gw - 1, maxx + 2);
      miny = Math.max(0, miny - 2); maxy = Math.min(gh - 1, maxy + 2);
    }

    const vw = maxx - minx + 1, vh = maxy - miny + 1;
    const pad = 20;
    const cell = Math.floor(Math.min((W - 2 * pad) / vw, (H - 2 * pad) / vh));
    const ox = Math.floor((W - vw * cell) / 2);
    const oy = Math.floor((H - vh * cell) / 2);
    gridXform = { ox, oy, cell, minx, miny, vw, vh };

    for (let y = miny; y <= maxy; y++) {
      for (let x = minx; x <= maxx; x++) {
        const ch = st.grid[y * gw + x];
        const px = ox + (x - minx) * cell;
        const py = oy + (y - miny) * cell;
        gctx.fillStyle = ch === "#" ? "#b91c1c" : (ch === "." ? "#1e3a5f" : "#0f172a");
        gctx.fillRect(px, py, cell - 1, cell - 1);
      }
    }

    // Sync user-dropped dynamic obstacles onto Occupancy Grid (amber pending -> red wall once sensed)
    if (st.dyn && st.dyn.length > 0) {
      const [agx, agy] = st.active_grid_origin || st.nav_origin || st.grid_origin || [-2.1, -2.1];
      for (const [x0, y0, x1, y1] of st.dyn) {
        const cx = (x0 + x1) * 0.5;
        const cy = (y0 + y1) * 0.5;
        const dgx = Math.floor((cx - agx) / 0.30);
        const dgy = Math.floor((cy - agy) / 0.30);
        if (dgx >= minx && dgx <= maxx && dgy >= miny && dgy <= maxy) {
          const px = ox + (dgx - minx) * cell;
          const py = oy + (dgy - miny) * cell;
          if (st.grid[dgy * gw + dgx] !== "#") {
            gctx.fillStyle = "rgba(217, 119, 6, 0.88)";
            gctx.fillRect(px, py, cell - 1, cell - 1);
          }
          gctx.strokeStyle = "#fbbf24";
          gctx.lineWidth = 2;
          gctx.strokeRect(px + 2, py + 2, cell - 5, cell - 5);
        }
      }
    }

    // Dijkstra path
    if (st.path && st.path.length >= 2) {
      gctx.strokeStyle = "#facc15";
      gctx.lineWidth = Math.max(2, cell * 0.16);
      gctx.beginPath();
      st.path.forEach(([px, py], i) => {
        const cx = ox + (px - minx + 0.5) * cell;
        const cy = oy + (py - miny + 0.5) * cell;
        if (i === 0) gctx.moveTo(cx, cy);
        else gctx.lineTo(cx, cy);
      });
      gctx.stroke();
    }

    // Goal marker
    if (st.mode === 3 && st.target[0] >= 0) {
      const gx = ox + (st.target[0] - minx) * cell;
      const gy = oy + (st.target[1] - miny) * cell;
      gctx.strokeStyle = "#4ade80";
      gctx.lineWidth = 3;
      gctx.strokeRect(gx + 2, gy + 2, cell - 5, cell - 5);
    }

    // Robot cell
    const rcx = ox + (st.cell[0] - minx + 0.5) * cell;
    const rcy = oy + (st.cell[1] - miny + 0.5) * cell;
    gctx.fillStyle = "#38bdf8";
    gctx.beginPath();
    gctx.arc(rcx, rcy, Math.max(4, cell * 0.34), 0, Math.PI * 2);
    gctx.fill();
    gctx.strokeStyle = "#fff";
    gctx.lineWidth = 2;
    gctx.stroke();
  }

  function mergeLogs(incoming) {
    if (!incoming || incoming.length === 0) return;
    if (logHistory.length === 0) {
      logHistory = incoming.slice();
      return;
    }
    const maxOverlap = Math.min(logHistory.length, incoming.length);
    let match = 0;
    for (let k = maxOverlap; k >= 1; k--) {
      let ok = true;
      for (let i = 0; i < k; i++) {
        if (logHistory[logHistory.length - k + i] !== incoming[i]) {
          ok = false;
          break;
        }
      }
      if (ok) {
        match = k;
        break;
      }
    }
    for (let i = match; i < incoming.length; i++) {
      logHistory.push(incoming[i]);
    }
  }

  function syncGridHighlight(st) {
    if (!st) return;
    const isNav = (st.mode === 3);
    const isMapObs = (st.mode === 1 && clickMode === "obs");
    gridPane.classList.toggle("pane-nav-goal", isNav && clickMode === "goal");
    gridPane.classList.toggle("pane-nav-obs", (isNav && clickMode === "obs") || isMapObs);
    gridCanvas.classList.toggle("interactive", isNav || isMapObs);
    if (isNav) {
      gridPaneSub.textContent = clickMode === "goal"
        ? "Active: click any blue cell (.) to set Goal"
        : "Active: click any cell to drop a 0.30 m Obstacle";
    } else if (st.mode === 1) {
      gridPaneSub.textContent = clickMode === "obs"
        ? "Mapping: click a cell to drop an obstacle, or click Navigate next"
        : "Building occupancy grid (click Navigate after to drive)";
    } else {
      gridPaneSub.textContent = "Click Navigate above to activate target & obstacle controls";
    }
  }

  function updateUI(st) {
    simState = st;
    fsmBadge.textContent = st.state;
    fsmBadge.className = "pill " + (
      st.state === "STOPPED" || st.state === "ARRIVED" ? "pill-green" :
      st.state === "PAUSED" ? "pill-amber" :
      st.state === "OBSTACLE_DETECTED" || st.state === "REPLANNING" ? "pill-red" : "pill-blue"
    );

    document.getElementById("stat-cell").textContent = `(${st.cell[0]}, ${st.cell[1]})`;
    document.getElementById("stat-yaw").textContent = `${st.hdg.toFixed(1)}°`;
    document.getElementById("stat-odom").textContent = `${st.odom.toFixed(2)} m`;
    document.getElementById("stat-mapped").textContent = st.mapped;
    const ramBytes = Math.ceil((st.gw * st.gh) / 4);
    document.getElementById("stat-ram").textContent = `${ramBytes} B`;

    for (let i = 0; i < 5; i++) {
      const v = st.us[i];
      const bar = document.getElementById(`bar-${i}`);
      bar.style.width = `${Math.min(100, Math.max(4, v * 100))}%`;
      bar.style.background = v < 0.25 ? "var(--red)" : (v < 0.5 ? "var(--amber)" : "var(--green)");
      document.getElementById(`val-${i}`).textContent = v.toFixed(2);
    }

    mergeLogs(st.logs);
    const logPre = document.getElementById("log-pre");
    logPre.textContent = logHistory.join("\n");
    logPre.scrollTop = logPre.scrollHeight;

    btnDlMap.hidden = !(st.mode === 1 && st.mapped > 0);
    btnDlLog.disabled = (logHistory.length === 0);

    syncGridHighlight(st);
    renderWorld(st);
    renderGrid(st);

    if (st.state === "STOPPED") {
      running = false;
      hintText.innerHTML = "Mapping finished! Click <strong>&#129517; Navigate</strong> (or download map/logs) to drive on the grid you just built.";
    } else if (st.state === "ARRIVED" || st.nav_arrived) {
      hintText.innerHTML = "Reached target! Click another cell on the grid, <strong>&#129521; Obstacle</strong> to force a replan, or <strong>&#129529; Full Coverage</strong>.";
    }
  }

  async function tickLoop() {
    if (!running || paused || loopBusy) {
      requestAnimationFrame(tickLoop);
      return;
    }
    loopBusy = true;
    try {
      const sp = parseInt(speedSelect.value, 10) || 1;
      const st = await apiCall("step", { n: sp });
      updateUI(st);
    } finally {
      loopBusy = false;
    }
    setTimeout(() => requestAnimationFrame(tickLoop), 45);
  }

  btnMap.addEventListener("click", async () => {
    paused = false;
    logHistory = [];
    btnPause.textContent = "⏸ Pause";
    const st = await apiCall("map");
    running = true;
    hintText.innerHTML = "Mapping room autonomously in rows (<code>UltraMapperCore</code>)...";
    updateUI(st);
  });

  btnNav.addEventListener("click", async () => {
    paused = false;
    btnPause.textContent = "⏸ Pause";
    const st = await apiCall("nav");
    running = true;
    hintText.innerHTML = "Navigate mode active: <strong>click any free cell on the highlighted Occupancy Grid</strong> to plan an 8-dir Dijkstra path.";
    updateUI(st);
  });

  btnScan.addEventListener("click", async () => {
    if (!simState || simState.mode !== 3) {
      await apiCall("nav");
    }
    paused = false;
    const st = await apiCall("scan");
    running = true;
    hintText.innerHTML = "Full-coverage lawnmower sweep active (<code>ultra_nav_start_scan()</code>).";
    updateUI(st);
  });

  btnPause.addEventListener("click", async () => {
    if (!simState) return;
    if (!paused) {
      paused = true;
      btnPause.textContent = "▶ Resume";
      updateUI(await apiCall("pause"));
    } else {
      paused = false;
      btnPause.textContent = "⏸ Pause";
      updateUI(await apiCall("resume"));
    }
  });

  btnReset.addEventListener("click", async () => {
    running = false;
    paused = false;
    logHistory = [];
    btnPause.textContent = "⏸ Pause";
    updateUI(await apiCall("init", { world: worldSelect.value }));
  });

  worldSelect.addEventListener("change", async () => {
    running = false;
    paused = false;
    logHistory = [];
    btnPause.textContent = "⏸ Pause";
    updateUI(await apiCall("init", { world: worldSelect.value }));
  });

  btnModeGoal.addEventListener("click", () => {
    clickMode = "goal";
    btnModeGoal.classList.add("active");
    btnModeObs.classList.remove("active", "active-obs");
    syncGridHighlight(simState);
  });
  btnModeObs.addEventListener("click", () => {
    clickMode = "obs";
    btnModeObs.classList.add("active", "active-obs");
    btnModeGoal.classList.remove("active");
    syncGridHighlight(simState);
  });

  fileMapUpload.addEventListener("change", async (ev) => {
    const file = ev.target.files && ev.target.files[0];
    fileMapUpload.value = "";
    if (!file) return;
    if (file.size === 0 || file.size > 32768) {
      hintText.textContent = "Upload rejected: map file must be 1 B to 32 KB (.txt).";
      return;
    }
    const text = await file.text();
    if (!/^[?.\#\r\n \t]+$/.test(text)) {
      hintText.textContent = "Upload rejected: map may only contain '?', '.', '#' characters.";
      return;
    }
    paused = false;
    running = false;
    btnPause.textContent = "⏸ Pause";
    const st = await apiCall("upload", { ascii: text });
    updateUI(st);
    if (st.upload_err) {
      hintText.textContent = `Upload failed: ${st.upload_err}`;
    } else {
      hintText.innerHTML = `Custom map loaded (<code>${st.gw}x${st.gh}</code>)! <strong>Click any free cell</strong> on the Occupancy Grid to navigate.`;
    }
  });

  function triggerDownload(filename, text) {
    const blob = new Blob([text], { type: "text/plain;charset=utf-8" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    a.remove();
    URL.revokeObjectURL(url);
  }

  btnDlLog.addEventListener("click", () => {
    if (logHistory.length === 0) return;
    const wname = (simState && simState.world) ? simState.world : "session";
    triggerDownload(`ultra_${wname}.log`, logHistory.join("\n") + "\n");
  });

  btnDlMap.addEventListener("click", () => {
    if (!simState || simState.mode !== 1 || !simState.grid) return;
    const bb = knownBbox(simState);
    if (!bb.valid) return;
    const lines = [];
    for (let y = bb.miny; y <= bb.maxy; y++) {
      lines.push(simState.grid.slice(y * simState.gw + bb.minx, y * simState.gw + bb.maxx + 1));
    }
    triggerDownload(`ultra_${simState.world}_map.txt`, lines.join("\n") + "\n");
  });

  function knownBbox(st) {
    let minx = st.gw, miny = st.gh, maxx = -1, maxy = -1;
    for (let y = 0; y < st.gh; y++) {
      for (let x = 0; x < st.gw; x++) {
        if (st.grid[y * st.gw + x] !== "?") {
          if (x < minx) minx = x;
          if (y < miny) miny = y;
          if (x > maxx) maxx = x;
          if (y > maxy) maxy = y;
        }
      }
    }
    return { minx, miny, maxx, maxy, valid: maxx >= 0 };
  }

  gridCanvas.addEventListener("click", async (ev) => {
    if (!simState) return;
    const rect = gridCanvas.getBoundingClientRect();
    const px = (ev.clientX - rect.left) * (gridCanvas.width / rect.width);
    const py = (ev.clientY - rect.top) * (gridCanvas.height / rect.height);
    let gx = Math.floor((px - gridXform.ox) / gridXform.cell) + gridXform.minx;
    let gy = Math.floor((py - gridXform.oy) / gridXform.cell) + gridXform.miny;
    if (gx < 0 || gy < 0 || gx >= simState.gw || gy >= simState.gh) return;

    if (clickMode === "obs") {
      if (simState.mode !== 3 && simState.mode !== 1) return;
      if (gx === simState.cell[0] && gy === simState.cell[1]) {
        hintText.textContent = "Cannot drop an obstacle directly on the robot's current cell.";
        return;
      }
      const [agx, agy] = simState.active_grid_origin || simState.nav_origin || simState.grid_origin || [-2.1, -2.1];
      const wx = agx + (gx + 0.5) * 0.30;
      const wy = agy + (gy + 0.5) * 0.30;
      updateUI(await apiCall("obs", { x: wx.toFixed(3), y: wy.toFixed(3) }));
      return;
    }

    if (simState.mode !== 3) {
      const wasStoppedMap = (simState.mode === 1 && simState.state === "STOPPED");
      const bb = knownBbox(simState);
      const stNav = await apiCall("nav");
      if (wasStoppedMap && bb.valid) {
        gx -= bb.minx;
        gy -= bb.miny;
      } else {
        updateUI(stNav);
        hintText.innerHTML = "Navigate mode active: <strong>click any free cell on the highlighted grid</strong> to drive there.";
        return;
      }
      if (gx < 0 || gy < 0 || gx >= stNav.gw || gy >= stNav.gh) return;
    }
    running = true;
    paused = false;
    btnPause.textContent = "⏸ Pause";
    const st = await apiCall("target", { x: gx, y: gy });
    updateUI(st);
    if (st.target[0] < 0 && st.mode === 3) {
      hintText.textContent = `Cell (${gx}, ${gy}) is a wall/unknown — click any dark-blue free (.) cell.`;
    }
  });

  (async function start() {
    await initBackend();
    updateUI(await apiCall("init", { world: worldSelect.value }));
    requestAnimationFrame(tickLoop);
  })();
})();
