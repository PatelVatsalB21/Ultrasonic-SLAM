/* ═══════════════════════════════════════════════════════════════════════════
   Ultrasonic-SLAM — Real-Car Dashboard  |  app.js
   Spec: docs/14_WEB_UI_SPEC.md
   Constraints: Vanilla JS, no build step, no CDN, ≤256 KB total.
   ═══════════════════════════════════════════════════════════════════════════ */

'use strict';

/* ══════════════════════════════════════════════════════════════════════════
   §A  CONSTANTS & CONFIG
   ══════════════════════════════════════════════════════════════════════════ */
// Single configurable WS endpoint (spec §1.4).
// On the ESP32 AP, the WS is on the same host. On mock server (port 8080), WS is on 8765.
const WS_URL = (() => {
  const h = location.hostname;
  const p = parseInt(location.port || '80');
  if (p === 8080) return `ws://${h}:8765/ws`;   // dev mock server
  return `ws://${location.host}/ws`;             // ESP32 production
})();
const HTTP_BASE     = '';                            // same origin
// crypto.randomUUID() only exists in a secure context (https/localhost). The ESP32 AP serves
// over plain http://192.168.4.1, where it is undefined — fall back to a simple unique id.
const CLIENT_ID     = (typeof crypto !== 'undefined' && crypto.randomUUID)
  ? crypto.randomUUID()
  : 'c-' + Date.now().toString(36) + '-' + Math.random().toString(36).slice(2, 10);
const STALE_MS      = 5000;  // Increased from 2s to 5s to handle slower status updates
const RECONNECT_BASE_MS = 1000;
const RECONNECT_MAX_MS  = 30000;
const LOG_MAX_LINES = 100000; // Increased to handle long runs (1 hour+ at 20Hz)
const JOG_LIN       = 0.30;   // m/s forward/back
const JOG_ANG       = 1.20;   // rad/s turn

/* Config field groups — matches ultra_config.h sections.
   Fields marked calib:true get the calibration-derived highlight. */
const CONFIG_GROUPS = [
  { id:'geometry', label:'Geometry', icon:'📐', fields:[
    { k:'car_width_m',           unit:'m',   calib:false, tip:'Physical car width in metres.' },
    { k:'car_length_m',          unit:'m',   calib:false, tip:'Physical car length in metres.' },
    { k:'wheel_base_m',          unit:'m',   calib:false, tip:'Distance between drive wheel centres.' },
    { k:'oneblock_dist_m',       unit:'m',   calib:true,  tip:'Metres per grid cell. Measure with Move 1 Block primitive (Stage 1).' },
    { k:'encoder_ticks_per_rev', unit:'tk',  calib:true,  tip:'Encoder pulses per full wheel revolution (Stage 6 hardware). Used with distance_per_rev_m to derive metres_per_tick.' },
    { k:'distance_per_rev_m',   unit:'m',   calib:true,  tip:'Measured wheel circumference (π × diameter). Stage 1 or ruler.' },
    { k:'corner_align_front_mount_m', unit:'m', calib:false, tip:'Front ultrasonic mount offset (URDF x, e.g. 0.15 m).' },
    { k:'wall_snap_side_mount_m',     unit:'m', calib:false, tip:'Side ultrasonic mount offset from axle centre (~0 if centre-mounted).' },
    { k:'corner_detect_m',            unit:'m', calib:false, tip:'Front < this threshold means corner wall detected.' },
  ]},
  { id:'corner', label:'Corner Align', icon:'📐', fields:[
    { k:'corner_align_enable',         unit:'',    calib:false, bool:true, tip:'Enable boot corner-alignment routine (Stage 2).' },
    { k:'corner_align_wall_conv_m',    unit:'m',   calib:false, tip:'Free-cell-centre to wall-face distance. MUST match nav planner.' },
    { k:'corner_align_settle_ticks',   unit:'tk',  calib:false, tip:'Ticks to wait for sensors to settle after corner alignment.' },
  ]},
  { id:'wallsnap', label:'Wall Snap', icon:'🧲', fields:[
    { k:'wall_snap_enable',       unit:'',   calib:false, bool:true, tip:'Enable runtime wall-snap cross-track correction (Stage 3, docs/13).' },
    { k:'wall_snap_k',            unit:'',   calib:false, tip:'Complementary filter gain 0..1. Higher = faster snap, noisier.' },
    { k:'wall_snap_min_m',        unit:'m',  calib:false, tip:'Minimum wall distance to apply snap.' },
    { k:'wall_snap_max_m',        unit:'m',  calib:false, tip:'Maximum wall distance to apply snap.' },
    { k:'wall_snap_gate_m',       unit:'m',  calib:false, tip:'Gate: ignore corrections larger than this.' },
    { k:'wall_snap_max_corr_cells',unit:'c', calib:false, tip:'Max correction per block in cells.' },
    { k:'wall_snap_front',        unit:'',   calib:false, bool:true, tip:'Also apply along-track correction from the front wall.' },
  ]},
  { id:'slip', label:'Slip / Drift', icon:'🌊', fields:[
    { k:'slip_ff_enable',         unit:'',   calib:false, bool:true, tip:'Enable slip feed-forward correction (docs/13 §2).' },
    { k:'slip_ff_k',              unit:'',   calib:false, tip:'Slip feed-forward gain.' },
    { k:'slip_ewma_alpha',        unit:'',   calib:false, tip:'EWMA smoothing factor for slip estimate.' },
    { k:'slip_min_samples',       unit:'n',  calib:false, tip:'Minimum samples before slip correction is applied.' },
    { k:'slip_max_per_m',         unit:'c/m',calib:false, tip:'Maximum slip correction per metre of travel.' },
    { k:'slip_skip_after_turn',   unit:'tk', calib:false, tip:'Ticks after a turn during which slip is not estimated.' },
    { k:'slip_ff_max_corr_cells', unit:'c',  calib:false, tip:'Maximum slip correction per block (nav).' },
    { k:'turn_skid_comp_cw_m',    unit:'m',  calib:false, tip:'CW turn skid lateral compensation offset (docs/13 §3).' },
    { k:'turn_skid_comp_ccw_m',   unit:'m',  calib:false, tip:'CCW turn skid lateral compensation offset.' },
    { k:'lock_perp_axis',         unit:'',   calib:false, bool:true, tip:'Lock cross-track axis during forward motion.' },
    { k:'lock_perp_monitor_enable',unit:'',  calib:false, bool:true, tip:'Monitor perpendicular axis drift.' },
    { k:'lock_perp_budget_m',     unit:'m',  calib:false, tip:'Max allowed cross-track drift before correction.' },
  ]},
  { id:'motion', label:'Motion / Heading', icon:'⚙', fields:[
    { k:'speed_mps',               unit:'m/s', calib:false, tip:'Normal forward drive speed.' },
    { k:'turn_kp',                 unit:'',    calib:false, tip:'Turn P-gain.' },
    { k:'heading_ki',              unit:'',    calib:true,  tip:'Straight-drive heading I-gain (cancels steady-state left/right pull).' },
    { k:'turn_max_vel',            unit:'r/s', calib:false, tip:'Maximum turn angular velocity.' },
    { k:'turn_creep_zone',         unit:'rad', calib:false, tip:'Angular error below which creep mode activates (e.g. 0.75 rad = 43°).' },
    { k:'turn_creep_vel',          unit:'r/s', calib:false, tip:'Creep angular velocity near target heading.' },
    { k:'turn_stable_ticks',       unit:'tk',  calib:false, tip:'Consecutive ticks within yaw_tolerance before turn declared done.' },
    { k:'yaw_tolerance',           unit:'rad', calib:true,  tip:'Tight lattice gate for heading. Tune with Turn primitives (Stage 4).' },
    { k:'heading_correction_kp',   unit:'',    calib:false, tip:'Proportional gain for heading correction during forward motion.' },
    { k:'heading_max_correction',  unit:'r/s', calib:false, tip:'Clamp on heading correction angular velocity.' },
    { k:'use_proportional_turn',   unit:'',    calib:false, bool:true, tip:'Use P-controller for turns instead of bang-bang.' },
    { k:'pose_anchored_blocks',    unit:'',    calib:false, bool:true, tip:'Anchor block boundaries to pose-estimated grid.' },
    { k:'realign_yaw_threshold_deg',unit:'°',  calib:false, tip:'Mapper: yaw drift threshold that triggers realignment.' },
    { k:'reaim_yaw_threshold',     unit:'rad', calib:false, tip:'Nav: heading error threshold before reaim (0.087 rad = 5°).' },
    { k:'reaim_lookahead_cells',   unit:'c',   calib:false, tip:'Nav: look-ahead in cells for reaim target.' },
  ]},
  { id:'safety', label:'Safety / Margins', icon:'🛡', fields:[
    { k:'min_safe_dist',           unit:'m',  calib:true,  tip:'General minimum safe distance (Stage 6).' },
    { k:'min_safe_dist_side',      unit:'m',  calib:true,  tip:'Minimum safe side distance.' },
    { k:'min_safe_dist_front',     unit:'m',  calib:true,  tip:'Minimum safe front distance (triggers brake).' },
    { k:'corner_front_block_max_m',unit:'m',  calib:false, tip:'Max front dist for a diagonal corner to block sweep.' },
    { k:'iterable_dist',           unit:'m',  calib:false, tip:'Gap considered traversable during FIND_SPACE.' },
    { k:'iterable_dist_find_space',unit:'m',  calib:false, tip:'FIND_SPACE specific clearance threshold.' },
    { k:'side_confirm_ticks',      unit:'tk', calib:false, tip:'Consecutive clear side readings to confirm an opening.' },
    { k:'reentry_hysteresis',      unit:'m',  calib:false, tip:'Hysteresis on re-entering an opening.' },
    { k:'commit_roundoff',         unit:'frac',calib:false, tip:'Fractional cell roundoff for non-integer rooms.' },
    { k:'commit_wobble_m',         unit:'m',   calib:false, tip:'Dynamic per-stop sensor/chassis jitter margin (m).' },
    { k:'overshoot_ignore_ratio',  unit:'',   calib:false, tip:'Fraction of block where overshoot check is skipped.' },
    { k:'forward_brake_margin_m',  unit:'m',  calib:true,  tip:'Forward brake activation margin (Stage 6).' },
    { k:'step_down_brake_margin_m',unit:'m',  calib:true,  tip:'Step-down brake activation margin (Stage 6).' },
      { k:'reverse_brake_margin_m',  unit:'m',  calib:true,  tip:'Reverse brake activation margin.' },
    { k:'wall_near_dist',          unit:'m',  calib:false, tip:'Distance threshold to consider wall "near".' },
    { k:'turn_front_margin',       unit:'m',  calib:false, tip:'Required front clearance before a turn.' },
    { k:'free_max_side_dist',      unit:'m',  calib:false, tip:'Maximum side distance still classified as corridor.' },
    { k:'parallel_extra_margin',   unit:'m',  calib:false, tip:'Extra margin when driving parallel to wall.' },
    { k:'corner_front_block_max',  unit:'m',  calib:false, tip:'Max front US reading allowed during corner detection.' },
  ]},
  { id:'hwcalib', label:'Hardware Calibration', icon:'🔩', fields:[
    { k:'motor_left_trim',         unit:'',   calib:true,  tip:'Left side PWM trim offset (both left motors). Tune so straight-line is straight.' },
    { k:'motor_right_trim',        unit:'',   calib:true,  tip:'Right side PWM trim offset (both right motors).' },
    { k:'motor_left_start_delay_ms', unit:'ms', calib:true, tip:'Hold left side at 0 PWM for this many ms on stop→run. Use to match stiff right motor breakaway.' },
    { k:'motor_right_start_delay_ms', unit:'ms', calib:true, tip:'Hold right side at 0 PWM for this many ms on stop→run.' },
    { k:'imu_gyro_bias_radps',     unit:'r/s',calib:true,  tip:'Gyro bias in rad/s. Measure stationary then enter here (Stage 6).' },
    { k:'imu_gyro_scale',          unit:'×',  calib:true,  tip:'Gyro scale multiplier (actual_deg / gyro_deg). E.g. 0.98 if 180° turn stops at 176.4°.' },
  ]},
  { id:'motorcurves', label:'Per-Motor PWM Curves', icon:'⚙️', fields:[
    // Front-Left motor
    { k:'motor_fl_min_pwm',          unit:'',   calib:true, tip:'Front-Left motor: pickup-from-idle PWM floor (0–255). Motor starts spinning at this duty.' },
    { k:'motor_fl_max_pwm',          unit:'',   calib:true, tip:'Front-Left motor: full-speed PWM ceiling (0–255). Set to 255 for a full-speed motor.' },
    { k:'motor_fl_trim',             unit:'',   calib:true, tip:'Front-Left motor: individual trim offset (+/-30). Applied after curve scaling.' },
    { k:'motor_fl_start_delay_ms',   unit:'ms', calib:true, tip:'Front-Left: extra startup hold-off on stop→run (ms). Delays this motor so slower motors can break away first.' },
    { k:'motor_fl_stop_delay_ms',    unit:'ms', calib:true, tip:'Front-Left: cut PWM this many ms early on run→stop. Use if this motor coasts longer than others.' },
    // Rear-Left motor
    { k:'motor_rl_min_pwm',          unit:'',   calib:true, tip:'Rear-Left motor: pickup PWM floor (0–255).' },
    { k:'motor_rl_max_pwm',          unit:'',   calib:true, tip:'Rear-Left motor: full-speed ceiling (0–255).' },
    { k:'motor_rl_trim',             unit:'',   calib:true, tip:'Rear-Left motor: individual trim offset.' },
    { k:'motor_rl_start_delay_ms',   unit:'ms', calib:true, tip:'Rear-Left: extra startup hold-off on stop→run (ms).' },
    { k:'motor_rl_stop_delay_ms',    unit:'ms', calib:true, tip:'Rear-Left: cut PWM this many ms early on run→stop. Increase if rear drags front after braking.' },
    // Front-Right motor
    { k:'motor_fr_min_pwm',          unit:'',   calib:true, tip:'Front-Right motor: pickup PWM floor (0–255).' },
    { k:'motor_fr_max_pwm',          unit:'',   calib:true, tip:'Front-Right motor: full-speed ceiling (0–255).' },
    { k:'motor_fr_trim',             unit:'',   calib:true, tip:'Front-Right motor: individual trim offset.' },
    { k:'motor_fr_start_delay_ms',   unit:'ms', calib:true, tip:'Front-Right: extra startup hold-off on stop→run (ms).' },
    { k:'motor_fr_stop_delay_ms',    unit:'ms', calib:true, tip:'Front-Right: cut PWM this many ms early on run→stop.' },
    // Rear-Right motor
    { k:'motor_rr_min_pwm',          unit:'',   calib:true, tip:'Rear-Right motor: pickup PWM floor (0–255).' },
    { k:'motor_rr_max_pwm',          unit:'',   calib:true, tip:'Rear-Right motor: full-speed ceiling (0–255).' },
    { k:'motor_rr_trim',             unit:'',   calib:true, tip:'Rear-Right motor: individual trim offset.' },
    { k:'motor_rr_start_delay_ms',   unit:'ms', calib:true, tip:'Rear-Right: extra startup hold-off on stop→run (ms).' },
    { k:'motor_rr_stop_delay_ms',    unit:'ms', calib:true, tip:'Rear-Right: cut PWM this many ms early on run→stop. Increase if rear drags front after braking.' },
  ]},
  { id:'map', label:'Map', icon:'🗺', fields:[
    { k:'map_size',            unit:'c',  calib:false, tip:'Bounded fixed arena side in cells.' },
    { k:'initial_mapsize',     unit:'c',  calib:false, tip:'Initial allocation size hint.' },
    { k:'explore_unknown_enabled', unit:'', calib:false, bool:true, tip:'Enable automatic unknown-cell exploration.' },
    { k:'explore_pose_anchored',   unit:'', calib:false, bool:true, tip:'Anchor exploration to pose-estimated position.' },
    { k:'explore_overwrite_walls', unit:'', calib:false, bool:true, tip:'Allow EXPLORE_UNKNOWN to reopen falsely marked adjacent walls when sensors read clear space.' },
    { k:'explore_turn_penalty',    unit:'',  calib:false, tip:'Turn penalty in exploration cost function.' },
  ]},
  { id:'nav', label:'Nav Planner', icon:'🧭', fields:[
    { k:'nav_inflate_cost',      unit:'',  calib:false, tip:'Cost inflation around walls for safety margin in path planning.' },
    { k:'nav_inflate_no_diag',   unit:'',  calib:false, bool:true, tip:'Disable diagonal inflation of wall costs.' },
    { k:'turn_penalty',          unit:'',  calib:false, tip:'Turn cost in A* planner.' },
    { k:'noise_tolerance_blocks',unit:'c', calib:false, tip:'Sensor noise tolerance in blocks.' },
  ]},
];

/* ══════════════════════════════════════════════════════════════════════════
   §B  STATE STORE
   ══════════════════════════════════════════════════════════════════════════ */
const State = {
  connected: false,
  stale: false,
  estopped: false,
  isController: false,
  controllerId: null,
  mode: 'idle',        // idle|map_offline|map_hybrid|nav
  carState: '',
  pose: { cell_x:0, cell_y:0, heading_deg:0, heading_rad:0 },
  telemetry: { us:{front:10,front_left:10,front_right:10,left:10,right:10}, yaw_rad:0, yaw_deg:0,
               odom_m:0, enc_ticks:{left:0,right:0}, cmd:{lin:0,ang:0},
               margins:{min_safe_front:0.20,min_safe_side:0.10,brake:0.05,coast:0.04} },
  map: { w:30, h:30, blocks_mapped:0, full:false, flush_in_flight:false },
  nav: { active:false, target:null, coverage:false, path_len:0, arrived:false, replanning:false, path:[] },
  links: { wifi_dbm:0, free_heap:0 },
  config: {},        // from /config.json
  lastStatusTs: 0,   // for staleness check
  gridData: null,    // Uint8Array (w*h), 0=unknown 1=free 2=wall 3=path
  gridW: 0, gridH: 0,
  dynamicObstacles: new Set(), // indices (y*w+x) of open cells marked as obstacle during nav
  unreachableCells: new Set(), // indices (y*w+x) of targets that could not be reached during nav
  navStartCell: null,   // {x,y}
  navTargetCell: null,  // {x,y}
  hybridActive: false,  // true while a hybrid map is streaming (grid is the server-side global map)
  hybridOriginX: 0, hybridOriginY: 0, // global cell of gridData[0] (hybrid render offset)
};

/* ══════════════════════════════════════════════════════════════════════════
   §C  WEBSOCKET MANAGER
   ══════════════════════════════════════════════════════════════════════════ */
const WS = (() => {
  let ws = null;
  let reconnectDelay = RECONNECT_BASE_MS;
  let staleTimer = null;
  let reconnectTimer = null;
  let reconnectCountdown = 0;
  let countdownInterval = null;

  function connect() {
    if (ws && (ws.readyState === WebSocket.OPEN || ws.readyState === WebSocket.CONNECTING)) return;
    try { ws = new WebSocket(WS_URL); } catch(e) { scheduleReconnect(); return; }

    document.getElementById('connect-ws-url').textContent = WS_URL;
    document.getElementById('connect-status-text').textContent = 'Connecting to car…';

    ws.addEventListener('open', () => {
      reconnectDelay = RECONNECT_BASE_MS;
      clearInterval(countdownInterval);
      State.connected = true;
      State.stale = false;
      Shell.updateConnPill();
      send({ type:'hello', client_id:CLIENT_ID });
      // Fetch config + map in parallel
      HTTP.fetchConfig();
      HTTP.fetchMapJson();
      // Hide connecting overlay after first WS open
      document.getElementById('connecting-overlay').classList.add('hidden');
      startStaleTimer();
    });

    let _perfSec = Math.floor(Date.now() / 1000);
    let _perfCounts = {};
    let _perfTotal = 0;

    ws.addEventListener('message', (ev) => {
      const t0 = performance.now();
      let msg;
      try { msg = JSON.parse(ev.data); } catch(e) { return; }
      dispatch(msg);
      const dt = performance.now() - t0;
      const sec = Math.floor(Date.now() / 1000);
      if (sec !== _perfSec) {
        if (_perfTotal > 100) {
          console.warn(`[PERF] High WS rate: ${_perfTotal} msgs/s`, _perfCounts);
        }
        _perfSec = sec;
        _perfCounts = {};
        _perfTotal = 0;
      }
      _perfTotal++;
      _perfCounts[msg.type] = (_perfCounts[msg.type] || 0) + 1;
      if (dt > 25) {
        console.warn(`[PERF] Slow WS message (${msg.type}): ${dt.toFixed(1)}ms, len=${ev.data.length}`);
      }
    });

    ws.addEventListener('close', () => {
      State.connected = false;
      State.stale = false;
      Shell.updateConnPill();
      stopStaleTimer();
      Shell.dimWidgets(true);
      scheduleReconnect();
    });

    ws.addEventListener('error', () => {
      ws.close();
    });
  }

  function scheduleReconnect() {
    clearTimeout(reconnectTimer);
    reconnectCountdown = Math.round(reconnectDelay / 1000);
    updateCountdownPill();
    clearInterval(countdownInterval);
    countdownInterval = setInterval(() => {
      reconnectCountdown--;
      updateCountdownPill();
      if (reconnectCountdown <= 0) clearInterval(countdownInterval);
    }, 1000);
    reconnectTimer = setTimeout(() => {
      reconnectDelay = Math.min(reconnectDelay * 1.8, RECONNECT_MAX_MS);
      connect();
    }, reconnectDelay);
  }

  function updateCountdownPill() {
    const el = document.getElementById('conn-pill-text');
    if (!State.connected) el.textContent = `Reconnecting in ${reconnectCountdown}s…`;
  }

  function startStaleTimer() {
    stopStaleTimer();
    staleTimer = setInterval(() => {
      const age = (Date.now() / 1000) - State.lastStatusTs;
      const nowStale = age >= (STALE_MS / 1000) && State.lastStatusTs > 0;
      if (nowStale !== State.stale) {
        State.stale = nowStale;
        Shell.updateConnPill();
        Shell.dimWidgets(nowStale);
      }
    }, 500);
  }

  function stopStaleTimer() {
    if (staleTimer) { clearInterval(staleTimer); staleTimer = null; }
  }

  function dispatch(msg) {
    switch(msg.type) {
      case 'status':   handleStatus(msg);   break;
      case 'ack':      handleAck(msg);      break;
      case 'log':      handleLog(msg);      break;
      case 'map_delta':handleMapDelta(msg); break;
      case 'event':    handleEvent(msg);    break;
      case 'map_meta': HybridMap.onMeta(msg);  break;
      case 'map_chunk':HybridMap.onChunk(msg); break;
      case 'map_done': HybridMap.onDone(msg);  break;
      case 'region_request':       HybridMap.onRegionRequest(msg);       break;
      case 'explore_plan_request': HybridMap.onExplorePlanRequest(msg);  break;
      case 'nav_window_request':   HybridNavPlanner.onWindowRequest(msg);break;
      case 'nav_plan_request':     HybridNavPlanner.onPlanRequest(msg);  break;
      case 'nav_cell_update':      HybridNavPlanner.onCellUpdate(msg);   break;
    }
  }

  function send(obj) {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify(obj));
    }
  }

  return { connect, send };
})();

/* ══════════════════════════════════════════════════════════════════════════
   §D  MESSAGE HANDLERS
   ══════════════════════════════════════════════════════════════════════════ */
function handleStatus(msg) {
  // Staleness is measured by browser arrival time, NOT the device-reported ts.
  // The car is an isolated SoftAP with no NTP, so its clock never matches the
  // browser's wall clock — comparing the two would always read as stale.
  State.lastStatusTs = Date.now() / 1000;
  State.deviceTs = msg.ts;  // kept for display only

  // Determine if previously running primitive just stopped
  const wasInPrimitive = Calib._primitiveActive;
  const prevCarState = State.carState;

  State.mode      = msg.mode      || 'idle';
  State.carState  = msg.state     || '';
  State.estopped  = !!msg.estopped;
  State.controllerId = msg.controller_id || null;
  State.isController = (msg.controller_id === CLIENT_ID);

  if (msg.pose)      Object.assign(State.pose, msg.pose);
  if (msg.telemetry) Object.assign(State.telemetry, msg.telemetry);
  if (msg.map)       Object.assign(State.map, msg.map);
  if (msg.nav)       { Object.assign(State.nav, msg.nav); State.nav.path = msg.nav.path || []; }
  else               State.nav.path = [];   // no nav status this tick -> clear the route overlay
  if (msg.links)     Object.assign(State.links, msg.links);

  // Shell
  Shell.updateConnPill();
  Shell.updateEstop();
  Shell.updateControlLock();
  Shell.updateModeBadges();

  // Telemetry panel
  Calib.updateTelemetry();

  // Calibration: check if primitive finished (state returned to stopped/idle)
  if (wasInPrimitive) {
    const idle = ['STOPPED','IDLE','idle','stopped'].includes(State.carState.toUpperCase());
    if (idle) Calib.onPrimitiveFinished();
  }

  // Idle mode check for calibration
  Calib.updateIdleBanner();

  // Map tab status line
  MapTab.updateStatusLine();

  // Nav tab status chips
  NavTab.updateStatusChips();

  // Canvas — update car marker
  GridRenderer.render();

  // Jog disable if estopped or not controller
  updateJogStates();
}

function handleAck(msg) {
  if (!msg.ok) {
    Toast.show(`Command rejected: ${msg.msg || msg.ref}`, 'error');
    // Revert any optimistic state (currently we have none, but hook is here)
  } else {
    // Positive acks for specific commands
    if (msg.ref === 'config_apply') {
      // Flash the relevant group (handled in Calib)
      Calib.onConfigApplyAck(true, '');
    }
  }
}

function handleLog(msg) {
  LogTab.append(msg);
}

function handleMapDelta(msg) {
  if (!State.gridData || State.gridW !== msg.w || State.gridH !== msg.h) {
    const isFirst = !State.gridData;
    // Resize grid
    State.gridW = msg.w;
    State.gridH = msg.h;
    State.gridData = new Uint8Array(msg.w * msg.h);
    State.dynamicObstacles.clear();
    State.unreachableCells.clear();
    if (isFirst) GridRenderer.recenterOnCar();
  }
  if (msg.cells) {
    for (const c of msg.cells) {
      if (c.x >= 0 && c.x < msg.w && c.y >= 0 && c.y < msg.h) {
        const idx = c.y * msg.w + c.x;
        if (State.mode === 'nav' && State.gridData[idx] === 1 && c.v === 2) {
          State.dynamicObstacles.add(idx);
        }
        State.gridData[idx] = c.v;
      }
    }
  }
  GridRenderer.render();
}

function handleEvent(msg) {
  switch(msg.kind) {
    case 'hybrid_flush':
      MapTab.onHybridFlush(msg);
      break;
    case 'map_full':
      MapTab.onMapFull(msg);
      break;
    case 'nav_arrived':
      NavTab.onArrived(msg);
      break;
    case 'nav_blocked':
      NavTab.onBlocked(msg);
      break;
    case 'takeover':
      Toast.show('Control taken by another device', 'warn');
      State.isController = false;
      Shell.updateControlLock();
      break;
    case 'estop_latched':
      Toast.show('⚠ Emergency stop engaged!', 'error');
      Shell.updateEstop();
      break;
  }
}

/* ══════════════════════════════════════════════════════════════════════════
   §E  COMMAND SENDERS
   ══════════════════════════════════════════════════════════════════════════ */
const Cmd = {
  _check(needController) {
    if (needController && !State.isController) {
      Toast.show('View-only — take control to operate.', 'warn');
      return false;
    }
    return true;
  },
  hello()            { WS.send({ type:'hello', client_id:CLIENT_ID }); },
  estop()            { WS.send({ type:'estop' }); HTTP.post('/estop', {}); },
  resetEsp()         { HTTP.post('/reset', {}).catch(() => {}); setTimeout(() => location.reload(), 2000); },
  clearEstop()       { if (this._check(true)) WS.send({ type:'clear_estop' }); },
  takeControl()      { WS.send({ type:'take_control', client_id:CLIENT_ID }); },
  releaseControl()   { WS.send({ type:'release_control', client_id:CLIENT_ID }); },
  setMode(mode)      { if (this._check(true)) WS.send({ type:'set_mode', mode }); },
  calibCmd(cmd)      { if (this._check(true)) WS.send({ type:'calib_cmd', cmd }); },
  jog(lin, ang)      { if (this._check(true)) WS.send({ type:'jog', lin, ang }); },
  configApply(cfg)   { if (this._check(true)) WS.send({ type:'config_apply', config:cfg }); },
  configGet()        { WS.send({ type:'config_get' }); },
  chunkAck(seq)      { WS.send({ type:'chunk_ack', seq }); },
  navSetStart(x,y,heading_deg=0) { if (this._check(true)) WS.send({ type:'nav_set_start', x, y, heading_deg }); },
  navSetTarget(x,y)  { if (this._check(true)) WS.send({ type:'nav_set_target', x, y }); },
  navCoverage(enable){ if (this._check(true)) WS.send({ type:'nav_coverage', enable }); },
  navStart()         { if (this._check(true)) WS.send({ type:'nav_start' }); },
  navStop()          { if (this._check(true)) WS.send({ type:'nav_stop' }); },
  mapStart(hybrid)   { if (this._check(true)) WS.send({ type:'map_start', hybrid: !!hybrid }); },
  mapStop()          { if (this._check(true)) WS.send({ type:'map_stop' }); },
  logFilter(level)   { WS.send({ type:'log_filter', level }); },
};

/* ══════════════════════════════════════════════════════════════════════════
   §F  SHARED CANVAS GRID RENDERER
   ══════════════════════════════════════════════════════════════════════════ */
const GridRenderer = (() => {
  const CELL_COLORS = ['#1a1d2e','#2d3250','#e74c3c','#22c55e'];  // 0=unknown,1=free,2=wall,3=path
  const CELL_COLORS_ABGR = new Uint32Array([0xff2e1d1a, 0xff50322d, 0xff3c4ce7, 0xff5ec522]);
  let canvas, ctx;
  let offCanvas = null, offCtx = null, offImgData = null, offBuf32 = null;
  let offsetX=0, offsetY=0, scale=8;
  let dragging=false, dragStart={x:0,y:0}, dragOffset={x:0,y:0};
  let currentTab = 'map';   // which tab has the canvas
  let pointerDown = false;
  let pinchStartDist = 0;
  let pinchStartScale = 8;
  let animId = null;
  let dirty = true;

  function init() {
    canvas = document.getElementById('grid-canvas');
    ctx = canvas.getContext('2d');
    setupEvents();
    resize();
    window.addEventListener('resize', resize);
  }

  function resize() {
    const container = canvas.parentElement;
    canvas.width  = container.clientWidth  || 400;
    canvas.height = container.clientHeight || 400;
    dirty = true;
    scheduleRender();
  }

  function setupEvents() {
    // Mouse wheel zoom
    canvas.addEventListener('wheel', (e) => {
      e.preventDefault();
      const factor = e.deltaY < 0 ? 1.15 : 0.87;
      const rect = canvas.getBoundingClientRect();
      const mx = e.clientX - rect.left;
      const my = e.clientY - rect.top;
      zoomAt(mx, my, factor);
    }, { passive: false });

    // Mouse drag pan
    canvas.addEventListener('mousedown', (e) => {
      if (e.button !== 0) return;
      dragging = true;
      dragStart = { x: e.clientX - offsetX, y: e.clientY - offsetY };
    });
    canvas.addEventListener('mousemove', (e) => {
      if (dragging) {
        offsetX = e.clientX - dragStart.x;
        offsetY = e.clientY - dragStart.y;
        dirty = true;
        scheduleRender();
      }
      // Show cell tooltip
      const rect = canvas.getBoundingClientRect();
      const cx = Math.floor((e.clientX - rect.left - offsetX) / scale);
      const cy = (State.gridH || 0) - 1 - Math.floor((e.clientY - rect.top  - offsetY) / scale);
      showCellTooltip(cx, cy, e.clientX - rect.left, e.clientY - rect.top);
    });
    canvas.addEventListener('mouseup', (e) => {
      if (!dragging) return;
      dragging = false;
      // If moved less than 4px, treat as click
      const dx = e.clientX - dragStart.x - offsetX;
      const dy = e.clientY - dragStart.y - offsetY;
      if (Math.abs(dx) < 4 && Math.abs(dy) < 4) {
        const rect = canvas.getBoundingClientRect();
        const cx = Math.floor((e.clientX - rect.left - offsetX) / scale);
        const cy = (State.gridH || 0) - 1 - Math.floor((e.clientY - rect.top  - offsetY) / scale);
        handleCanvasClick(cx, cy);
      }
    });
    canvas.addEventListener('mouseleave', () => {
      dragging = false;
      hideCellTooltip();
    });

    // Touch pan + pinch zoom
    canvas.addEventListener('touchstart', (e) => {
      e.preventDefault();
      if (e.touches.length === 1) {
        dragging = true;
        dragStart = { x: e.touches[0].clientX - offsetX, y: e.touches[0].clientY - offsetY };
        pointerDown = true;
      } else if (e.touches.length === 2) {
        dragging = false;
        pinchStartDist = Math.hypot(
          e.touches[0].clientX - e.touches[1].clientX,
          e.touches[0].clientY - e.touches[1].clientY
        );
        pinchStartScale = scale;
      }
    }, { passive: false });

    canvas.addEventListener('touchmove', (e) => {
      e.preventDefault();
      if (e.touches.length === 1 && dragging) {
        offsetX = e.touches[0].clientX - dragStart.x;
        offsetY = e.touches[0].clientY - dragStart.y;
        dirty = true; scheduleRender();
      } else if (e.touches.length === 2) {
        const dist = Math.hypot(
          e.touches[0].clientX - e.touches[1].clientX,
          e.touches[0].clientY - e.touches[1].clientY
        );
        const midX = (e.touches[0].clientX + e.touches[1].clientX) / 2;
        const midY = (e.touches[0].clientY + e.touches[1].clientY) / 2;
        const rect = canvas.getBoundingClientRect();
        zoomAt(midX - rect.left, midY - rect.top, dist / pinchStartDist * pinchStartScale / scale);
        pinchStartDist = dist;
        pinchStartScale = scale;
      }
    }, { passive: false });

    canvas.addEventListener('touchend', (e) => {
      if (e.changedTouches.length === 1 && dragging) {
        const t = e.changedTouches[0];
        const dx = t.clientX - dragStart.x - offsetX;
        const dy = t.clientY - dragStart.y - offsetY;
        if (Math.abs(dx) < 8 && Math.abs(dy) < 8) {
          const rect = canvas.getBoundingClientRect();
          const cx = Math.floor((t.clientX - rect.left - offsetX) / scale);
          const cy = (State.gridH || 0) - 1 - Math.floor((t.clientY - rect.top  - offsetY) / scale);
          handleCanvasClick(cx, cy);
        }
      }
      dragging = false; pointerDown = false;
    });
  }

  function zoomAt(mx, my, factor) {
    const newScale = Math.max(4, Math.min(64, scale * factor));
    const sf = newScale / scale;
    offsetX = mx - sf * (mx - offsetX);
    offsetY = my - sf * (my - offsetY);
    scale = newScale;
    dirty = true;
    scheduleRender();
  }

  function scheduleRender() {
    if (animId) return;
    animId = requestAnimationFrame(() => {
      animId = null;
      if (dirty) {
        const t0 = performance.now();
        drawGrid();
        const dt = performance.now() - t0;
        if (dt > 25) console.warn(`[PERF] Slow drawGrid: ${dt.toFixed(1)}ms (${State.gridW}x${State.gridH}, scale=${scale.toFixed(1)})`);
        dirty = false;
      }
    });
  }

  function render() { dirty = true; scheduleRender(); }

  function drawGrid() {
    if (!canvas || !ctx) return;
    const W = canvas.width, H = canvas.height;
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#0f1117';
    ctx.fillRect(0, 0, W, H);

    if (!State.gridData || State.gridW === 0) {
      ctx.fillStyle = '#9aa0b0';
      ctx.font = '13px sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText(State.mode.startsWith('map') ? 'Waiting for map data...' : 'No map data', W/2, H/2);
    } else {
      const gw = State.gridW, gh = State.gridH;
      const cs = scale;

      if (cs <= 4) {
        if (!offCanvas) {
          offCanvas = document.createElement('canvas');
          offCtx = offCanvas.getContext('2d');
        }
        if (offCanvas.width !== gw || offCanvas.height !== gh) {
          offCanvas.width = gw;
          offCanvas.height = gh;
          offImgData = offCtx.createImageData(gw, gh);
          offBuf32 = new Uint32Array(offImgData.data.buffer);
        }
        const gd = State.gridData;
        for (let y = 0; y < gh; y++) {
          const srcRow = y * gw;
          const dstRow = (gh - 1 - y) * gw;
          for (let x = 0; x < gw; x++) {
            offBuf32[dstRow + x] = CELL_COLORS_ABGR[gd[srcRow + x]] || CELL_COLORS_ABGR[0];
          }
        }
        offCtx.putImageData(offImgData, 0, 0);
        ctx.imageSmoothingEnabled = false;
        ctx.drawImage(offCanvas, offsetX, offsetY, gw * cs, gh * cs);
      } else {
        const minX = Math.max(0, Math.floor(-offsetX / cs));
        const maxX = Math.min(gw - 1, Math.floor((W - offsetX) / cs));
        const minY = Math.max(0, Math.floor(-offsetY / cs));
        const maxY = Math.min(gh - 1, Math.floor((H - offsetY) / cs));

        if (minX <= maxX && minY <= maxY) {
          ctx.fillStyle = CELL_COLORS[0];
          ctx.fillRect(
            offsetX + minX * cs,
            offsetY + minY * cs,
            (maxX - minX + 1) * cs,
            (maxY - minY + 1) * cs
          );
          let lastV = 0;
          const gd = State.gridData;
          for (let visY = minY; visY <= maxY; visY++) {
            const y = gh - 1 - visY;
            const rowOff = y * gw;
            const py = offsetY + visY * cs;
            for (let x = minX; x <= maxX; x++) {
              const v = gd[rowOff + x];
              if (v === 0) continue;
              if (v !== lastV) {
                ctx.fillStyle = CELL_COLORS[v] || CELL_COLORS[0];
                lastV = v;
              }
              ctx.fillRect(offsetX + x * cs, py, cs - 1, cs - 1);
            }
          }
        }
      }
    }

    const cs = scale;
    const currentTab = canvas.parentElement && canvas.parentElement.id === 'nav-canvas-container' ? 'nav' : 'map';

    // Draw the planned nav route as a polyline through cell centres (amber).
    const navPath = State.nav.path;
    if (currentTab === 'nav' && navPath && navPath.length > 1) {
      ctx.strokeStyle = 'rgba(250,204,21,0.85)';
      ctx.lineWidth = Math.max(2, cs * 0.18);
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      ctx.beginPath();
      for (let i = 0; i < navPath.length; i++) {
        const px = offsetX + navPath[i][0]*cs + cs/2;
        const py = offsetY + (State.gridH - 1 - navPath[i][1])*cs + cs/2;
        if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      }
      ctx.stroke();
    }

    // Draw dynamic obstacles detected on previously open cells during navigation (cyan)
    if (State.dynamicObstacles && State.dynamicObstacles.size > 0 && State.gridW > 0) {
      ctx.fillStyle = '#22d3ee';
      for (const idx of State.dynamicObstacles) {
        const x = idx % State.gridW;
        const y = Math.floor(idx / State.gridW);
        const vy = State.gridH - 1 - y;
        ctx.fillRect(offsetX + x*cs, offsetY + vy*cs, cs-1, cs-1);
      }
    }

    // Draw unreachable cells (targets with no path) in amber with an X
    if (currentTab === 'nav' && State.unreachableCells && State.unreachableCells.size > 0 && State.gridW > 0) {
      for (const idx of State.unreachableCells) {
        if (State.dynamicObstacles && State.dynamicObstacles.has(idx)) continue;
        const x = idx % State.gridW;
        const y = Math.floor(idx / State.gridW);
        const px = offsetX + x * cs;
        const py = offsetY + (State.gridH - 1 - y) * cs;
        ctx.fillStyle = '#eab308';
        ctx.fillRect(px, py, cs - 1, cs - 1);
        if (cs >= 8) {
          ctx.strokeStyle = '#0f1117';
          ctx.lineWidth = Math.max(1.5, cs * 0.14);
          const pad = Math.max(2, cs * 0.22);
          ctx.beginPath();
          ctx.moveTo(px + pad, py + pad);
          ctx.lineTo(px + cs - 1 - pad, py + cs - 1 - pad);
          ctx.moveTo(px + cs - 1 - pad, py + pad);
          ctx.lineTo(px + pad, py + cs - 1 - pad);
          ctx.stroke();
        }
      }
    }

    // Draw nav start-pos cell
    if (currentTab === 'nav' && State.navStartCell) {
      const {x,y} = State.navStartCell;
      const vy = State.gridH - 1 - y;
      ctx.fillStyle = '#f97316';
      ctx.fillRect(offsetX + x*cs, offsetY + vy*cs, cs-1, cs-1);
      // Glow
      ctx.shadowColor = 'rgba(249,115,22,0.6)';
      ctx.shadowBlur = cs;
      ctx.fillRect(offsetX + x*cs, offsetY + vy*cs, cs-1, cs-1);
      ctx.shadowBlur = 0;
    }

    // Draw nav target cell
    if (currentTab === 'nav' && State.navTargetCell) {
      const {x,y} = State.navTargetCell;
      const vy = State.gridH - 1 - y;
      ctx.fillStyle = '#a855f7';
      ctx.fillRect(offsetX + x*cs, offsetY + vy*cs, cs-1, cs-1);
      ctx.shadowColor = 'rgba(168,85,247,0.5)';
      ctx.shadowBlur = cs;
      ctx.fillRect(offsetX + x*cs, offsetY + vy*cs, cs-1, cs-1);
      ctx.shadowBlur = 0;
    }

    // Draw car marker.
    // In hybrid mode, grid origin is State.hybridOriginX/Y, so we subtract it from the global pose.
    if (State.pose.cell_x !== undefined) {
      const cx = State.pose.cell_x - (State.hybridOriginX || 0);
      const cy = State.pose.cell_y - (State.hybridOriginY || 0);
      const vcy = (State.gridH || 0) - 1 - cy;
      const px = offsetX + cx*cs + cs/2;
      const py = offsetY + vcy*cs + cs/2;
      // Glow
      ctx.shadowColor = 'rgba(79,140,255,0.7)';
      ctx.shadowBlur = cs * 1.5;
      ctx.fillStyle = '#4f8cff';
      ctx.fillRect(offsetX + cx*cs, offsetY + vcy*cs, cs-1, cs-1);
      ctx.shadowBlur = 0;
      // Heading arrow: grid +Y is drawn upward to match Gazebo (+90 deg = upward = -90 deg in canvas).
      const headingRad = -State.pose.heading_deg * Math.PI / 180;
      const arrowLen = cs * 0.85;
      ctx.save();
      ctx.translate(px, py);
      ctx.rotate(headingRad);
      ctx.fillStyle = '#ffffff';
      ctx.beginPath();
      ctx.moveTo(arrowLen/2, 0);
      ctx.lineTo(-arrowLen*0.2, -arrowLen*0.2);
      ctx.lineTo(-arrowLen*0.2, arrowLen*0.2);
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    }
  }

  function handleCanvasClick(cx, cy) {
    if (!State.gridData) return;
    if (cx < 0 || cx >= State.gridW || cy < 0 || cy >= State.gridH) return;
    const cellVal = State.gridData[cy * State.gridW + cx];

    if (NavTab._setStartMode) {
      if (cellVal === 2) { Toast.show('Cannot set start on a wall.', 'error'); return; }
      State.navStartCell = {x:cx, y:cy};
      NavTab.onStartCellSet(cx, cy);
      render();
      return;
    }

    if (NavTab._setTargetMode) {
      const idx = cy * State.gridW + cx;
      if (State.dynamicObstacles && State.dynamicObstacles.has(idx)) {
        Toast.show('Cannot set target on a dynamic obstacle.', 'error');
        return;
      }
      if (cellVal === 2) {
        // Shake animation feedback
        Toast.show('Cannot set target on a wall.', 'error');
        return;
      }
      if (cellVal === 0) {
        Toast.show('Cannot set target on an unknown cell.', 'error');
        return;
      }
      State.navTargetCell = {x:cx, y:cy};
      NavTab.onTargetCellSet(cx, cy);
      render();
      return;
    }
  }

  function showCellTooltip(cx, cy, px, py) {
    const tip = document.getElementById('cell-tooltip');
    if (!tip) return;
    if (cx < 0 || cx >= State.gridW || cy < 0 || cy >= State.gridH) { hideCellTooltip(); return; }
    tip.style.display = 'block';
    tip.style.left = (px+12)+'px';
    tip.style.top  = (py+12)+'px';
    const idx = cy * State.gridW + cx;
    const v = State.gridData ? State.gridData[idx] : 0;
    const labels = ['Unknown','Free','Wall','Path'];
    let label = labels[v] || '?';
    if (State.dynamicObstacles && State.dynamicObstacles.has(idx)) label = 'Dynamic Obstacle';
    else if (State.unreachableCells && State.unreachableCells.has(idx)) label = 'Unreachable';
    tip.textContent = `(${cx},${cy}) — ${label}`;
  }
  function hideCellTooltip() {
    const tip = document.getElementById('cell-tooltip');
    if (tip) tip.style.display = 'none';
  }

  function recenterOnCar() {
    if (!canvas) return;
    const cx = State.pose.cell_x - (State.hybridOriginX || 0);
    const cy = State.pose.cell_y - (State.hybridOriginY || 0);
    const vcy = (State.gridH || 0) - 1 - cy;
    offsetX = canvas.width/2  - cx * scale;
    offsetY = canvas.height/2 - vcy * scale;
    dirty = true; scheduleRender();
  }

  function fitToMap() {
    if (!canvas || !State.gridW) return;
    const scaleX = canvas.width  / State.gridW;
    const scaleY = canvas.height / State.gridH;
    scale = Math.max(4, Math.floor(Math.min(scaleX, scaleY)));
    offsetX = (canvas.width  - State.gridW * scale) / 2;
    offsetY = (canvas.height - State.gridH * scale) / 2;
    dirty = true; scheduleRender();
  }

  function attachToTab(tabId) {
    // Move canvas DOM element between map and nav containers
    const mapContainer = document.getElementById('map-canvas-container');
    const navContainer = document.getElementById('nav-canvas-container');
    const placeholder  = document.getElementById('nav-canvas-placeholder');
    const navControls  = document.getElementById('nav-canvas-controls');
    const navLegend    = document.getElementById('nav-canvas-legend');

    if (tabId === 'map') {
      if (canvas.parentElement !== mapContainer) mapContainer.insertBefore(canvas, mapContainer.firstChild);
      if (placeholder) placeholder.style.display = 'flex';
      if (navControls) navControls.style.display = 'none';
      if (navLegend)   navLegend.style.display   = 'none';
    } else {
      if (canvas.parentElement !== navContainer) navContainer.insertBefore(canvas, navContainer.firstChild);
      if (placeholder) placeholder.style.display = 'none';
      if (navControls) navControls.style.display = 'flex';
      if (navLegend)   navLegend.style.display   = 'flex';
    }
    currentTab = tabId;
    resize();
  }

  return { init, render, recenterOnCar, fitToMap, attachToTab };
})();

/* ══════════════════════════════════════════════════════════════════════════
   §G  TAB 1 — CALIBRATION
   ══════════════════════════════════════════════════════════════════════════ */
const Calib = (() => {
  let _primitiveActive = false;
  let _activePrimitive = null;
  let _odomBefore = 0;
  let _yawBefore  = 0;
  let _configDirty = {};
  let _configApplyCallback = null;

  function updateIdleBanner() {
    const banner = document.getElementById('calib-idle-banner');
    if (!banner) return;
    const notIdle = State.mode !== 'idle';
    banner.classList.toggle('hidden', !notIdle);
    // Disable/enable primitive buttons
    const btns = document.querySelectorAll('.primitive-btn, #prim-stop');
    btns.forEach(b => {
      if (!State.isController) { b.disabled = true; return; }
      b.disabled = notIdle || _primitiveActive;
    });
  }

  function runPrimitive(cmd) {
    if (!State.isController) { Toast.show('View-only — take control to operate.', 'warn'); return; }
    if (State.mode !== 'idle') { Toast.show('Car must be in idle mode for calibration primitives.', 'warn'); return; }

    _activePrimitive = cmd;
    _odomBefore = State.telemetry.odom_m;
    _yawBefore  = State.telemetry.yaw_deg;
    _primitiveActive = true;

    // Disable all primitive buttons, show spinner on active one
    const primMap = { move_one_block:'prim-fwd', move_one_block_reverse:'prim-rev', turn_90_cw:'prim-cw', turn_90_ccw:'prim-ccw', stop:'prim-stop' };
    document.querySelectorAll('.primitive-btn, #prim-stop').forEach(b => b.disabled = true);
    const activeBtn = document.getElementById(primMap[cmd]);
    if (activeBtn) activeBtn.classList.add('loading');

    Cmd.calibCmd(cmd);
  }

  function onPrimitiveFinished() {
    if (!_primitiveActive) return;
    _primitiveActive = false;

    // Re-enable primitive buttons
    document.querySelectorAll('.primitive-btn, #prim-stop').forEach(b => {
      b.disabled = false;
      b.classList.remove('loading');
    });

    // Show measurement helper
    const helper = document.getElementById('meas-helper');
    const label  = document.getElementById('meas-label');
    const val    = document.getElementById('meas-value');
    const meas   = document.getElementById('val-odom-delta');

    if (_activePrimitive && _activePrimitive.startsWith('move')) {
      const delta = (State.telemetry.odom_m - _odomBefore).toFixed(4);
      const coast = (State.telemetry.odom_m - _odomBefore - State.config.oneblock_dist_m || 0).toFixed(4);
      label.textContent = `Commanded 1 block (${(State.config.oneblock_dist_m||0.30).toFixed(2)} m)`;
      val.innerHTML = `Travelled <strong>${Math.abs(delta)} m</strong> &nbsp; (coast ~${coast} m)`;
      if (meas) meas.textContent = delta;
      helper.classList.add('visible');
    } else if (_activePrimitive && _activePrimitive.startsWith('turn')) {
      const dyaw = (State.telemetry.yaw_deg - _yawBefore);
      let adj = dyaw;
      if (adj > 180) adj -= 360;
      if (adj < -180) adj += 360;
      label.textContent = `Commanded 90° turn`;
      val.innerHTML = `Actual yaw delta: <strong>${adj.toFixed(1)}°</strong>`;
      if (meas) meas.textContent = adj.toFixed(1);
      helper.classList.add('visible');
    }
    _activePrimitive = null;
  }

  function updateTelemetry() {
    const t = State.telemetry;
    const BAR_MAX = 4.0;
    const sensors = [
      { id:'front', val:t.us.front,       margin: t.margins?.min_safe_front || 0.20 },
      { id:'fl',    val:t.us.front_left,  margin: t.margins?.min_safe_side  || 0.10 },
      { id:'fr',    val:t.us.front_right, margin: t.margins?.min_safe_side  || 0.10 },
      { id:'left',  val:t.us.left,        margin: t.margins?.min_safe_side  || 0.10 },
      { id:'right', val:t.us.right,       margin: t.margins?.min_safe_side  || 0.10 },
    ];
    sensors.forEach(s => {
      const fill = document.getElementById(`bar-${s.id}`);
      const valEl = document.getElementById(`val-${s.id}`);
      if (!fill || !valEl) return;
      const v = s.val;
      const isOpen = v >= 9.5;
      const isWall = v <= 0.02;
      const pct = Math.min(100, (v / BAR_MAX) * 100);
      fill.style.width = pct + '%';
      fill.classList.toggle('danger', !isOpen && v < s.margin);
      if (isOpen)     { valEl.textContent='OPEN';  valEl.className='sensor-val open-tag'; }
      else if(isWall) { valEl.textContent='WALL';  valEl.className='sensor-val wall-tag'; }
      else            { valEl.textContent=v.toFixed(2)+'m'; valEl.className='sensor-val'; }
    });

    // Compass (negated because SVG +Y points downward, whereas REP-103/gyro yaw has +Z CCW)
    const needle = document.getElementById('compass-needle');
    if (needle) needle.setAttribute('transform', `rotate(${-(t.yaw_deg||0)},36,36)`);
    const yd = document.getElementById('val-yaw-deg');
    const yr = document.getElementById('val-yaw-rad');
    if (yd) yd.textContent = (t.yaw_deg||0).toFixed(1);
    if (yr) yr.textContent = (t.yaw_rad||0).toFixed(3);

    // Odom
    setEl('val-odom', (t.odom_m||0).toFixed(3));
    setEl('val-enc-l', (t.enc_ticks?.right||0).toString());
    setEl('val-enc-r', (t.enc_ticks?.left||0).toString());
    setEl('val-cmd-lin', (t.cmd?.lin||0).toFixed(3));
    setEl('val-cmd-ang', (t.cmd?.ang||0).toFixed(3));

    // Effective margins
    const m = t.margins || {};
    setEl('marg-front', m.min_safe_front!=null ? m.min_safe_front.toFixed(3)+' m' : '—');
    setEl('marg-side',  m.min_safe_side !=null ? m.min_safe_side.toFixed(3)+' m'  : '—');
    setEl('marg-brake', m.brake         !=null ? m.brake.toFixed(3)+' m'          : '—');
    setEl('marg-rev-brake', m.rev_brake !=null ? m.rev_brake.toFixed(3)+' m'      : '—');
  }

  /* ── Config Editor ─────────────────────────────────────────────────────── */
  function renderConfigEditor() {
    const container = document.getElementById('config-editor-groups');
    if (!container) return;
    container.innerHTML = '';

    CONFIG_GROUPS.forEach(group => {
      const div = document.createElement('div');
      div.className = 'config-group open';
      div.id = `cfg-group-${group.id}`;

      const header = document.createElement('div');
      header.className = 'config-group-header';
      header.innerHTML = `<span>${group.icon} ${group.label}</span><span class="config-group-chevron">▾</span>`;
      header.addEventListener('click', () => div.classList.toggle('open'));

      const body = document.createElement('div');
      body.className = 'config-group-body';

      group.fields.forEach(f => {
        const row = document.createElement('div');
        row.className = 'field-row' + (f.calib ? ' calib-field' : '');
        row.id = `field-row-${f.k}`;

        const labelDiv = document.createElement('div');
        labelDiv.className = 'field-label';
        labelDiv.innerHTML = `
          <span class="field-key">${f.k}</span><span class="tooltip-wrap"><span class="tooltip-icon" tabindex="-1">?</span><span class="tooltip-text">${f.tip}</span></span>${f.calib ? '<span class="calib-badge">calibrated</span>' : ''}
        `;


        let inputEl;
        if (f.bool) {
          inputEl = document.createElement('label');
          inputEl.className = 'field-bool';
          inputEl.innerHTML = `<input type="checkbox" id="cfg-${f.k}"><span class="slider"></span>`;
          const cb = inputEl.querySelector('input');
          const rawVal = State.config[f.k];
          cb.checked = rawVal === true || rawVal === 1;
          cb.addEventListener('change', () => markDirty(f.k, cb.checked));
        } else {
          inputEl = document.createElement('input');
          inputEl.type = 'number';
          inputEl.className = 'field-input';
          inputEl.id = `cfg-${f.k}`;
          inputEl.step = 'any';
          inputEl.value = State.config[f.k] != null ? State.config[f.k] : '';
          inputEl.addEventListener('input', () => {
            markDirty(f.k, parseFloat(inputEl.value));
            inputEl.classList.toggle('dirty', inputEl.value !== String(State.config[f.k]));
            validateField(f, inputEl);
          });
        }

        const unit = document.createElement('span');
        unit.className = 'field-unit';
        unit.textContent = f.unit;

        // Wrap input + unit in their own row beneath the label
        const inputRow = document.createElement('div');
        inputRow.className = 'field-input-row';
        inputRow.appendChild(inputEl);
        inputRow.appendChild(unit);

        row.appendChild(labelDiv);
        row.appendChild(inputRow);
        body.appendChild(row);

      });

      // Group actions
      const actions = document.createElement('div');
      actions.className = 'config-group-actions';
      actions.innerHTML = `
        <button class="btn btn-sm btn-primary" onclick="Calib.applyGroup('${group.id}')">✓ Apply Group</button>
      `;
      body.appendChild(actions);

      div.appendChild(header);
      div.appendChild(body);
      container.appendChild(div);
    });
  }

  function validateField(fieldDef, input) {
    // Simple non-null check; can extend with min/max from docs/05
    const v = parseFloat(input.value);
    const invalid = isNaN(v) && !fieldDef.bool;
    input.classList.toggle('invalid', invalid);
    return !invalid;
  }

  function markDirty(key, val) {
    _configDirty[key] = val;
    // Show dirty banner
    const banner = document.getElementById('dirty-banner');
    if (banner && Object.keys(_configDirty).length > 0) banner.classList.add('visible');
  }

  function applyGroup(groupId) {
    if (!State.isController) { Toast.show('View-only — take control to operate.', 'warn'); return; }
    const group = CONFIG_GROUPS.find(g => g.id === groupId);
    if (!group) return;
    const partial = {};
    group.fields.forEach(f => {
      const el = document.getElementById(`cfg-${f.k}`);
      if (!el) return;
      if (f.bool) {
        partial[f.k] = el.checked;
      } else {
        const v = parseFloat(el.value);
        if (!isNaN(v)) partial[f.k] = v;
      }
    });
    if (Object.keys(partial).length === 0) return;
    Cmd.configApply(partial);
    _configApplyCallback = { groupId };
  }

  function applyAll() {
    if (!State.isController) { Toast.show('View-only — take control to operate.', 'warn'); return; }
    const all = {};
    CONFIG_GROUPS.forEach(group => {
      group.fields.forEach(f => {
        const el = document.getElementById(`cfg-${f.k}`);
        if (!el) return;
        if (f.bool) { all[f.k] = el.checked; }
        else {
          const v = parseFloat(el.value);
          if (!isNaN(v)) all[f.k] = v;
        }
      });
    });
    Cmd.configApply(all);
    _configDirty = {};
    const banner = document.getElementById('dirty-banner');
    if (banner) banner.classList.remove('visible');
  }

  function onConfigApplyAck(ok, msg) {
    if (ok) {
      const cb = _configApplyCallback;
      _configApplyCallback = null;
      if (cb?.groupId) {
        const grp = document.getElementById(`cfg-group-${cb.groupId}`);
        if (grp) { grp.classList.add('config-group-success'); setTimeout(()=>grp.classList.remove('config-group-success'),1000); }
      }
      setEl('cfg-status', '✓ Applied');
      _configDirty = {};
      const banner = document.getElementById('dirty-banner');
      if (banner) banner.classList.remove('visible');
    } else {
      Toast.show(`Config apply failed: ${msg}`, 'error');
    }
  }

  function loadConfigIntoEditor() {
    const chkExplore = document.getElementById('chk-explore-unknown');
    if (chkExplore && State.config.explore_unknown_enabled !== undefined) chkExplore.checked = State.config.explore_unknown_enabled;
    CONFIG_GROUPS.forEach(group => {
      group.fields.forEach(f => {
        const el = document.getElementById(`cfg-${f.k}`);
        if (!el) return;
        const v = State.config[f.k];
        if (f.bool) { el.checked = v === true || v === 1; }
        else if (v != null) { el.value = v; }
        el.classList.remove('dirty', 'invalid');
      });
    });
    _configDirty = {};
    const banner = document.getElementById('dirty-banner');
    if (banner) banner.classList.remove('visible');
  }

  function hasDirtyFields() { return Object.keys(_configDirty).length > 0; }

  function discardDirty() {
    loadConfigIntoEditor();
    _configDirty = {};
    const banner = document.getElementById('dirty-banner');
    if (banner) banner.classList.remove('visible');
  }

  return {
    get _primitiveActive() { return _primitiveActive; },
    _configDirty,
    runPrimitive, onPrimitiveFinished, updateTelemetry, updateIdleBanner,
    renderConfigEditor, loadConfigIntoEditor, applyGroup, applyAll,
    onConfigApplyAck, hasDirtyFields, discardDirty,
  };
})();


/* ══════════════════════════════════════════════════════════════════════════
   §H  TAB 2 — MAP
   ══════════════════════════════════════════════════════════════════════════ */
const MapTab = (() => {
  let _flushCount = 0;
  let _seamNoteDismissed = localStorage.getItem('seamNoteDismissed') === '1';
  let _jogConfirmShown = false;
  let _selectedMode = 'map_hybrid'; // offline vs hybrid is applied at Start, not on radio change

  function onModeChange(mode) {
    if (!State.isController) { Toast.show('View-only — take control to operate.', 'warn'); resetRadio(); return; }
    _selectedMode = mode;
    // Update radio label UI (the device mode is chosen when mapping starts — map_start{hybrid})
    document.getElementById('mode-offline-label')?.classList.toggle('selected', mode === 'map_offline');
    document.getElementById('mode-hybrid-label')?.classList.toggle('selected', mode === 'map_hybrid');
  }

  function resetRadio() {
    const curMode = State.mode;
    document.getElementById('mode-offline-label')?.classList.toggle('selected', curMode === 'map_offline');
    document.getElementById('mode-hybrid-label')?.classList.toggle('selected', curMode === 'map_hybrid');
    document.getElementById('radio-offline').checked = curMode !== 'map_hybrid';
    document.getElementById('radio-hybrid').checked  = curMode === 'map_hybrid';
  }

  function startMapping() {
    if (!State.isController) { Toast.show('View-only — take control to operate.', 'warn'); return; }
    const hybrid = (_selectedMode === 'map_hybrid');
    Cmd.mapStart(hybrid);
    if (hybrid) Toast.show('Hybrid mapping — the full map is assembled here in the browser.', 'info');
    document.getElementById('btn-map-start').disabled = true;
    document.getElementById('btn-map-stop').disabled  = false;
  }

  function toggleExplore(enabled) {
    if (!State.isController) { Toast.show('View-only \u2014 take control to operate.', 'warn'); return; }
    Cmd.updateConfig({ explore_unknown_enabled: enabled });
    Toast.show(enabled ? 'Explore Unknown: ON' : 'Explore Unknown: OFF', 'info');
  }

  function stopMapping() {
    Cmd.mapStop();
    document.getElementById('btn-map-start').disabled = false;
    document.getElementById('btn-map-stop').disabled  = true;
  }

  function updateStatusLine() {
    const stateEl = document.getElementById('mapperState');
    if (stateEl) {
      const state = (State.carState || 'IDLE').toUpperCase();
      stateEl.textContent = state;
      if (state === 'IDLE' || state === 'STOPPED') stateEl.className = 'status-value state-idle';
      else if (state === 'MOVE_FORWARD' || state === 'MOVE_DOWN') stateEl.className = 'status-value state-mapping';
      else if (state === 'CHECK_CORNER' || state === 'FIND_SPACE' || state === 'NEXT_ROW' || state === 'EXPLORE_UNKNOWN') stateEl.className = 'status-value state-planning';
      else if (state === 'RE_ENTRY_RECOVERY') stateEl.className = 'status-value state-obstacle';
      else stateEl.className = 'status-value state-idle';
    }
    
    let dir = '--';
    if (State.pose.heading_deg !== undefined) {
      const h = ((State.pose.heading_deg % 360) + 360) % 360;
      if (h < 45 || h >= 315) dir = 'RIGHT';
      else if (h < 135) dir = 'DOWN';
      else if (h < 225) dir = 'LEFT';
      else dir = 'TOP';
      setEl('mapperHeading', Math.round(State.pose.heading_deg * 10) / 10 + '°');
    } else {
      setEl('mapperHeading', '--');
    }
    const dirArrows = { 'TOP': '⬆', 'RIGHT': '➡', 'DOWN': '⬇', 'LEFT': '⬅' };
    setEl('mapperDirection', dirArrows[dir] ? `${dirArrows[dir]} ${dir}` : dir);
    
    setEl('mapperPos', (State.pose.cell_x !== undefined) ? `(${State.pose.cell_x}, ${State.pose.cell_y})` : '--');
    setEl('mapperBlocks', State.map.blocks_mapped || '0');

    let wall = 0, unk = 0, free = 0;
    if (State.gridData) {
      for (let i = 0; i < State.gridData.length; i++) {
        if (State.gridData[i] === 2) wall++;
        else if (State.gridData[i] === 1) free++;
        else unk++;
      }
    } else {
      unk = (State.config.map_size || 40) * (State.config.map_size || 40);
    }
    const total = wall + free + unk;
    const exploredPct = total > 0 ? Math.round((wall + free) / total * 100) : 0;
    
    setEl('statWall', wall);
    setEl('statFree', free);
    setEl('statUnknown', unk);
    setEl('statExplored', exploredPct + '%');
    setEl('coveragePct', exploredPct + '%');
    const pb = document.getElementById('progressFill');
    if (pb) pb.style.width = exploredPct + '%';

    // Sensors
    if (State.telemetry && State.telemetry.us) {
      const us = State.telemetry.us;
      const fmt = (v) => v !== undefined ? v.toFixed(2) + 'm' : '--';
      const pct = (v) => v !== undefined ? Math.min(100, Math.max(0, (v / 2.0) * 100)) + '%' : '0%';
      const col = (v) => (v < 0.2) ? 'var(--danger)' : (v < 0.4) ? 'var(--arrived)' : 'var(--success)';
      
      setEl('sensorFront', fmt(us.front));
      setEl('sensorFL', fmt(us.front_left));
      setEl('sensorFR', fmt(us.front_right));
      setEl('sensorLeft', fmt(us.left));
      setEl('sensorRight', fmt(us.right));
      
      const setBar = (id, val) => {
        const b = document.getElementById(id);
        if (b) { b.style.width = pct(val); b.style.background = col(val); }
      };
      setBar('sensorFrontBar', us.front);
      setBar('sensorFLBar', us.front_left);
      setBar('sensorFRBar', us.front_right);
      setBar('sensorLeftBar', us.left);
      setBar('sensorRightBar', us.right);
    }

    const ind = document.getElementById('mapper-indicator');
    if (ind) {
      const isMap = State.mode.startsWith('map');
      ind.className = 'indicator ' + (isMap ? 'indicator-active' : 'indicator-idle');
    }

    // Flush chip
    const chip = document.getElementById('flush-chip');
    if (chip) chip.classList.toggle('visible', !!State.map.flush_in_flight);
  }

  function onHybridFlush(msg) {
    _flushCount++;
    setEl('flush-count', _flushCount.toString());
    Toast.show(`Hybrid chunk ${_flushCount} flushed to server`, 'success');
    // Show seam note once
    if (!_seamNoteDismissed) {
      const note = document.getElementById('seam-note');
      if (note) note.classList.remove('hidden');
      _seamNoteDismissed = true;
      localStorage.setItem('seamNoteDismissed', '1');
    }
  }

  function onMapFull(msg) {
    const banner = document.getElementById('map-full-banner');
    if (banner) banner.classList.remove('hidden');
    Toast.show('⚠ Local map full — mapping stopped. Download the map.', 'warn');
  }

  function downloadMap() {
    // In hybrid the device only holds the small band; the full map lives in the browser (HybridMap).
    if (State.hybridActive || HybridMap.hasMap()) { HybridMap.download(); return; }
    const a = document.createElement('a');
    a.href = HTTP_BASE + '/map.txt';
    a.download = 'map.txt';
    a.click();
  }

  function triggerUpload() {
    document.getElementById('map-upload-input')?.click();
  }

  async function handleMapUpload(file) {
    const errEl = document.getElementById('map-upload-error');
    errEl.classList.remove('visible');
    const text = await file.text();
    // Validate: only ?, ., #, newlines
    if (!/^[?.#\r\n]+$/.test(text)) {
      errEl.textContent = 'Not a valid ?/./# map file.';
      errEl.classList.add('visible');
      return;
    }
    try {
      const resp = await fetch(HTTP_BASE + '/map/upload', { method:'POST', body:file });
      const json = await resp.json();
      if (json.ok) { Toast.show('Map uploaded successfully.', 'success'); }
      else { Toast.show('Map upload rejected: ' + json.msg, 'error'); }
    } catch(e) { Toast.show('Map upload failed (connection error).', 'error'); }
  }

  return { onModeChange, startMapping, stopMapping, toggleExplore, updateStatusLine, onHybridFlush, onMapFull, downloadMap, triggerUpload, handleMapUpload };
})();

/* ══════════════════════════════════════════════════════════════════════════
   §  HYBRID SERVER — accumulate streamed map chunks into the global map (docs/19).
   The car streams `map_chunk` lines (evicted band rows) in GLOBAL cell coords; we hold the
   global occupancy map here, ack each chunk (back-pressure), render it live, and on `map_done`
   run the whole-map closeOpenWalls the device no longer does, then allow download.
   ══════════════════════════════════════════════════════════════════════════ */
const HybridMap = (() => {
  let cells = new Map();                 // "x,y" -> 0/1/2
  let x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9; // bbox of known cells
  let active = false;
  let renderPending = false;
  let chunkCount = 0;

  const key = (x, y) => x + ',' + y;
  const hlog = (lvl, msg) => {
    console.log('[HYBRID]', msg);
    LogTab.append({ ts: Date.now() / 1000, level: lvl, tag: 'HYBRID', msg });
  };

  function onMeta(msg) {
    cells = new Map();
    x0 = 0; x1 = 0; y0 = 0; y1 = 0;
    cells.set("0,0", 0);
    chunkCount = 0;
    active = true; State.hybridActive = true;
    hlog('info', `Session started (band=${msg.band_cols || '?'}x3, cell=${msg.cell_size_m || 0.3}m)`);
    Toast.show('Hybrid mapping...', 'info');
    rebuild();
  }

  function onChunk(msg) {
    const n = msg.n | 0, gx = msg.gx | 0, gy = msg.gy | 0, horiz = !!msg.horiz;
    const arr = msg.cells || [];
    for (let i = 0; i < n && i < arr.length; i++) {
      const x = horiz ? gx + i : gx;
      const y = horiz ? gy : gy + i;
      const v = arr[i] | 0;
      cells.set(key(x, y), v);                    // LAST_WRITE conflict policy (docs/19 §9)
      if (v !== 0) { if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y; }
    }
    chunkCount++;
    hlog('info', `RX chunk#${msg.seq ?? chunkCount} ${horiz ? 'ROW' : 'COL'} (${gx},${gy}) n=${n} bbox=[${x0}..${x1}]x[${y0}..${y1}]`);
    if (typeof msg.seq !== 'undefined') Cmd.chunkAck(msg.seq); // release back-pressure
    scheduleRebuild();
  }

  function onRegionRequest(msg) {
    const n = msg.n | 0, gx = msg.gx | 0, gy = msg.gy | 0, horiz = !!msg.horiz;
    const out = new Array(n);
    for (let i = 0; i < n; i++) {
      const x = horiz ? gx + i : gx;
      const y = horiz ? gy : gy + i;
      out[i] = cells.get(key(x, y)) || 0;
    }
    hlog('info', `RX region_request seq=${msg.seq} ${horiz ? 'ROW' : 'COL'} (${gx},${gy}) n=${n} -> TX region_reply`);
    WS.send({ type: 'region_reply', seq: msg.seq, gx, gy, horiz, n, cells: out });
  }

  function onExplorePlanRequest(msg) {
    const sx = msg.gx | 0, sy = msg.gy | 0;
    const startDir = (typeof msg.start_dir === 'number') ? (msg.start_dir | 0) : -1;
    const frontM = Number.isFinite(msg.front_m) ? msg.front_m : 0.0;
    const pen = (State.config && State.config.explore_turn_penalty) ? (State.config.explore_turn_penalty | 0) : 3;
    const path = findNearestExplorePath(sx, sy, startDir, frontM, pen);
    if (path && path.length >= 2) {
      const goal = path[path.length - 1];
      hlog('info', `RX explore_plan_request (${sx},${sy}) dir=${startDir} F=${frontM.toFixed(2)} -> frontier=(${goal[0]},${goal[1]}) len=${path.length}`);
      WS.send({ type: 'explore_plan_reply', seq: msg.seq, done: false, path });
    } else {
      hlog('info', `RX explore_plan_request (${sx},${sy}) -> NO reachable frontier (DONE)`);
      WS.send({ type: 'explore_plan_reply', seq: msg.seq, done: true, path: [] });
    }
  }

  // 4-directional turn-weighted Dijkstra over global sparse `cells` to nearest CELL_UNKNOWN (0)
  function findNearestExplorePath(sx, sy, startDir, frontM, pen) {
    const DX = [1, -1, 0, 0], DY = [0, 0, -1, 1];
    const turnCost = (from, to) => {
      if (from < 0 || from === to) return 0;
      return ((from ^ 1) === to) ? 2 * pen : pen;
    };
    const dist = new Map();
    const pdir = new Map();
    const heap = []; // [cost, x, y, dir]
    const push = (item) => {
      heap.push(item);
      let i = heap.length - 1;
      while (i > 0) {
        const p = (i - 1) >> 1;
        if (heap[p][0] <= heap[i][0]) break;
        const tmp = heap[p]; heap[p] = heap[i]; heap[i] = tmp;
        i = p;
      }
    };
    const pop = () => {
      const top = heap[0];
      const last = heap.pop();
      if (heap.length > 0) {
        heap[0] = last;
        let i = 0;
        for (;;) {
          let l = 2 * i + 1, r = 2 * i + 2, m = i;
          if (l < heap.length && heap[l][0] < heap[m][0]) m = l;
          if (r < heap.length && heap[r][0] < heap[m][0]) m = r;
          if (m === i) break;
          const tmp = heap[m]; heap[m] = heap[i]; heap[i] = tmp;
          i = m;
        }
      }
      return top;
    };

    for (let d = 0; d < 4; d++) {
      const c = turnCost(startDir, d);
      const sk = `${sx},${sy},${d}`;
      dist.set(sk, c);
      pdir.set(sk, 255);
      push([c, sx, sy, d]);
    }

    let found = null;
    while (heap.length > 0) {
      const [pc, cx, cy, cd] = pop();
      const ck = `${cx},${cy},${cd}`;
      if (pc > (dist.get(ck) ?? 1e30)) continue;
      const cv = cells.get(key(cx, cy)) || 0;
      if (cv === 0 && !(cx === sx && cy === sy)) {
        found = [cx, cy, cd];
        break;
      }
      for (let nd = 0; nd < 4; nd++) {
        const nx = cx + DX[nd], ny = cy + DY[nd];
        const nv = cells.get(key(nx, ny)) || 0;
        if (nv === 2) continue; // WALL
        const nc = pc + 1 + turnCost(cd, nd);
        const nk = `${nx},${ny},${nd}`;
        if (nc < (dist.get(nk) ?? 1e30)) {
          dist.set(nk, nc);
          pdir.set(nk, cd);
          push([nc, nx, ny, nd]);
        }
      }
    }
    if (!found) return null;

    const rev = [];
    let [ix, iy, id] = found;
    for (;;) {
      rev.push([ix, iy]);
      const pd = pdir.get(`${ix},${iy},${id}`);
      if (pd === undefined || pd === 255) break;
      ix -= DX[id];
      iy -= DY[id];
      id = pd;
      if (rev.length > 50000) return null;
    }
    rev.reverse();

    // If going straight along startDir into UNKNOWN and front sensor confirms clear space,
    // extend the ray up to 6 cells so the car drives continuously without stopping every 0.30m.
    if (rev.length === 2 && startDir >= 0 && frontM > 0.60) {
      const dx = rev[1][0] - rev[0][0], dy = rev[1][1] - rev[0][1];
      if (dx === DX[startDir] && dy === DY[startDir]) {
        const cellM = (State.config && State.config.oneblock_dist_m) ? State.config.oneblock_dist_m : 0.30;
        const maxExtra = Math.min(5, Math.floor((frontM - 0.45) / cellM));
        let ex = rev[1][0], ey = rev[1][1];
        for (let k = 0; k < maxExtra; k++) {
          ex += dx; ey += dy;
          if ((cells.get(key(ex, ey)) || 0) !== 0) break;
          rev.push([ex, ey]);
        }
      }
    }
    return rev;
  }

  function onDone(_msg) {
    closeOpenWalls();
    active = false; State.hybridActive = false;
    rebuild();
    hlog('info', `Mapping complete: chunks=${chunkCount}, bbox=[${x0}..${x1}]x[${y0}..${y1}] (${x1 - x0 + 1}x${y1 - y0 + 1})`);
    Toast.show('Hybrid map complete.', 'success');
    const btn = document.getElementById('btn-hybrid-download');
    if (btn) btn.disabled = false;
  }

  function getTrimmedNavMap() {
    if (x1 < x0) return null;
    const W = (x1 - x0 + 1) | 0, H = (y1 - y0 + 1) | 0;
    const g = new Uint8Array(W * H);
    for (let y = 0; y < H; y++) {
      for (let x = 0; x < W; x++) {
        g[y * W + x] = cells.get(key(x + x0, y + y0)) || 0;
      }
    }
    return { w: W, h: H, cells: g };
  }

  function scheduleRebuild() {
    if (renderPending) return;
    renderPending = true;
    requestAnimationFrame(() => { renderPending = false; rebuild(); });
  }

  // Materialise cells (+1-cell margin) into State.gridData for the existing GridRenderer.
  function rebuild() {
    if (x1 < x0) return;
    const isFirst = !State.gridData;
    const ox = x0 - 1, oy = y0 - 1, W = (x1 - x0 + 3) | 0, H = (y1 - y0 + 3) | 0;
    const g = new Uint8Array(W * H); // 0 = unknown
    for (const [k, v] of cells) {
      const c = k.indexOf(',');
      const x = (+k.slice(0, c)) - ox, y = (+k.slice(c + 1)) - oy;
      if (x >= 0 && x < W && y >= 0 && y < H) g[y * W + x] = v;
    }
    State.gridData = g; State.gridW = W; State.gridH = H;
    State.hybridOriginX = ox; State.hybridOriginY = oy;
    if (isFirst) GridRenderer.recenterOnCar();
    GridRenderer.render();
  }

  // Server-side finalize the device no longer runs (docs/19 §8): seal UNKNOWN-adjacent-to-FREE.
  function closeOpenWalls() {
    if (x1 < x0) return;
    const ox = x0 - 1, oy = y0 - 1, W = (x1 - x0 + 3) | 0, H = (y1 - y0 + 3) | 0;
    const g = new Uint8Array(W * H);
    for (const [k, v] of cells) {
      const c = k.indexOf(',');
      const x = (+k.slice(0, c)) - ox, y = (+k.slice(c + 1)) - oy;
      if (x >= 0 && x < W && y >= 0 && y < H) g[y * W + x] = v;
    }
    const dx = [1, -1, 0, 0], dy = [0, 0, 1, -1];
    let ch = true;
    while (ch) {
      ch = false;
      for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
        if (g[y * W + x] !== 0) continue;
        for (let k = 0; k < 4; k++) {
          const nx = x + dx[k], ny = y + dy[k];
          if (nx < 0 || nx >= W || ny < 0 || ny >= H) continue;
          if (g[ny * W + nx] === 1) { g[y * W + x] = 2; ch = true; break; }
        }
      }
    }
    for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
      if (g[y * W + x] === 2) {
        const gx = x + ox, gy = y + oy;
        if (cells.get(key(gx, gy)) !== 2) cells.set(key(gx, gy), 2);
        if (gx < x0) x0 = gx; if (gx > x1) x1 = gx; if (gy < y0) y0 = gy; if (gy > y1) y1 = gy;
      }
    }
  }

  // Download the stitched global map as canonical ?/./# (round-trips into nav via /map/upload).
  function download() {
    if (x1 < x0) { Toast.show('No map yet.', 'warn'); return; }
    let out = '';
    for (let y = y0; y <= y1; y++) {
      let row = '';
      for (let x = x0; x <= x1; x++) { const v = cells.get(key(x, y)) || 0; row += v === 2 ? '#' : (v === 1 ? '.' : '?'); }
      out += row + '\n';
    }
    const blob = new Blob([out], { type: 'text/plain' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob); a.download = 'hybrid_map.txt'; a.click();
  }

  return {
    onMeta, onChunk, onRegionRequest, onExplorePlanRequest, onDone,
    download, getTrimmedNavMap, isActive: () => active, hasMap: () => x1 >= x0
  };
})();

/* ══════════════════════════════════════════════════════════════════════════
   §  HYBRID NAV PLANNER — browser stores the full global map (any size) and
   plans/replans 8-dir trajectories + full-coverage sweeps, while the car holds
   only a small (2r+1)x(2r+1) sliding local window.
   ══════════════════════════════════════════════════════════════════════════ */
const HybridNavPlanner = (() => {
  const DX8 = [1, 1, 0, -1, -1, -1, 0, 1];
  const DY8 = [0, -1, -1, -1, 0, 1, 1, 1];
  let active = false;
  let W = 0, H = 0;
  let grid = null;     // Uint8Array(W * H): 0=?, 1=., 2=#
  let visited = null;  // Uint8Array(W * H) for full scan
  let scanWps = [];    // [idx, ...]
  let scanIdx = 0;
  let lastGoodX = -1, lastGoodY = -1;
  let consecFailed = 0;

  const hlog = (lvl, msg) => {
    console.log('[HYBRID-NAV]', msg);
    LogTab.append({ ts: Date.now() / 1000, level: lvl, tag: 'HYBRID-NAV', msg });
  };

  function resetScanState() {
    visited = grid ? new Uint8Array(W * H) : null;
    scanWps = [];
    scanIdx = 0;
    lastGoodX = -1;
    lastGoodY = -1;
    consecFailed = 0;
  }

  function loadFromGrid(w, h, cells, fromCurrent) {
    W = w | 0; H = h | 0;
    grid = new Uint8Array(cells);
    active = true;
    resetScanState();
    State.hybridActive = false;
    State.hybridOriginX = 0;
    State.hybridOriginY = 0;
    State.gridW = W;
    State.gridH = H;
    State.gridData = new Uint8Array(grid);
    State.dynamicObstacles.clear();
    State.unreachableCells.clear();
    GridRenderer.fitToMap();
    GridRenderer.render();
    WS.send({ type: 'nav_hybrid_begin', w: W, h: H, win_r: 8, from_current: !!fromCurrent });
    hlog('info', `Loaded ${W}x${H} global map in browser (car local window=17x17)`);
  }

  function loadFromAscii(text, fromCurrent) {
    const lines = text.split(/\r?\n/).filter(l => /[?.#]/.test(l));
    if (lines.length === 0) return false;
    const cols = Math.max(...lines.map(l => l.replace(/[^?.#]/g, '').length));
    const rows = lines.length;
    if (cols <= 0 || rows <= 0) return false;
    const buf = new Uint8Array(cols * rows);
    for (let y = 0; y < rows; y++) {
      const clean = lines[y].replace(/[^?.#]/g, '');
      for (let x = 0; x < cols && x < clean.length; x++) {
        const ch = clean[x];
        buf[y * cols + x] = (ch === '.') ? 1 : (ch === '#' ? 2 : 0);
      }
    }
    loadFromGrid(cols, rows, buf, fromCurrent);
    return true;
  }

  function deactivate() {
    active = false;
    resetScanState();
  }

  function isCellFree(x, y) {
    return !!grid && x >= 0 && x < W && y >= 0 && y < H && grid[y * W + x] === 1;
  }

  function onWindowRequest(msg) {
    if (!active || !grid) return;
    const cx = msg.cx | 0, cy = msg.cy | 0, r = msg.r | 0;
    const side = 2 * r + 1;
    const out = new Array(side * side);
    for (let ly = 0; ly < side; ly++) {
      const gy = cy - r + ly;
      for (let lx = 0; lx < side; lx++) {
        const gx = cx - r + lx;
        out[ly * side + lx] = (gx >= 0 && gx < W && gy >= 0 && gy < H) ? grid[gy * W + gx] : 2;
      }
    }
    hlog('info', `RX nav_window_request center=(${cx},${cy}) r=${r} -> TX ${side}x${side}`);
    WS.send({ type: 'nav_window_reply', seq: msg.seq, cx, cy, r, cells: out });
  }

  function onCellUpdate(msg) {
    if (!active || !grid) return;
    const x = msg.x | 0, y = msg.y | 0, val = msg.val | 0;
    if (x < 0 || x >= W || y < 0 || y >= H) return;
    const idx = y * W + x;
    if (val === 3) {
      if (visited) visited[idx] = 1;
      lastGoodX = x; lastGoodY = y;
      return;
    }
    if (val === 2 && grid[idx] === 1) {
      State.dynamicObstacles.add(idx);
      State.unreachableCells.delete(idx);
      hlog('warn', `Dynamic obstacle marked WALL at (${x},${y})`);
    } else if (val === 1 && grid[idx] === 2) {
      State.dynamicObstacles.delete(idx);
      hlog('info', `Sensor escape cleared WALL->FREE at (${x},${y})`);
    }
    grid[idx] = val;
    if (State.gridData && State.gridData.length === W * H) {
      State.gridData[idx] = val;
      GridRenderer.render();
    }
  }

  function isWallAdjacent(x, y) {
    for (let d = 0; d < 8; d++) {
      const ax = x + DX8[d], ay = y + DY8[d];
      if (ax < 0 || ax >= W || ay < 0 || ay >= H) continue;
      if (grid[ay * W + ax] === 2) return true;
    }
    return false;
  }

  function diagBlocked(x, y, nx, ny, d, noDiag) {
    if (DX8[d] === 0 || DY8[d] === 0) return false;
    if (grid[y * W + (x + DX8[d])] === 2 || grid[(y + DY8[d]) * W + x] === 2) return true;
    if (noDiag && (isWallAdjacent(x, y) || isWallAdjacent(nx, ny))) return true;
    return false;
  }

  function dijkstra8(sx, sy, gx, gy, inflateCost) {
    if (sx < 0 || sx >= W || sy < 0 || sy >= H || gx < 0 || gx >= W || gy < 0 || gy >= H) return null;
    if (grid[gy * W + gx] === 2) return null;
    const sidx = sy * W + sx, gidx = gy * W + gx;
    if (sidx === gidx) return [[sx, sy]];

    const cfg = State.config || {};
    const pen = Number.isFinite(cfg.turn_penalty) ? cfg.turn_penalty : 0.5;
    const infCost = Number.isFinite(cfg.nav_inflate_cost) ? cfg.nav_inflate_cost : 2.0;
    const noDiag = !!cfg.nav_inflate_no_diag;
    const N = W * H;

    const dist = new Float32Array(N * 8);
    dist.fill(1e30);
    const pdir = new Uint8Array(N * 8);
    pdir.fill(255);

    const hCost = [];
    const hId = [];
    const push = (c, id) => {
      hCost.push(c); hId.push(id);
      let i = hCost.length - 1;
      while (i > 0) {
        const p = (i - 1) >> 1;
        if (hCost[p] <= hCost[i]) break;
        [hCost[p], hCost[i]] = [hCost[i], hCost[p]];
        [hId[p], hId[i]] = [hId[i], hId[p]];
        i = p;
      }
    };
    const pop = () => {
      const c = hCost[0], id = hId[0];
      const lc = hCost.pop(), lid = hId.pop();
      if (hCost.length > 0) {
        hCost[0] = lc; hId[0] = lid;
        let i = 0;
        for (;;) {
          let l = 2 * i + 1, r = 2 * i + 2, m = i;
          if (l < hCost.length && hCost[l] < hCost[m]) m = l;
          if (r < hCost.length && hCost[r] < hCost[m]) m = r;
          if (m === i) break;
          [hCost[m], hCost[i]] = [hCost[i], hCost[m]];
          [hId[m], hId[i]] = [hId[i], hId[m]];
          i = m;
        }
      }
      return [c, id];
    };

    for (let d = 0; d < 8; d++) {
      const nx = sx + DX8[d], ny = sy + DY8[d];
      if (nx < 0 || nx >= W || ny < 0 || ny >= H) continue;
      if (grid[ny * W + nx] !== 1) continue;
      if (diagBlocked(sx, sy, nx, ny, d, noDiag)) continue;
      let mc = (DX8[d] !== 0 && DY8[d] !== 0) ? 1.414 : 1.0;
      if (inflateCost && isWallAdjacent(nx, ny)) mc += infCost;
      const st = (ny * W + nx) * 8 + d;
      if (mc < dist[st]) {
        dist[st] = mc;
        pdir[st] = d;
        push(mc, st);
      }
    }

    let foundDir = -1;
    while (hCost.length > 0) {
      const [pc, pid] = pop();
      if (pc > dist[pid]) continue;
      const cd = pid & 7, ci = pid >> 3;
      if (ci === gidx) { foundDir = cd; break; }
      const cx = ci % W, cy = (ci / W) | 0;
      for (let d = 0; d < 8; d++) {
        const nx = cx + DX8[d], ny = cy + DY8[d];
        if (nx < 0 || nx >= W || ny < 0 || ny >= H) continue;
        if (grid[ny * W + nx] !== 1) continue;
        if (diagBlocked(cx, cy, nx, ny, d, noDiag)) continue;
        let mc = (DX8[d] !== 0 && DY8[d] !== 0) ? 1.414 : 1.0;
        if (inflateCost && isWallAdjacent(nx, ny)) mc += infCost;
        const nc = pc + mc + (d !== cd ? pen : 0);
        const st = (ny * W + nx) * 8 + d;
        if (nc < dist[st]) {
          dist[st] = nc;
          pdir[st] = cd;
          push(nc, st);
        }
      }
    }
    if (foundDir < 0) return null;

    const path = [];
    let idx = gidx, d = foundDir;
    while (idx !== sidx) {
      path.push([idx % W, (idx / W) | 0]);
      const pd = pdir[idx * 8 + d];
      const cx = idx % W, cy = (idx / W) | 0;
      idx = (cy - DY8[d]) * W + (cx - DX8[d]);
      d = pd;
      if (path.length > N) return null;
    }
    path.push([sx, sy]);
    path.reverse();
    return path;
  }

  function generateScanWaypoints(carX, carY) {
    scanWps = [];
    scanIdx = 0;
    const rowHasFree = (r) => {
      for (let x = 0; x < W; x++) if (grid[r * W + x] === 1) return true;
      return false;
    };
    let startRow = -1;
    for (let r = carY; r < H; r++) if (rowHasFree(r)) { startRow = r; break; }
    if (startRow < 0) return;

    let leftmost = W, rightmost = -1;
    for (let x = 0; x < W; x++) {
      if (grid[startRow * W + x] === 1) {
        if (x < leftmost) leftmost = x;
        if (x > rightmost) rightmost = x;
      }
    }
    const firstRight = (carX - leftmost) <= (rightmost - carX);
    if (firstRight) {
      for (let x = carX + 1; x < W; x++) if (grid[startRow * W + x] === 1) scanWps.push(startRow * W + x);
      for (let x = carX - 1; x >= 0; x--) if (grid[startRow * W + x] === 1) scanWps.push(startRow * W + x);
    } else {
      for (let x = carX - 1; x >= 0; x--) if (grid[startRow * W + x] === 1) scanWps.push(startRow * W + x);
      for (let x = carX + 1; x < W; x++) if (grid[startRow * W + x] === 1) scanWps.push(startRow * W + x);
    }
    let sweepRight = !firstRight;
    let a = startRow - 1, b = startRow + 1;
    for (;;) {
      while (a >= 0 && !rowHasFree(a)) a--;
      while (b < H && !rowHasFree(b)) b++;
      const haveA = a >= 0, haveB = b < H;
      if (!haveA && !haveB) break;
      let chosen;
      if (haveA && haveB) {
        const da = Math.abs(a - carY), db = Math.abs(b - carY);
        chosen = (da <= db) ? a-- : b++;
      } else if (haveA) chosen = a--;
      else chosen = b++;
      if (sweepRight) {
        for (let x = 0; x < W; x++) if (grid[chosen * W + x] === 1) scanWps.push(chosen * W + x);
      } else {
        for (let x = W - 1; x >= 0; x--) if (grid[chosen * W + x] === 1) scanWps.push(chosen * W + x);
      }
      sweepRight = !sweepRight;
    }
  }

  function onPlanRequest(msg) {
    if (!active || !grid) return;
    const mode = msg.mode | 0;
    const cx = msg.cx | 0, cy = msg.cy | 0;
    let tx = msg.tx | 0, ty = msg.ty | 0;

    if (mode !== 2) { // Point-to-Point
      const path = dijkstra8(cx, cy, tx, ty, true);
      if (path && path.length >= 2) {
        hlog('info', `P2P plan (${cx},${cy})->(${tx},${ty}) len=${path.length}`);
        WS.send({ type: 'nav_plan_reply', seq: msg.seq, tx, ty, path });
      } else {
        hlog('warn', `P2P plan (${cx},${cy})->(${tx},${ty}) BLOCKED`);
        WS.send({ type: 'nav_plan_reply', seq: msg.seq, blocked: true });
      }
      return;
    }

    // Full-Coverage Scan
    if (!visited) visited = new Uint8Array(W * H);
    if (cx >= 0 && cx < W && cy >= 0 && cy < H) visited[cy * W + cx] = 1;
    if (scanWps.length === 0) {
      generateScanWaypoints(cx, cy);
      hlog('info', `Generated ${scanWps.length} full-scan waypoints on ${W}x${H} map`);
    }

    // If car had an active target that was interrupted (obstacle), check if we can replan to it
    if (tx >= 0 && ty >= 0 && grid[ty * W + tx] === 1 && !visited[ty * W + tx]) {
      const path = dijkstra8(cx, cy, tx, ty, false);
      const manhattan = Math.abs(cx - tx) + Math.abs(cy - ty);
      if (path && path.length >= 2 && path.length <= manhattan + 8) {
        consecFailed = 0;
        hlog('info', `Scan replan (${cx},${cy})->(${tx},${ty}) len=${path.length}`);
        WS.send({ type: 'nav_plan_reply', seq: msg.seq, tx, ty, path });
        return;
      }
      if (path && path.length > manhattan + 8) {
        scanWps.push(ty * W + tx); // defer behind wall to end of scan
      }
      consecFailed++;
      if (consecFailed >= 3 && lastGoodX >= 0 && (cx !== lastGoodX || cy !== lastGoodY)) {
        const ret = dijkstra8(cx, cy, lastGoodX, lastGoodY, false);
        if (ret && ret.length >= 2) {
          consecFailed = 0;
          hlog('info', `Scan returning to last good (${lastGoodX},${lastGoodY})`);
          WS.send({ type: 'nav_plan_reply', seq: msg.seq, tx: lastGoodX, ty: lastGoodY, path: ret });
          return;
        }
      }
    }

    while (scanIdx < scanWps.length) {
      const idx = scanWps[scanIdx++];
      const wx = idx % W, wy = (idx / W) | 0;
      if (grid[idx] !== 1 || visited[idx]) continue;
      let segX = wx, segY = wy;
      const dx = Math.sign(segX - cx), dy = Math.sign(segY - cy);
      while (scanIdx < scanWps.length) {
        const nidx = scanWps[scanIdx];
        const nx = nidx % W, ny = (nidx / W) | 0;
        if (grid[nidx] === 1 && !visited[nidx] && (nx - segX) === dx && (ny - segY) === dy) {
          segX = nx; segY = ny;
          scanIdx++;
        } else break;
      }
      if (segX === cx && segY === cy) { visited[idx] = 1; continue; }
      const path = dijkstra8(cx, cy, segX, segY, false);
      if (path && path.length >= 2) {
        hlog('info', `Scan segment (${cx},${cy})->(${segX},${segY}) len=${path.length}`);
        WS.send({ type: 'nav_plan_reply', seq: msg.seq, tx: segX, ty: segY, path });
        return;
      }
    }

    hlog('info', 'Full-coverage scan complete');
    WS.send({ type: 'nav_plan_reply', seq: msg.seq, done: true });
  }

  return {
    loadFromGrid, loadFromAscii, deactivate, isCellFree,
    onWindowRequest, onCellUpdate, onPlanRequest,
    isActive: () => active
  };
})();

/* ══════════════════════════════════════════════════════════════════════════
   §I  TAB 3 — NAVIGATE
   ══════════════════════════════════════════════════════════════════════════ */
const NavTab = (() => {
  let _setStartMode    = false;
  let _setTargetMode   = false;
  let _jogConfirmShown = false;
  let _mapLoaded       = false;
  let _coverageMode    = false;
  let _startCellSet    = false;  // true once nav_set_start sent at least once
  let _isNavigating    = false;  // true while car is actively moving/planning

  // ── Button visibility rules ────────────────────────────────────────────────
  // Called any time state changes: map load, start set, target set, nav
  // start/stop/arrive/block, or reconnect.  Replaces the rigid activateStep()
  // model for enable/disable — step numbers remain as visual hints only.
  function refreshNavButtons() {
    const canOp = State.isController && !State.estopped && State.connected;

    // Step 1 — Load Map: always available unless navigating
    document.getElementById('btn-nav-use-current')?.toggleAttribute('disabled', !canOp || _isNavigating);
    document.getElementById('btn-nav-upload')?.toggleAttribute('disabled', !canOp || _isNavigating);

    // Step 2 — Set Start Cell: available after map loaded, not while navigating.
    // Intentionally re-clickable on subsequent runs (car physically moved etc.)
    document.getElementById('btn-nav-set-start')?.toggleAttribute('disabled', !canOp || !_mapLoaded || _isNavigating);

    // Step 3 — target tap: handled implicitly via _setTargetMode + canvas click.
    // Coverage toggle: available once start set, not while navigating.
    document.getElementById('nav-coverage-toggle')?.toggleAttribute('disabled', !canOp || !_startCellSet || _isNavigating);

    // Step 4 — Start: needs start + (target or coverage), not while already navigating.
    const canStart = canOp && _startCellSet && !_isNavigating && (_coverageMode || !!State.navTargetCell);
    document.getElementById('btn-nav-start')?.toggleAttribute('disabled', !canStart);

    // Stop: only while navigating
    document.getElementById('btn-nav-stop')?.toggleAttribute('disabled', !canOp || !_isNavigating);

    // Visual step highlights — keep the step numbers meaningful but don't
    // grey-out done steps (opacity is set by CSS .done, not pointer-events).
    // During navigation all steps show dimmed via .navigating on the container.
    const flow = document.getElementById('nav-flow-container');
    if (flow) flow.classList.toggle('nav-active', _isNavigating);

    // Show stats card once nav has been started at least once
    if (_isNavigating) {
      document.getElementById('nav-stats-card').style.display = 'block';
    }
  }

  // Keep old activateStep for first-run visual guidance (step number badges)
  function activateStep(n) {
    [1,2,3,4].forEach(i => {
      const el = document.getElementById(`nav-step-${i}`);
      if (!el) return;
      el.classList.toggle('active', i === n);
      el.classList.toggle('done',   i < n);
    });
  }

  let _hybridNav = true;

  function onHybridToggle(enabled) {
    _hybridNav = !!enabled;
  }

  async function useCurrentMap() {
    const useHy = _hybridNav || HybridMap.hasMap();
    if (useHy) {
      if (HybridMap.hasMap()) {
        const m = HybridMap.getTrimmedNavMap();
        if (m) {
          HybridNavPlanner.loadFromGrid(m.w, m.h, m.cells, true);
          _mapLoaded = true; _startCellSet = false; _isNavigating = false;
          activateStep(2);
          Toast.show(`Hybrid Nav loaded ${m.w}x${m.h} map from browser.`, 'success');
          refreshNavButtons();
          return;
        }
      }
      try {
        const resp = await fetch(HTTP_BASE + '/map.txt');
        const text = await resp.text();
        if (HybridNavPlanner.loadFromAscii(text, true)) {
          _mapLoaded = true; _startCellSet = false; _isNavigating = false;
          activateStep(2);
          Toast.show('Hybrid Nav loaded current map in browser.', 'success');
          refreshNavButtons();
          return;
        }
      } catch(e) {}
    }
    HybridNavPlanner.deactivate();
    Cmd.setMode('nav');
    _mapLoaded = true;
    _startCellSet = false;   // fresh map — start position unknown
    _isNavigating = false;
    activateStep(2);
    Toast.show('Loading current on-device map…', 'info');
    HTTP.fetchMapJson();
    refreshNavButtons();
  }

  function triggerUpload() {
    document.getElementById('nav-upload-input')?.click();
  }

  async function handleMapUpload(file) {
    const errEl = document.getElementById('nav-upload-error');
    errEl.classList.remove('visible');
    const text = await file.text();
    if (!/^[?.#\r\n]+$/.test(text)) {
      errEl.textContent = 'Not a valid ?/./# map file.';
      errEl.classList.add('visible');
      return;
    }
    if (_hybridNav) {
      if (HybridNavPlanner.loadFromAscii(text, false)) {
        _mapLoaded = true; _startCellSet = false; _isNavigating = false;
        activateStep(2);
        Toast.show('Map loaded in browser (Hybrid Nav).', 'success');
        refreshNavButtons();
      } else {
        Toast.show('Failed to parse map file.', 'error');
      }
      return;
    }
    HybridNavPlanner.deactivate();
    try {
      const resp = await fetch(HTTP_BASE + '/map/upload', { method:'POST', body:file });
      const json = await resp.json();
      if (json.ok) {
        Toast.show('Map uploaded, switching to nav mode.', 'success');
        /* the /map/upload endpoint already loaded the map AND entered nav mode server-side,
         * so we must NOT also send set_mode('nav') — that would re-adopt the mapper's map. */
        _mapLoaded = true;
        _startCellSet = false;   // fresh map — start position unknown
        _isNavigating = false;
        activateStep(2);
        HTTP.fetchMapJson();
        refreshNavButtons();
      } else { Toast.show('Upload rejected: ' + json.msg, 'error'); }
    } catch(e) { Toast.show('Upload failed (connection error).', 'error'); }
  }

  function enterSetStartMode() {
    if (!State.isController) { Toast.show('View-only.', 'warn'); return; }
    if (!_mapLoaded) { Toast.show('Load a map first.', 'warn'); return; }
    _setStartMode = true;
    _setTargetMode = false;
    Toast.show('Tap a free cell on the map to set start position.', 'info');
    document.getElementById('btn-nav-set-start').classList.add('active');
  }

  function onStartCellSet(x, y) {
    _setStartMode = false;
    _startCellSet = true;
    document.getElementById('btn-nav-set-start')?.classList.remove('active');
    const headingDeg = parseFloat(document.getElementById('nav-start-heading')?.value || '0') || 0;
    setEl('start-cell-val', `Start: (${x}, ${y}) @ ${headingDeg}°`);
    Cmd.navSetStart(x, y, headingDeg);
    activateStep(3);
    // Auto-enter target tap mode so user can immediately pick destination
    _setTargetMode = true;
    refreshNavButtons();
    Toast.show(`Start cell set to (${x}, ${y}) @ ${headingDeg}°. Now tap the target cell.`, 'success');
  }

  function onTargetCellSet(x, y) {
    _setTargetMode = false;
    State.navTargetCell = {x, y};
    document.getElementById('nav-blocked-banner')?.classList.remove('visible');
    setEl('target-cell-val', `Target: (${x}, ${y})`);
    Cmd.navSetTarget(x, y);
    activateStep(4);
    refreshNavButtons();
    Toast.show(`Target set to (${x}, ${y}).`, 'success');
  }

  function clearTarget() {
    State.navTargetCell = null;
    setEl('target-cell-val', 'No target set');
    document.getElementById('nav-blocked-banner')?.classList.remove('visible');
    activateStep(3);
    _setTargetMode = true;
    refreshNavButtons();
    GridRenderer.render();
  }

  function onCoverageToggle(enabled) {
    _coverageMode = enabled;
    const ptSection = document.getElementById('nav-obj-pt');
    if (ptSection) ptSection.style.opacity = enabled ? '0.4' : '1';
    Cmd.navCoverage(enabled);
    if (enabled) activateStep(4);
    refreshNavButtons();
  }

  function startNav() {
    if (!State.isController) { Toast.show('View-only.', 'warn'); return; }
    if (!_startCellSet) { Toast.show('Set the start cell first.', 'warn'); return; }
    if (!_coverageMode && !State.navTargetCell) { Toast.show('Set a target cell first.', 'warn'); return; }
    _isNavigating = true;
    Cmd.navStart();
    document.getElementById('nav-stats-card').style.display = 'block';
    refreshNavButtons();
  }

  function stopNav() {
    Cmd.navStop();
    _isNavigating = false;
    // Keep existing target so user can restart without re-tapping
    _setTargetMode = !!State.navTargetCell;
    refreshNavButtons();
  }

  function onArrived(msg) {
    _isNavigating = false;
    if (State.navTargetCell && State.gridW > 0) {
      const idx = State.navTargetCell.y * State.gridW + State.navTargetCell.x;
      State.unreachableCells.delete(idx);
    }
    Toast.show('🏁 Arrived! Tap a new target cell or update start if car was moved.', 'success');
    // Automatically enter target-tap mode so next destination is one tap away
    _setTargetMode = true;
    refreshNavButtons();
    // Brief re-render to flash arrived colour on grid
    if (State.navTargetCell) setTimeout(GridRenderer.render, 200);
  }

  function onBlocked(msg) {
    _isNavigating = false;
    Toast.show('⛔ No path to target.', 'error');
    const banner = document.getElementById('nav-blocked-banner');
    if (banner) banner.classList.add('visible');
    if (State.navTargetCell && State.gridW > 0) {
      const { x, y } = State.navTargetCell;
      if (x >= 0 && x < State.gridW && y >= 0 && y < State.gridH) {
        const idx = y * State.gridW + x;
        if (!State.dynamicObstacles.has(idx)) {
          State.unreachableCells.add(idx);
        }
      }
      State.navTargetCell = null;
      setEl('target-cell-val', `Unreachable: (${x}, ${y})`);
      GridRenderer.render();
    }
    // Let user tap a new target right away
    _setTargetMode = true;
    refreshNavButtons();
  }

  // Called on every status tick — also acts as a reconnect guard:
  // if the firmware reports an active nav state but _isNavigating is false
  // (e.g. page was refreshed mid-run), sync the flag and lock the UI.
  function updateStatusChips() {
    const stateEl = document.getElementById('navState');
    const state = (State.carState || 'IDLE').toUpperCase();

    if (stateEl) {
      stateEl.textContent = state;
      if (state.includes('MOVING') || state.includes('TURNING')) stateEl.className = 'status-value state-navigating';
      else if (state === 'ARRIVED') stateEl.className = 'status-value state-arrived';
      else if (state.includes('OBSTACLE') || state.includes('REPLANNING')) stateEl.className = 'status-value state-obstacle';
      else if (state.includes('PLANNING') || state.includes('FULL_SCAN')) stateEl.className = 'status-value state-planning';
      else if (state.includes('AWAITING')) stateEl.className = 'status-value state-awaiting';
      else stateEl.className = 'status-value state-idle';
    }

    // Reconnect guard: sync _isNavigating from firmware state so buttons
    // are correct even after a page refresh while the car is moving.
    const NAV_STATES = ['MOVING','TURNING','PLANNING','CORNER_ALIGN','OBSTACLE_DETECTED','REPLANNING','FULL_SCAN_PLANNING'];
    const firmwareNavigating = NAV_STATES.some(s => state.includes(s));
    if (firmwareNavigating !== _isNavigating) {
      _isNavigating = firmwareNavigating;
      if (_mapLoaded) refreshNavButtons();   // only sync buttons if map is loaded
    }

    setEl('navMode', State.mode || '--');
    setEl('carPos', (State.pose.cell_x !== undefined) ? `(${State.pose.cell_x}, ${State.pose.cell_y})` : '--');
    
    let headingArrow = '';
    if (State.pose.heading_deg !== undefined) {
      const h = ((State.pose.heading_deg % 360) + 360) % 360;
      if (h < 45 || h >= 315) headingArrow = '➡';
      else if (h < 135) headingArrow = '⬇';
      else if (h < 225) headingArrow = '⬅';
      else headingArrow = '⬆';
      setEl('carHeading', `${headingArrow} ${Math.round(h)}°`);
    } else {
      setEl('carHeading', '--');
    }

    const tgt = State.nav.target;
    setEl('navTarget', tgt ? `(${tgt.x}, ${tgt.y})` : '--');
    
    const pathLen = (State.nav.path_len !== undefined && State.nav.path_len > 0) ? State.nav.path_len : (State.nav.path ? State.nav.path.length : 0);
    setEl('navPathLen', pathLen > 0 ? pathLen : '--');

    const ind = document.getElementById('nav-indicator');
    if (ind) ind.className = 'indicator ' + (State.mode === 'nav' ? 'indicator-active' : 'indicator-idle');
  }

  // Expose state flags for GridRenderer click handler
  return {
    get _setStartMode()    { return _setStartMode;    },
    get _setTargetMode()   { return _setTargetMode;   },
    get _isNavigating()    { return _isNavigating;    },
    onHybridToggle, useCurrentMap, triggerUpload, handleMapUpload,
    enterSetStartMode, onStartCellSet, onTargetCellSet, clearTarget,
    onCoverageToggle, startNav, stopNav, onArrived, onBlocked, updateStatusChips,
    refreshNavButtons,
  };
})();

/* ══════════════════════════════════════════════════════════════════════════
   §J  TAB 4 — LOG
   ══════════════════════════════════════════════════════════════════════════ */
const LogTab = (() => {
  let _lines = [];
  let _autoScroll = true;
  let _levelFilter = 'all';
  let _tagFilter   = '';
  let _newCount    = 0;
  let _activeTab   = false;
  let _unreadWarn  = 0;

  function append(msg) {
    if (_lines.length >= LOG_MAX_LINES) _lines.shift();
    _lines.push(msg);

    // Unread warn count
    if (msg.level === 'warn') {
      _unreadWarn++;
      Shell.updateLogBadge(_unreadWarn);
    }

    if (!passesFilter(msg)) return;

    const console = document.getElementById('log-console');
    if (!console) return;

    const row = buildRow(msg);
    console.appendChild(row);

    // Trim DOM to LOG_MAX_LINES
    while (console.children.length > LOG_MAX_LINES) console.removeChild(console.firstChild);

    if (_autoScroll) {
      console.scrollTop = console.scrollHeight;
    } else {
      _newCount++;
      const pill = document.getElementById('log-new-pill');
      const cnt  = document.getElementById('log-new-count');
      if (pill) pill.classList.add('visible');
      if (cnt)  cnt.textContent = _newCount;
    }
  }

  function buildRow(msg) {
    const d = new Date(msg.ts * 1000);
    const mm = String(d.getMinutes()).padStart(2,'0');
    const ss = String(d.getSeconds()).padStart(2,'0');
    const ms = String(d.getMilliseconds()).padStart(3,'0');
    const ts = `[${mm}:${ss}.${ms}]`;

    const row = document.createElement('div');
    const isMulti = msg.msg && msg.msg.includes('\n');
    row.className = `log-row lvl-${msg.level}` + (isMulti ? ' log-multiline' : '');
    row.innerHTML = `<span class="log-ts">${ts}</span><span class="log-lvl">${msg.level.toUpperCase()}</span><span class="log-tag">[${msg.tag||''}]</span><span class="log-msg">${escHtml(msg.msg||'')}</span>`;
    return row;
  }

  function passesFilter(msg) {
    if (_levelFilter !== 'all' && msg.level !== _levelFilter) return false;
    if (_tagFilter && !((msg.tag||'').toLowerCase().includes(_tagFilter) || (msg.msg||'').toLowerCase().includes(_tagFilter))) return false;
    return true;
  }

  function redrawAll() {
    const console = document.getElementById('log-console');
    if (!console) return;
    console.innerHTML = '';
    _lines.filter(passesFilter).forEach(m => console.appendChild(buildRow(m)));
    if (_autoScroll) console.scrollTop = console.scrollHeight;
  }

  function setLevelFilter(level) {
    _levelFilter = level;
    ['all','info','warn','state'].forEach(l => {
      document.getElementById(`lf-${l}`)?.classList.toggle('active', l === level);
    });
    Cmd.logFilter(level === 'all' ? 'info' : level);
    redrawAll();
  }

  function onTagFilter(val) {
    _tagFilter = val.toLowerCase();
    redrawAll();
  }

  function toggleAutoScroll() {
    _autoScroll = !_autoScroll;
    const btn = document.getElementById('btn-log-autoscroll');
    if (btn) {
      btn.classList.toggle('btn-primary', _autoScroll);
      btn.textContent = _autoScroll ? '⬇ Auto-scroll ON' : '⬇ Auto-scroll OFF';
    }
    if (_autoScroll) jumpToBottom();
  }

  function jumpToBottom() {
    const console = document.getElementById('log-console');
    if (console) console.scrollTop = console.scrollHeight;
    _newCount = 0;
    const pill = document.getElementById('log-new-pill');
    if (pill) pill.classList.remove('visible');
  }

  function clearView() {
    _lines = [];
    const console = document.getElementById('log-console');
    if (console) console.innerHTML = '';
    _newCount = 0;
    document.getElementById('log-new-pill')?.classList.remove('visible');
  }

  function downloadLog() {
    let content = "";
    _lines.forEach(msg => {
      const d = new Date(msg.ts * 1000);
      const mm = String(d.getMinutes()).padStart(2,'0');
      const ss = String(d.getSeconds()).padStart(2,'0');
      const ms = String(d.getMilliseconds()).padStart(3,'0');
      content += `[${mm}:${ss}.${ms}] ${msg.level.toUpperCase()} [${msg.tag||''}] ${msg.msg||''}\n`;
    });
    const blob = new Blob([content], { type: 'text/plain' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = 'ultra_download.log';
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    URL.revokeObjectURL(url);
  }

  function onTabActivated() {
    _activeTab = true;
    _unreadWarn = 0;
    Shell.updateLogBadge(0);
    if (_autoScroll) jumpToBottom();
  }

  return { append, setLevelFilter, onTagFilter, toggleAutoScroll, jumpToBottom, clearView, downloadLog, onTabActivated };
})();

/* ══════════════════════════════════════════════════════════════════════════
   §K  SHELL LOGIC
   ══════════════════════════════════════════════════════════════════════════ */
const Shell = (() => {
  let _activeTab = localStorage.getItem('activeTab') || 'calib';

  function updateConnPill() {
    const pill = document.getElementById('conn-pill');
    const text = document.getElementById('conn-pill-text');
    if (!pill || !text) return;
    if (!State.connected) {
      pill.className = 'disconnected';
      // countdown set by WS manager
    } else if (State.stale) {
      pill.className = 'stale';
      text.textContent = 'Stale';
    } else {
      pill.className = 'connected';
      text.textContent = 'Connected';
    }
  }

  function updateEstop() {
    const banner  = document.getElementById('estop-banner');
    const header  = document.getElementById('shell-header');
    const clearBtn= document.getElementById('btn-clear-estop');
    if (banner) banner.classList.toggle('visible', State.estopped);
    if (header) header.classList.toggle('estop-latched', State.estopped);
    if (clearBtn) clearBtn.disabled = !State.isController;
  }

  function updateControlLock() {
    const btn   = document.getElementById('btn-ctrl-lock');
    const label = document.getElementById('role-label');
    if (btn) {
      btn.textContent = State.isController ? 'Release Control' : 'Take Control';
      btn.classList.toggle('is-controller', State.isController);
    }
    if (label) label.textContent = State.isController ? 'Controller' : 'Viewer';
    // Update all command controls
    updateAllCommandControls();
  }

  function updateAllCommandControls() {
    const canOperate = State.isController && !State.estopped && State.connected;
    // Calib primitives
    document.querySelectorAll('.primitive-btn, #prim-stop').forEach(b => b.disabled = !canOperate || State.mode !== 'idle');
    // Jog buttons
    updateJogStates();
    // Map buttons
    document.getElementById('btn-map-start')?.toggleAttribute('disabled', !canOperate);
    // Nav buttons — owned by NavTab.refreshNavButtons(); just trigger a refresh
    // so connection/estop state is reflected correctly without duplicating logic.
    NavTab.refreshNavButtons();
    // Config apply
    document.getElementById('btn-cfg-apply-all')?.toggleAttribute('disabled', !canOperate);
  }

  function updateModeBadges() {
    const mapBadge   = document.getElementById('badge-map');
    const navBadge   = document.getElementById('badge-nav');
    const bmapBadge  = document.getElementById('btab-badge-map');
    const bnavBadge  = document.getElementById('btab-badge-nav');
    const mapActive  = State.mode === 'map_offline' || State.mode === 'map_hybrid';
    const navActive  = State.mode === 'nav';
    if (mapBadge)  mapBadge.classList.toggle('visible', mapActive);
    if (navBadge)  navBadge.classList.toggle('visible', navActive);
    if (bmapBadge) { bmapBadge.classList.toggle('visible', mapActive); bmapBadge.textContent='●'; }
    if (bnavBadge) { bnavBadge.classList.toggle('visible', navActive); bnavBadge.textContent='●'; }
  }

  function updateLogBadge(count) {
    const badge   = document.getElementById('badge-log');
    const bbadge  = document.getElementById('btab-badge-log');
    if (badge) {
      badge.textContent = count > 0 ? count : '0';
      badge.classList.toggle('visible', count > 0);
    }
    if (bbadge) {
      bbadge.textContent = count > 0 ? count : '';
      bbadge.classList.toggle('visible', count > 0);
    }
  }

  function dimWidgets(dim) {
    document.getElementById('telem-card')?.classList.toggle('stale', dim && State.stale);
  }

  function switchTab(tab) {
    // Check dirty config
    if (_activeTab === 'calib' && tab !== 'calib' && Calib.hasDirtyFields()) {
      showModal('Unapplied Config Changes',
        'You have unapplied config changes. Apply or discard before switching tabs.',
        [
          { label:'Apply All',  action:()=>{ Calib.applyAll(); _doSwitchTab(tab); } },
          { label:'Discard',    action:()=>{ Calib.discardDirty(); _doSwitchTab(tab); } },
          { label:'Stay',       action:()=>{} },
        ]
      );
      return;
    }
    // Confirm map → nav switch if navigating
    if (_activeTab === 'nav' && tab === 'map' && State.nav.active) {
      showModal('Switch Away From Navigation?',
        'This will stop navigation. Switch to Map tab?',
        [
          { label:'Switch', action:()=>{ Cmd.navStop(); _doSwitchTab(tab); } },
          { label:'Cancel', action:()=>{} },
        ]
      );
      return;
    }
    _doSwitchTab(tab);
  }

  function _doSwitchTab(tab) {
    _activeTab = tab;
    localStorage.setItem('activeTab', tab);

    // Update tab strip + bottom bar
    ['calib','map','nav','log'].forEach(t => {
      document.getElementById(`tabstrip-${t}`)?.classList.toggle('active', t === tab);
      document.getElementById(`btab-${t}`)?.classList.toggle('active', t === tab);
      document.querySelector(`#tabstrip-${t}`)?.setAttribute('aria-selected', t === tab);
      document.getElementById(`panel-${t}`)?.classList.toggle('active', t === tab);
    });

    // Move canvas to correct tab
    if (tab === 'map' || tab === 'nav') {
      GridRenderer.attachToTab(tab);
      // Clear map when entering mapping view if not actively mapping
      if (tab === 'map' && State.mode !== 'map_offline' && State.mode !== 'map_hybrid') {
        State.gridData = null;
        State.gridW = 0;
        State.gridH = 0;
        GridRenderer.render();
      }
    }

    if (tab === 'log') LogTab.onTabActivated();
  }

  function init() {
    // Restore last tab
    _doSwitchTab(_activeTab);

    // E-stop buttons
    document.getElementById('btn-estop-header')?.addEventListener('click', () => Cmd.estop());
    document.getElementById('btn-reset-esp')?.addEventListener('click', () => {
      if (confirm('Reset all variables and reboot the ESP?')) Cmd.resetEsp();
    });
    document.getElementById('btn-estop-fab')?.addEventListener('click',    () => Cmd.estop());

    // Clear E-stop
    document.getElementById('btn-clear-estop')?.addEventListener('click', () => {
      showModal('Clear Emergency Stop?',
        'The car will be ready to move again. Are you sure?',
        [
          { label:'Yes, Clear', action:()=> Cmd.clearEstop() },
          { label:'Cancel',     action:()=>{} },
        ]
      );
    });

    // Control lock
    document.getElementById('btn-ctrl-lock')?.addEventListener('click', () => {
      if (State.isController) {
        Cmd.releaseControl();
      } else {
        // Hard takeover
        Cmd.takeControl();
      }
    });

    // Dirty banner
    document.getElementById('btn-dirty-apply')?.addEventListener('click',   () => Calib.applyAll());
    document.getElementById('btn-dirty-discard')?.addEventListener('click', () => Calib.discardDirty());

    // Config export
    document.getElementById('btn-cfg-export')?.addEventListener('click', async () => {
      const a = document.createElement('a');
      a.href = HTTP_BASE + '/config/export';
      a.download = 'ultra_config.json';
      a.click();
    });

    // Config import
    document.getElementById('btn-cfg-import')?.addEventListener('click', () => {
      document.getElementById('cfg-import-input')?.click();
    });
    document.getElementById('cfg-import-input')?.addEventListener('change', async (e) => {
      const file = e.target.files[0];
      if (!file) return;
      try {
        const resp = await fetch(HTTP_BASE + '/config/import', { method:'POST', body:file });
        const json = await resp.json();
        if (json.ok) {
          Toast.show('Config imported.', 'success');
          await HTTP.fetchConfig();
          Calib.loadConfigIntoEditor();
        } else { Toast.show('Config import failed: ' + json.msg, 'error'); }
      } catch(e) { Toast.show('Config import failed.', 'error'); }
      e.target.value = '';
    });

    // Config revert
    document.getElementById('btn-cfg-revert')?.addEventListener('click', async () => {
      await HTTP.fetchConfig();
      Calib.loadConfigIntoEditor();
      Toast.show('Config reverted from car.', 'info');
    });

    // Map upload
    document.getElementById('map-upload-input')?.addEventListener('change', async (e) => {
      const file = e.target.files[0];
      if (!file) return;
      await MapTab.handleMapUpload(file);
      e.target.value = '';
    });

    // Nav map upload
    document.getElementById('nav-upload-input')?.addEventListener('change', async (e) => {
      const file = e.target.files[0];
      if (!file) return;
      await NavTab.handleMapUpload(file);
      e.target.value = '';
    });

    // Switch idle from calib banner
    document.getElementById('btn-switch-idle')?.addEventListener('click', () => Cmd.setMode('idle'));

    // Config apply all
    document.getElementById('btn-cfg-apply-all')?.addEventListener('click', () => Calib.applyAll());

    // Log console scroll detection
    const logConsole = document.getElementById('log-console');
    if (logConsole) {
      logConsole.addEventListener('scroll', () => {
        const atBottom = logConsole.scrollHeight - logConsole.scrollTop <= logConsole.clientHeight + 50;
        if (atBottom) { LogTab.jumpToBottom(); }
      });
    }
  }

  return { init, updateConnPill, updateEstop, updateControlLock, updateModeBadges, updateLogBadge, dimWidgets, switchTab, _doSwitchTab };
})();

/* Expose switchTab globally for HTML onclick attributes */
const UI = { switchTab: Shell.switchTab.bind(Shell) };

/* ══════════════════════════════════════════════════════════════════════════
   HTTP HELPERS
   ══════════════════════════════════════════════════════════════════════════ */
const HTTP = {
  async fetchConfig() {
    try {
      const r = await fetch(HTTP_BASE + '/config.json');
      if (!r.ok) return;
      const cfg = await r.json();
      Object.assign(State.config, cfg);
      Calib.renderConfigEditor();
    } catch(e) { /* offline / not yet available */ }
  },

  async fetchMapJson() {
    try {
      const r = await fetch(HTTP_BASE + '/map.json');
      if (!r.ok) return;
      const data = await r.json();
      // Expected: { w, h, cells: [flat array or [{x,y,v}...]] }
      if (data.w && data.h) {
        State.gridW = data.w;
        State.gridH = data.h;
        State.gridData = new Uint8Array(data.w * data.h);
        if (Array.isArray(data.cells)) {
          if (data.cells.length === data.w * data.h && typeof data.cells[0] === 'number') {
            // Flat array
            for (let i = 0; i < data.cells.length; i++) State.gridData[i] = data.cells[i];
          } else {
            // Object array
            for (const c of data.cells) {
              if (c.x >= 0 && c.x < data.w && c.y >= 0 && c.y < data.h) {
                State.gridData[c.y * data.w + c.x] = c.v;
              }
            }
          }
        }
        GridRenderer.render();
        GridRenderer.fitToMap();
      }
    } catch(e) { /* no map yet */ }
  },

  async post(path, body) {
    try {
      await fetch(HTTP_BASE + path, { method:'POST', body: JSON.stringify(body), headers:{'Content-Type':'application/json'} });
    } catch(e) {}
  },
};

/* ══════════════════════════════════════════════════════════════════════════
   TOAST SYSTEM
   ══════════════════════════════════════════════════════════════════════════ */
const Toast = (() => {
  const MAX = 3;
  let queue = [];

  function show(msg, type='info', duration=4000) {
    const container = document.getElementById('toast-container');
    if (!container) return;

    // Trim if too many
    while (container.children.length >= MAX) {
      const first = container.firstChild;
      first.classList.remove('show');
      setTimeout(() => first.remove(), 300);
    }

    const icons = { info:'ℹ', success:'✓', error:'✕', warn:'⚠' };
    const div = document.createElement('div');
    div.className = `toast toast-${type}`;
    div.innerHTML = `<span class="toast-icon">${icons[type]||'ℹ'}</span><span class="toast-msg">${escHtml(msg)}</span><span class="toast-close" onclick="this.parentElement.remove()">✕</span>`;
    container.appendChild(div);
    requestAnimationFrame(() => div.classList.add('show'));
    setTimeout(() => {
      div.classList.remove('show');
      setTimeout(() => div.remove(), 350);
    }, duration);
  }

  return { show };
})();

/* ══════════════════════════════════════════════════════════════════════════
   MODAL SYSTEM
   ══════════════════════════════════════════════════════════════════════════ */
function showModal(title, body, actions) {
  document.getElementById('modal-title').textContent = title;
  document.getElementById('modal-body').textContent  = body;

  const overlay = document.getElementById('modal-overlay');
  const cancelBtn  = document.getElementById('modal-cancel');
  const confirmBtn = document.getElementById('modal-confirm');

  // Default two-button
  if (actions && actions.length === 2) {
    cancelBtn.textContent  = actions[0].label;
    confirmBtn.textContent = actions[1].label;
    cancelBtn.onclick  = () => { overlay.classList.remove('visible'); actions[0].action(); };
    confirmBtn.onclick = () => { overlay.classList.remove('visible'); actions[1].action(); };
  } else if (actions && actions.length >= 3) {
    // Multi-action: rebuild buttons
    const actionsDiv = overlay.querySelector('.modal-actions');
    actionsDiv.innerHTML = '';
    actions.forEach((a, i) => {
      const btn = document.createElement('button');
      btn.className = i === 0 ? 'btn btn-sm btn-primary' : 'btn btn-sm btn-outline';
      btn.textContent = a.label;
      btn.onclick = () => { overlay.classList.remove('visible'); a.action(); };
      actionsDiv.appendChild(btn);
    });
  } else {
    cancelBtn.textContent  = 'Cancel';
    confirmBtn.textContent = 'Confirm';
    cancelBtn.onclick  = () => overlay.classList.remove('visible');
    confirmBtn.onclick = () => overlay.classList.remove('visible');
  }

  overlay.classList.add('visible');
  // Click outside closes
  overlay.onclick = (e) => { if (e.target === overlay) overlay.classList.remove('visible'); };
}

/* ══════════════════════════════════════════════════════════════════════════
   JOG D-PAD SETUP
   ══════════════════════════════════════════════════════════════════════════ */
function updateJogStates() {
  const canJog = State.isController && State.connected && !State.estopped;
  document.querySelectorAll('.dpad-btn').forEach(b => b.disabled = !canJog);
}

function setupDpad(prefix, tabName) {
  const dirs = { fwd:[JOG_LIN,0], rev:[-JOG_LIN,0], left:[0, JOG_ANG], right:[0,-JOG_ANG] };
  let jogInterval = null;
  let confirmShown = localStorage.getItem(`jogConfirm_${tabName}`) === '1';

  Object.entries(dirs).forEach(([dir, [lin, ang]]) => {
    const btn = document.getElementById(`${prefix}-jog-${dir}`);
    if (!btn) return;

    const startJog = () => {
      if (!State.isController) { Toast.show('View-only — take control to operate.', 'warn'); return; }
      if (!confirmShown) {
        confirmShown = true;
        localStorage.setItem(`jogConfirm_${tabName}`, '1');
        const noteId = `${tabName}-jog-note`;
        const note = document.getElementById(noteId);
        if (note) note.classList.add('visible');
      }
      Cmd.jog(lin, ang);
      if (jogInterval) clearInterval(jogInterval);
      jogInterval = setInterval(() => Cmd.jog(lin, ang), 100);
      btn.classList.add('pressed');
    };

    const stopJog = () => {
      clearInterval(jogInterval);
      jogInterval = null;
      Cmd.jog(0, 0);
      btn.classList.remove('pressed');
    };

    btn.addEventListener('mousedown',  startJog);
    btn.addEventListener('mouseup',    stopJog);
    btn.addEventListener('mouseleave', stopJog);
    btn.addEventListener('touchstart', (e)=>{ e.preventDefault(); startJog(); }, { passive:false });
    btn.addEventListener('touchend',   (e)=>{ e.preventDefault(); stopJog();  }, { passive:false });
    btn.addEventListener('touchcancel',(e)=>{ e.preventDefault(); stopJog();  }, { passive:false });
  });
}

/* ══════════════════════════════════════════════════════════════════════════
   UTILITIES
   ══════════════════════════════════════════════════════════════════════════ */
function setEl(id, text) {
  const el = document.getElementById(id);
  if (el) el.textContent = text;
}

function escHtml(s) {
  return String(s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;').replace(/"/g,'&quot;');
}

/* Beforeunload: warn on dirty config */
window.addEventListener('beforeunload', (e) => {
  if (Calib.hasDirtyFields()) {
    e.preventDefault();
    e.returnValue = 'You have unapplied config changes. Leave anyway?';
  }
});

/* ══════════════════════════════════════════════════════════════════════════
   BOOT
   ══════════════════════════════════════════════════════════════════════════ */
document.addEventListener('DOMContentLoaded', () => {
  // Init canvas renderer
  GridRenderer.init();

  // Init shell (event listeners, restore tab, etc.)
  Shell.init();

  // Render config editor (empty until config fetched)
  Calib.renderConfigEditor();

  // Setup D-pads
  setupDpad('map', 'map');
  setupDpad('nav', 'nav');

  // Connect WebSocket
  WS.connect();

  // Show WS URL in connecting overlay
  document.getElementById('connect-ws-url').textContent = WS_URL;
});


// --- OTA Handling ---
const OTA = {
  uploadFile(input, expectedName) {
    if (!input.files || input.files.length === 0) return;
    const file = input.files[0];
    
    document.getElementById('ota-progress-container').style.display = 'block';
    document.getElementById('ota-status-text').innerText = `Uploading ${file.name}...`;
    document.getElementById('ota-percent').innerText = '0%';
    document.getElementById('ota-progress-bar').style.width = '0%';
    document.getElementById('ota-progress-bar').style.background = 'var(--primary)';
    
    const formData = new FormData();
    formData.append('update', file, file.name);
    
    const xhr = new XMLHttpRequest();
    // Use relative path for OTA so it works regardless of hostname
    xhr.open('POST', `/update`, true);
    
    xhr.upload.onprogress = (e) => {
      if (e.lengthComputable) {
        const p = Math.round((e.loaded / e.total) * 100);
        document.getElementById('ota-percent').innerText = p + '%';
        document.getElementById('ota-progress-bar').style.width = p + '%';
      }
    };
    
    xhr.onload = () => {
      if (xhr.status === 200) {
        document.getElementById('ota-status-text').innerText = 'Update successful! Rebooting...';
        document.getElementById('ota-percent').innerText = '100%';
        document.getElementById('ota-progress-bar').style.width = '100%';
        document.getElementById('ota-progress-bar').style.background = 'var(--arrived)'; // green
        // Reload after 4 seconds to allow ESP32 to restart
        setTimeout(() => window.location.reload(), 4000);
      } else {
        document.getElementById('ota-status-text').innerText = 'Update failed: ' + xhr.statusText;
        document.getElementById('ota-progress-bar').style.background = 'var(--wall)'; // red
      }
      input.value = '';
    };
    
    xhr.onerror = () => {
      document.getElementById('ota-status-text').innerText = 'Upload error (connection lost during reboot?)';
      // If it's a firmware update, it might reboot instantly and close connection, causing an error here.
      // But we requested a 100ms delay in C++ before reboot, so 200 OK should arrive first.
      document.getElementById('ota-progress-bar').style.background = 'var(--wall)';
      input.value = '';
    };
    
    xhr.send(formData);
  }
};
