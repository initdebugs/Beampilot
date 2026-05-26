// BeamPilot WebSocket client + HUD — Phase 3.
// Decodes the lidar_cloud_b64 payload and hands it to scene.js.

import { init as initScene, updateCloud, clearCloud, updateEgoState, updateLanes, updateOpacities, updateNavigation } from './scene.js';

const WS_URL = 'ws://localhost:8765';
const RECONNECT_DELAY_MS = 2000;
const LOG_MAX = 40;

const statusEl  = document.getElementById('status');
const tickEl    = document.getElementById('tick');
const uptimeEl  = document.getElementById('uptime');
const pointsEl  = document.getElementById('points');
const lidarHzEl = document.getElementById('lidarHz');
const speedEl   = document.getElementById('speed');
const logEl     = document.getElementById('log');
const canvasEl  = document.getElementById('scene-canvas');

initScene(canvasEl);

let ws = null;
let reconnectTimer = null;

// Effective LiDAR Hz tracking
let lastLidarTs = null;
const HZ_WINDOW = 10;
const recentDeltas = [];

function log(msg) {
  const ts = new Date().toISOString().substring(11, 19);
  const div = document.createElement('div');
  div.textContent = `${ts}  ${msg}`;
  logEl.prepend(div);
  while (logEl.childElementCount > LOG_MAX) {
    logEl.removeChild(logEl.lastChild);
  }
}

function setStatus(text) {
  statusEl.textContent = text;
  statusEl.className = `val status-${text.toLowerCase()}`;
}

function formatUptime(startedAt) {
  const seconds = Math.max(0, Math.floor(Date.now() / 1000 - startedAt));
  const m = Math.floor(seconds / 60);
  const s = seconds % 60;
  return `${String(m).padStart(2, '0')}:${String(s).padStart(2, '0')}`;
}

function decodeCloud(b64) {
  const bin = atob(b64);
  const bytes = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
  return new Float32Array(bytes.buffer);
}

function updateLidarHz(ts) {
  if (lastLidarTs !== null) {
    const dt = ts - lastLidarTs;
    if (dt > 0) {
      recentDeltas.push(dt);
      while (recentDeltas.length > HZ_WINDOW) recentDeltas.shift();
    }
  }
  lastLidarTs = ts;
  if (recentDeltas.length === 0) return null;
  const avg = recentDeltas.reduce((a, b) => a + b, 0) / recentDeltas.length;
  return avg > 0 ? 1.0 / avg : null;
}

function applyStateMessage(msg) {
  tickEl.textContent = msg.tick ?? '—';
  if (msg.started_at) uptimeEl.textContent = formatUptime(msg.started_at);
  setStatus(msg.system_status ?? 'IDLE');

  // Update opacities if present
  if (typeof msg.lidar_opacity === 'number' && typeof msg.road_opacity === 'number') {
    updateOpacities(msg.lidar_opacity, msg.road_opacity);
  }

  if (msg.system_status === 'STREAMING' && msg.lidar_cloud_b64) {
    const cloud = decodeCloud(msg.lidar_cloud_b64);
    updateCloud(cloud);
    pointsEl.textContent = (msg.lidar_count ?? 0).toLocaleString();
    const hz = updateLidarHz(msg.lidar_ts);
    lidarHzEl.textContent = hz !== null ? `${hz.toFixed(1)} Hz` : '—';
  } else {
    clearCloud();
    pointsEl.textContent = '—';
    lidarHzEl.textContent = '—';
    lastLidarTs = null;
    recentDeltas.length = 0;
  }

  if (typeof msg.ego_speed_ms === 'number') {
    speedEl.textContent = `${(msg.ego_speed_ms * 3.6).toFixed(0)} km/h`;
  } else {
    speedEl.textContent = '—';
  }

  if (msg.route_lane_polylines) {
    updateLanes(msg.route_lane_polylines);
  } else {
    updateLanes([]);
  }

  updateNavigation(
    Array.isArray(msg.navigation_route) ? msg.navigation_route : [],
    msg.navigation_destination ?? null
  );

  updateEgoState(msg);
}

function send(obj) {
  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify(obj));
  } else {
    log('cannot send — WS not open');
  }
}

// Exposed for Qt sidebar button → JS bridge (Qt calls window.beamPilot.connect()).
window.beamPilot = {
  connect: () => send({ type: 'connect' }),
  disconnect: () => send({ type: 'disconnect' }),
};

function connect() {
  log(`connecting → ${WS_URL}`);
  ws = new WebSocket(WS_URL);

  ws.onopen = () => log('WS open');
  ws.onmessage = (event) => {
    try {
      const msg = JSON.parse(event.data);
      if (msg.type === 'state') applyStateMessage(msg);
    } catch (e) {
      log(`parse error: ${e.message}`);
    }
  };
  ws.onerror = () => log('WS error');
  ws.onclose = () => {
    setStatus('DISCONNECTED');
    log(`WS closed, retry in ${RECONNECT_DELAY_MS}ms`);
    clearTimeout(reconnectTimer);
    reconnectTimer = setTimeout(connect, RECONNECT_DELAY_MS);
  };
}

connect();
