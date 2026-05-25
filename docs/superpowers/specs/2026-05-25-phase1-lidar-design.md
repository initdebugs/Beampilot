# Phase 1 — 360° LiDAR View

**Date:** 2026-05-25
**Status:** ✅ Implemented and accepted. Tagged `phase-1`.
**Builds on:** Phase 0 (PyQt6 window + WebSocket heartbeat) — already complete
**Roadmap reference:** `beampilot_roadmap.md` § Phase 1

## Corrections discovered during acceptance (2026-05-25)

The implementation surfaced several facts the original design got wrong or omitted. These are now the source of truth — the older sections below have NOT been edited so the planning record remains intact, but if anything below contradicts this block, this block wins.

1. **BeamNG.tech must be launched with `-nosteam -tcom -tport 64256`.** Without these args port 64256 stays closed and `bng.open()` fails with `BNGDisconnectedError`. `tools/launch_beamng.bat` does this; document any other launch path with this requirement.
2. **Use `bng.vehicles.*`, not `bng.scenario.*`, for freeroam.** `bng.scenario.get_current()` raises `BNGValueError: No scenario loaded.` when BeamNG is in freeroam (which it always is when the player just spawns a car via the in-game UI). Freeroam-safe path:
   - `bng.vehicles.get_player_vehicle_id()` → `{"id": int, "vid": str}`
   - `bng.vehicles.get_current()` → `Dict[str, Vehicle]`
   - Then look up the player's `vid` in the dict.
3. **`bng.vehicles.get_current()` does NOT open the per-vehicle VLUA socket.** The returned `Vehicle` object has scene-graph attributes populated but `vehicle.poll_sensors()` will raise `BNGError: Not connected to the vehicle!`. Always call `vehicle.connect(bng)` (after checking `is_connected()`) before passing the Vehicle to anything that polls.
4. **`BeamNGpy(..., quit_on_close=False)` is mandatory for companion-tool use.** Without it, `bng.close()` sends a `quit_beamng` RPC and terminates the game even when we launched with `launch=False`. `quit_on_close` is independent of `launch=True/False`.
5. **`density` semantic is inverted from intuition.** BeamNGpy's docstring: `1 = very dense, 100 = sparse`. Lower number → more points per layer. The values landed at **`density=20`** (5× denser than the BeamNGpy default of 100, ~114k points/frame in West Coast USA city scenes).
6. **Final tunable values that produced the accepted result:**
   - `LIDAR_DOWNSAMPLE_STRIDE = 1` (keep every point)
   - `LIDAR_MAX_RANGE_M = 150.0` (must match `MAX_RANGE` in `scene.js` shader)
   - `LIDAR_DENSITY = 20`
   - `LIDAR_FREQUENCY_HZ = 20` (sim sample rate ceiling for 360° mode)
   - `LIDAR_POLL_INTERVAL_S = 0.05` (20 Hz target; effective end-to-end ~10 Hz with base64 encoding cost)
   - `MAX_POINTS = 500_000` in `scene.js`
   - Camera: `position=(0,-20,6)`, `lookAt=(0,8,1.5)` — Tesla-FSD chase angle
7. **Important bug fixes folded in during the run:**
   - `Orchestrator.handle_connect` now tears down a stale connection (when `sensor_loop` crashed with ERROR) before reconnecting, so RETRY works.
   - `Orchestrator` tracks a `_cancelled` flag so clicking Disconnect during CONNECTING doesn't allow a late-arriving worker result to force STREAMING.

---

---

## Goal

Drive the player vehicle manually in BeamNG.tech and watch a live 360° ego-relative point cloud rotate around the static ego in the BeamPilot window — the first sensor-fed scene, and the first "wow" demo of the project.

**Exit criterion:**
> Run BeamNG.tech → load West Coast USA → spawn a vehicle → `python -m beampilot` → click **Connect** → 360° FSD-blue point cloud appears around the (static) ego in the 3D scene, updates at ~10 Hz, fades with distance. Drive the car manually (WASD); the world translates and rotates around the static ego. Click **Disconnect** → cloud disappears, status returns to IDLE.

---

## Non-goals (deferred to later phases)

- Cameras and camera strip → Phase 2
- Lane geometry / road network → Phase 3
- Routing display → Phase 4
- Traffic lights / stop signs → Phase 5
- Object detection / tracked vehicles → Phase 6 + Phase 10
- Autonomous driving / engage button → Phase 7
- Proper GLTF ego car model → Phase 2 polish
- Free orbit camera / mouse drag → later UX phase

---

## Architecture

### File changes

**New:**

| File | Purpose |
|---|---|
| `beampilot/core/sensors.py` | LiDAR attach/detach helpers, constants |
| `beampilot/core/sensor_loop.py` | 10 Hz polling thread: ego pose + LiDAR → state |
| `beampilot/app/assets/three.min.js` | Three.js r165 vendored locally |
| `beampilot/app/assets/scene.js` | Three.js scene setup (camera, ego mesh, point cloud, ground) |

**Modified:**

| File | Change |
|---|---|
| `beampilot/core/state.py` | Add `ego_pos`, `ego_heading`, `ego_speed_ms`, `lidar_cloud_b64`, `lidar_count`, `lidar_ts`, `system_status` transitions |
| `beampilot/core/connection.py` | Add `attach_lidar()` / `detach_lidar()` helpers; broaden `get_player_vehicle()` error messages |
| `beampilot/core/websocket_srv.py` | Handle `{type:"connect"}` / `{type:"disconnect"}` control messages; bump broadcast from 1 Hz to 10 Hz; only include `lidar_*` fields when streaming |
| `beampilot/app/window.py` | Sidebar gets Connect/Disconnect button + status line + stats panel; emit signals up to `main.py` |
| `beampilot/app/main.py` | Wire sidebar signals to the sensor pipeline lifecycle |
| `beampilot/app/assets/index.html` | Replace placeholder div with a `<canvas id="scene">`; include `three.min.js` and `scene.js` |
| `beampilot/app/assets/vis.js` | Decode `lidar_cloud_b64` into a `Float32Array`; hand off to `scene.updateCloud(...)` and `scene.updateEgoState(...)` |

Phase 0 plumbing (Qt main thread, WS daemon thread, thread-safe `BeamPilotState`) stays intact.

### Module responsibilities

- **`connection.py`** — owns the `BeamNGpy` session and the player `Vehicle`. Synchronous, called from the Qt thread on Connect.
- **`sensors.py`** — pure factory: `attach_lidar(bng, vehicle) → Lidar`. No state, no threads.
- **`sensor_loop.py`** — owns the 10 Hz polling thread. On start: stores refs to `bng`, `vehicle`, `lidar`, `state`. Each tick: poll vehicle pose, poll LiDAR, transform, downsample, encode, `state.update(...)`. On stop or exception: tears itself down and resets `state.system_status` to `IDLE` or `ERROR`.
- **`state.py`** — the same thread-safe dataclass from Phase 0, with new fields. `_lock`-protected updates and snapshots.
- **`websocket_srv.py`** — broadcasts `state.snapshot()` at 10 Hz. Routes inbound `connect` / `disconnect` messages to the sidebar via a callback registered by `main.py`.
- **`app/window.py`** — pure Qt widget. Emits PyQt signals (`connectRequested`, `disconnectRequested`); subscribes to a state poller for the stats display.
- **`app/main.py`** — the orchestrator. Owns the `BeamPilotConnection`, the `SensorLoop`, the `BeamPilotState`, and the `WebSocketServer`. Wires signals between them.
- **`app/assets/scene.js`** — Three.js scene. Exports `init(canvas)`, `updateCloud(float32Array)`, `updateEgoState({speed, heading, ...})`. Independent of WebSocket logic.
- **`app/assets/vis.js`** — WebSocket client and HUD. Decodes payloads and dispatches to `scene.js`. No 3D code.

---

## Data flow

```
BeamNG.tech (Vehicle + Lidar sensor)
        │  shared memory: Nx3 float32 + Nx3 uint8 (RGB ignored in Phase 1)
        ▼
sensor_loop @ 10 Hz (daemon thread)
  1. vehicle.poll_sensors()          → ego_pos, ego_dir, ego_speed
  2. lidar.poll()                    → world-frame Nx3 cloud
  3. cloud - ego_pos                 → vehicle-translated
  4. rotate by -ego_heading (Z-axis) → ego-frame
  5. downsample every Nth point      → ~10K points
  6. .tobytes() → base64.b64encode   → ascii string
  7. state.update(
        ego_pos, ego_heading, ego_speed_ms,
        lidar_cloud_b64, lidar_count, lidar_ts,
        system_status="STREAMING")
        │
        ▼
state_broadcast @ 10 Hz (asyncio task in WS thread)
  • state.snapshot() → json.dumps → ws.send(...)
        │
        ▼ WebSocket JSON
vis.js (in WebView)
  • atob → Uint8Array.buffer → Float32Array
  • scene.updateCloud(buf)
  • scene.updateEgoState({heading, speed, ...})
  • HUD: status, points, Hz, speed, latency
```

### Threading model

| Thread | Rate | Job |
|---|---|---|
| Qt main thread | event-driven | UI, button clicks |
| `websocket` daemon thread | — | asyncio loop + WS server |
| `state_broadcast` async task | 10 Hz | snapshot + send |
| `sensor_loop` daemon thread | 10 Hz | poll vehicle + LiDAR, transform, encode, write state |

All writes to `BeamPilotState` go through `state.update(**kw)` which holds the existing lock. Reads via `state.snapshot()` return a fresh dict — no shared mutable references leak across threads.

### Lifecycle

```
IDLE
  ↓ (user clicks Connect)
CONNECTING (Qt thread: BeamNGpy.open → find vehicle → attach LiDAR → start sensor_loop)
  ↓ (success)                      ↓ (any step raises)
STREAMING                          ERROR (red message under button; auto-reset to IDLE after 5s)
  ↓ (user clicks Disconnect)
  ↓ OR (sensor_loop catches exception, e.g. BeamNG crash)
TEARDOWN (stop sensor_loop, detach LiDAR, close BeamNGpy)
  ↓
IDLE
```

The Connect handler runs on a worker `QThread` to keep the Qt event loop responsive — `bng.open()` can take ~2 seconds.

---

## LiDAR config

```python
from beamngpy.sensors import Lidar

LIDAR_CFG = dict(
    requested_update_time=0.1,         # 10 Hz BeamNGpy poll cadence
    is_using_shared_memory=True,
    is_streaming=True,
    is_360_mode=True,
    pos=(0.0, 0.0, 1.8),               # roof-mount, vehicle-relative
    dir=(0.0, 1.0, 0.0),               # +Y forward
    up=(0.0, 0.0, 1.0),                # +Z up
    vertical_resolution=64,            # 64 layers
    vertical_angle=26.9,               # default
    frequency=20,                      # in-sim LiDAR sample rate (Hz)
    horizontal_angle=360,
    max_distance=100.0,                # metres
    density=100,
    is_annotated=False,                # Phase 10 turns this on
    is_visualised=False,               # we render in our own scene
)
```

**Note on the two rates**: `frequency=20` is how often the simulator samples the LiDAR internally; `requested_update_time=0.1` is how often Python reads from the shared-memory buffer. We poll at 10 Hz but the buffer is always backed by a fresh 20 Hz sim frame — no aliasing, just a one-frame max staleness.

**Verified against BeamNGpy 1.35.1** ([`src/beamngpy/sensors/lidar.py`](https://github.com/BeamNG/BeamNGpy/blob/master/src/beamngpy/sensors/lidar.py)) — see `beampilot_roadmap.md` § Spec Doc Corrections for parameter naming (`vertical_resolution`, not `num_layers`; snake_case mode flags; no `rays_per_second`).

**Output format**: `lidar.poll()` returns `{"pointCloud": ndarray (-1, 3) float32, "colours": ndarray (-1, 3) uint8}`. Colours are ignored in Phase 1.

**Coordinate frame**: world-space. The docstring is explicit. We transform to ego-frame in Python.

---

## Coordinate transform (world → ego)

```python
import numpy as np

def world_to_ego(cloud_xyz: np.ndarray, ego_pos: np.ndarray, ego_heading_rad: float) -> np.ndarray:
    """Translate then rotate Nx3 point cloud from world to ego frame.

    Args:
        cloud_xyz: (N, 3) float32, world-space.
        ego_pos: (3,) float32, world-space ego origin.
        ego_heading_rad: yaw of the ego in radians (atan2(dir_y, dir_x)).

    Returns:
        (N, 3) float32 ego-relative points where +Y is forward, +Z up.
    """
    translated = cloud_xyz - ego_pos
    cos_h, sin_h = np.cos(-ego_heading_rad), np.sin(-ego_heading_rad)
    # 2D rotation in XY plane only; Z unchanged.
    x_rot = translated[:, 0] * cos_h - translated[:, 1] * sin_h
    y_rot = translated[:, 0] * sin_h + translated[:, 1] * cos_h
    return np.stack([x_rot, y_rot, translated[:, 2]], axis=1).astype(np.float32)
```

**Why Python-side**: doing it once on ~10K points is trivial (~0.5 ms with NumPy), and it means JS doesn't need ego pose to render the cloud — the data lands in scene-space already.

**Heading source**: `vehicle.state['dir']` is a 3-element unit vector. `heading_rad = math.atan2(dir[1], dir[0])` — Z-axis rotation, since BeamNG roads are roughly XY-planar.

---

## Downsampling

```python
LIDAR_DOWNSAMPLE_STRIDE = 4   # 1 = full, 4 = quarter, 8 = eighth

def downsample(cloud_xyz: np.ndarray, stride: int = LIDAR_DOWNSAMPLE_STRIDE) -> np.ndarray:
    return cloud_xyz[::stride]
```

Simple stride sampling. Naïve but adequate for Phase 1 — keeps even spatial coverage for a uniform 360° sweep. Voxel downsampling deferred until we hit perf walls. Knob lives in `sensors.py` so it's one constant to bump.

**Expected sizes**:
- Raw cloud: ~30K–50K points (varies with scene density)
- After stride=4: ~7.5K–12.5K points
- After base64 + JSON envelope: ~120 KB / frame
- At 10 Hz: ~1.2 MB/s on localhost — negligible

---

## Wire protocol

Same WebSocket envelope as Phase 0, with new fields. **No protocol split, no binary frames.**

### Outgoing state frame (Python → JS) — when STREAMING

```json
{
  "type": "state",
  "tick": 1234,
  "system_status": "STREAMING",
  "started_at": 1716635000.12,

  "ego_pos": [1234.5, 678.9, 12.3],
  "ego_heading": 1.5708,
  "ego_speed_ms": 12.4,

  "lidar_cloud_b64": "Vg==…base64-of-Float32Array…",
  "lidar_count": 9847,
  "lidar_ts": 1716635123.45
}
```

When `system_status != "STREAMING"`, the `lidar_*` fields are omitted entirely (saves bandwidth and tells the JS to clear the scene).

### Inbound control frames (JS → Python)

```json
{ "type": "connect" }
{ "type": "disconnect" }
```

The WS server forwards these to a registered callback in `main.py`, which routes them to the connection/sensor lifecycle.

### JS decode

```javascript
function decodeCloud(b64) {
  const bin = atob(b64);
  const bytes = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
  return new Float32Array(bytes.buffer);
}
// returns flat Float32Array [x0,y0,z0,x1,y1,z1,...] ready for BufferAttribute
```

---

## UI / UX

### Sidebar (replaces Phase 0 placeholder)

```
┌────────────────────────┐
│ BeamPilot              │
│ PHASE 1 — LIDAR        │
│                        │
│ ┌────────────────────┐ │
│ │ CONNECT TO BEAMNG  │ │  ← primary button (full width)
│ └────────────────────┘ │
│                        │
│ ── status ──           │
│ STREAMING              │  ← large, colour-coded
│                        │
│ ── live ──             │
│ points:  9 847         │  ← tabular numerics
│ lidar:   9.8 Hz        │
│ speed:   45 km/h       │
│ ws:      18 ms         │
└────────────────────────┘
```

Status colour map:
- `IDLE` — grey
- `CONNECTING` — amber, pulse animation
- `STREAMING` — cyan (`#6cf`, same as Phase 0 HUD `.connected`)
- `ERROR` — red, with one-line error message below

Connect button on error: visible "Retry" wording. On success: flips to **DISCONNECT** in secondary style.

### Main scene

Three.js canvas fills the right side (where the placeholder div was in Phase 0). HUD overlay (top-left) carries the same widget as Phase 0 with the new fields.

---

## Three.js scene composition

### Camera

```javascript
const camera = new THREE.PerspectiveCamera(55, aspect, 0.1, 300);
camera.position.set(0, -18, 12);   // 18m behind ego, 12m up
camera.lookAt(0, 5, 0);            // looking forward, slightly past ego origin
```

Fixed in Phase 1. Resize handler keeps aspect on window resize.

### Ego mesh

Stylised low-poly chamfered box, matching the cyan-blue from the mockup. Built in code (no GLTF dependency):

```javascript
function buildEgoMesh() {
  const shape = new THREE.Shape();
  // 2D footprint chamfered rectangle, ~2m wide × 4.5m long
  // (built per the mockup's ego silhouette)
  const geo = new THREE.ExtrudeGeometry(shape, { depth: 1.4, bevelEnabled: true, bevelSize: 0.1 });
  const mat = new THREE.MeshStandardMaterial({
    color: 0x3a78c4, emissive: 0x0a1a2c, metalness: 0.4, roughness: 0.6,
  });
  const mesh = new THREE.Mesh(geo, mat);
  mesh.rotation.x = -Math.PI / 2;   // lie flat on XY plane
  mesh.position.set(0, 0, 0);       // origin
  return mesh;
}
```

Lighting: one `DirectionalLight` from above-front, one soft `AmbientLight` at 0.4 intensity. Keeps the ego readable without competing with the point cloud.

### Ground reference

```javascript
const grid = new THREE.GridHelper(80, 40, 0x1a3050, 0x0e1a30);
grid.rotation.x = Math.PI / 2;        // XY plane
grid.material.transparent = true;
grid.material.opacity = 0.35;
// fade at edges: use a radial mask or simply rely on opacity + distance
scene.add(grid);
```

Subtle, dark blue-grey. Anchors the cloud spatially without competing visually.

### Point cloud

```javascript
const MAX_POINTS = 60000;   // headroom for stride=1
const cloudGeo = new THREE.BufferGeometry();
const positions = new Float32Array(MAX_POINTS * 3);
cloudGeo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
cloudGeo.setDrawRange(0, 0);

const cloudMat = new THREE.ShaderMaterial({
  uniforms: { maxRange: { value: 100.0 } },
  vertexShader: FSD_BLUE_VERT,
  fragmentShader: FSD_BLUE_FRAG,
  transparent: true,
  depthWrite: false,
});

const cloud = new THREE.Points(cloudGeo, cloudMat);
scene.add(cloud);

function updateCloud(float32Array) {
  const n = Math.min(float32Array.length / 3, MAX_POINTS);
  positions.set(float32Array.subarray(0, n * 3));
  cloudGeo.setDrawRange(0, n);
  cloudGeo.attributes.position.needsUpdate = true;
}
```

---

## Rendering style — "FSD Blue depth-fade"

Per the brainstorm choice. Compute colour and alpha per-vertex from horizontal distance.

### Vertex shader (sketch)

```glsl
uniform float maxRange;
varying float vDist;

void main() {
  // horizontal distance (XY plane) — vertical extent shouldn't dim points
  vDist = length(position.xy);
  vec4 mvPosition = modelViewMatrix * vec4(position, 1.0);
  // size attenuation: closer = bigger
  float near = clamp(1.0 - vDist / maxRange, 0.0, 1.0);
  gl_PointSize = 1.0 + near * 3.5;
  gl_Position = projectionMatrix * mvPosition;
}
```

### Fragment shader (sketch)

```glsl
uniform float maxRange;
varying float vDist;

// HSL → RGB helper omitted for brevity (standard)
vec3 hsl2rgb(vec3 hsl);

void main() {
  float near = clamp(1.0 - vDist / maxRange, 0.0, 1.0);
  // L lerps 0.38 → 0.90 as we approach
  float L = mix(0.38, 0.90, near);
  vec3 rgb = hsl2rgb(vec3(195.0 / 360.0, 0.95, L));
  float alpha = 0.35 + 0.6 * near;
  // soft round point
  vec2 uv = gl_PointCoord - 0.5;
  if (dot(uv, uv) > 0.25) discard;
  gl_FragColor = vec4(rgb, alpha);
}
```

The maths matches the mockup's `palettes.a` function exactly — same hue (195°), same saturation (95%), same lightness ramp (38→90% lerped by `near`), same alpha ramp.

### Background

```javascript
renderer.setClearColor(0x08080d);   // matches mockup radial gradient outer
// optional subtle radial gradient via a fullscreen quad — Phase 1 polish, not required
```

---

## Failure modes

| Trigger | Behaviour |
|---|---|
| BeamNG.tech not running on Connect click | `bng.open()` raises socket exception → status `ERROR` → message: "BeamNG not reachable on :64256. Is the game running?" → button reads "Retry". |
| No vehicle in scene | `get_player_vehicle()` raises `RuntimeError` → status `ERROR` → message: "No vehicle found — spawn one in BeamNG first." → button reads "Retry". |
| LiDAR attach fails | Roll back connection (`bng.close()`); status `ERROR`; message surfaces the exception text. |
| BeamNG crashes mid-stream | Next `vehicle.poll_sensors()` or `lidar.poll()` raises → `sensor_loop` catches, sets `system_status = ERROR`, calls `cleanup()`, exits. WS keeps broadcasting state without `lidar_*` fields; scene clears the cloud. |
| Vehicle deleted mid-stream | Same as above — caught at poll time. |
| WebView reload (Ctrl+R) | Server keeps state; new WS client picks up on reconnect. No backend reset. |
| User clicks Disconnect | `main.py` calls `sensor_loop.stop()` → wait for thread join (≤1 s) → `connection.detach_lidar()` → `connection.close()` → status `IDLE`. |
| User closes window | Qt exits → `main.py` `finally` block calls the same teardown → daemon threads join within timeout. |

---

## Out of scope (explicit cut)

| Feature | Phase |
|---|---|
| GLTF ego car model | 2 (polish along with camera strip) |
| Orbit / free-look camera control | Later UX phase |
| LiDAR motion trails / point persistence | Phase 1 polish (cut if behind schedule) |
| Voxel downsampling | Whenever stride sampling visibly degrades |
| Per-cluster obstacle highlighting | Phase 9 (LiDAR avoidance) |
| LiDAR annotations (semantic colours) | Phase 10 (CV perception) |
| Multi-LiDAR setup | Not planned |
| Auto-reconnect on BeamNG crash | Later UX phase |
| Headless / no-GUI mode | Out of project scope |

---

## Open questions for the implementation plan

These don't block the design but the implementation plan should resolve them:

1. **Where does `ego_heading` get computed?** In `sensor_loop` (cheapest — one `atan2` per tick) or stored as part of `vehicle.state` for later use? Recommend: compute in `sensor_loop`, store both `ego_dir` (3-vector) and `ego_heading` (radians) in `BeamPilotState` so downstream phases can use either.
2. **Stream `colours` array from LiDAR?** Phase 1 says no (annotations disabled). Confirm the field is dropped from the wire payload to save bandwidth.
3. **Initial scene render when no data has arrived yet?** Show the ego mesh + ground grid immediately on WebView load (before any WS state). Cloud appears only when first frame arrives. Recommend: yes — scene initialises in IDLE, becomes populated on `STREAMING`.
4. **Three.js r165 vendoring**: confirm we want the minified ESM build (`three.module.js`) loaded via `<script type="module">`, vs the legacy global UMD (`three.min.js`). Recommend: ESM module — cleaner imports, matches modern Three.js docs, works fine in QWebEngine.
5. **Performance budget**: target ≥ 30 fps in the Three.js scene at stride=4. Hard floor: ≥ 15 fps. If we hit the floor with stride=4, drop to stride=8 before optimising elsewhere.

---

## Acceptance test (manual)

1. Launch BeamNG.tech.
2. Load West Coast USA.
3. Spawn any road vehicle.
4. From the project directory: `python -m beampilot`.
5. Click **Connect**. Status should progress IDLE → CONNECTING → STREAMING within ~3 s.
6. Confirm: 360° cyan point cloud renders around the static ego, fading with distance. Buildings appear as denser walls; ground/road appears as a flat band.
7. Drive the car with WASD in BeamNG. Confirm: the world translates and rotates around the static ego in the BeamPilot window. The cloud updates at ~10 Hz (visible in the `lidar` HUD field).
8. Stop near a parked vehicle or static object. Confirm: it shows up as a coherent cluster in the cloud.
9. Click **Disconnect**. Status returns to IDLE; cloud clears, ego mesh and ground grid stay (per open question 3 recommendation).
10. Click **Connect** again. Re-streams cleanly.
11. Close the window. Process exits within 2 seconds, no orphan threads.
