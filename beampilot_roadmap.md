# BeamPilot — Development Roadmap

**Version:** 0.1
**Strategy:** Visualisation-first. Build a satisfying live 3D view of the world before the car ever drives itself. Each phase produces a runnable, demo-able artefact — no phase is "scaffolding only."

**Target stack** (verified against BeamNGpy GitHub, May 2026):
- BeamNG.tech **0.38.5.0** ↔ BeamNGpy **1.35.1** (per [COMPATIBILITY.md](https://github.com/BeamNG/BeamNGpy/blob/master/COMPATIBILITY.md))
- Python 3.11+, PyQt6, Three.js r165+

---

## Guiding Principle: Vis Before Drive

The reasons to build perception/visualisation before autonomy:

1. **LiDAR validates the entire data pipeline in one step.** A point cloud is the most demanding sensor (volume of data, shared-memory streaming, world↔ego coordinate transforms). If you can stream a 360° point cloud at 10 Hz from BeamNGpy through shared memory through the state object through a WebSocket into Three.js and have it look correct, then cameras, road geometry, and tracked vehicles are all the same pattern at lower bandwidth.
2. **You can debug visually.** A wrong matrix multiplication shows up as a tilted point cloud. A wrong AI behaviour shows up as "the car drove into a wall" — only after you've spent 30 minutes setting up a route.
3. **You get a demo on day ~10.** "Drive manually with live LiDAR + 6 cameras + lane lines" is already a satisfying open-source release, even before any autonomy.
4. **BeamNG's built-in AI is good enough to defer self-driving.** `vehicle.ai.drive_using_waypoints(...)` with `aggression=0.3` is most of the v0.1 driving behaviour. The interesting work is the compliance layer on top — and that work depends on the visualiser to debug it.

---

## Phase 0 — Foundations (~3–5 days)

**Goal:** A running Python process that connects to BeamNG.tech, opens a PyQt6 window with an embedded Three.js scene, and round-trips a heartbeat over WebSocket.

- [ ] `pyproject.toml` with `beamngpy==1.35.1` pinned, plus PyQt6, PyQt6-WebEngine, websockets, numpy.
- [ ] Repo skeleton per spec §15 (`beampilot/core/`, `beampilot/app/`, `lua/ge/extensions/beampilot/`).
- [ ] `connection.py`: `BeamNGpy('localhost', 64256, home=r"C:\Users\initd\Documents\BeamNG.tech.v0.38.5.0").open(launch=False)`.
- [ ] Smoke-test script that connects, prints the player vehicle's position once, and disconnects.
- [ ] `app/window.py`: QMainWindow with QWebEngineView loading a placeholder `index.html`.
- [ ] `websocket_srv.py` running on `ws://localhost:8765`, sending `{"hello": "world"}` once per second.
- [ ] `vis.js` (in WebView): connects, logs the heartbeat to the in-page console.

**Exit criterion:** `python -m beampilot` opens a window; closing the window shuts down the process cleanly. No sensors yet.

---

## Phase 1 — 360° LiDAR Visualisation (~1 week) ⭐ *Your starting point*

**Goal:** Drive the car manually in BeamNG.tech and watch a live, ego-relative 3D point cloud rotate around your car in the BeamPilot window. This is the first "wow" moment.

### Backend
- [ ] `sensors.py`: attach a single Lidar in **360 mode** with shared-memory streaming.
  - **API note:** parameters are `is_360_mode=True`, `is_using_shared_memory=True`, `is_streaming=True`, `vertical_resolution=64` (NOT `num_layers`), `frequency=20`, `horizontal_angle=360`, `max_distance=100`. There is no `rays_per_second` — throughput is `frequency × density`. (Source: [`src/beamngpy/sensors/lidar.py`](https://github.com/BeamNG/BeamNGpy/blob/master/src/beamngpy/sensors/lidar.py).)
  - Reference example: [`examples/west_coast_lidar.py`](https://github.com/BeamNG/BeamNGpy/blob/master/examples/west_coast_lidar.py) — covers all four LiDAR configurations.
- [ ] `lidar_loop` thread at 10 Hz: `lidar.poll()` returns `{"pointCloud": Nx3 float32, "colours": Nx3 uint8}` in **world space**. Subtract ego position and rotate by `-ego_heading` to get vehicle-local coords before storing in state.
- [ ] `state.py`: thread-safe `BeamPilotState` with `lidar_cloud` field (downsampled, e.g. every 4th point to keep WebSocket payloads under a few hundred KB).
- [ ] `websocket_srv.py`: 20 Hz state broadcast with point cloud as a flat list of `[x, y, z]` triples.

### Frontend (Three.js)
- [ ] Perspective camera at `(0, -18, 12)` looking forward over the ego.
- [ ] Static ego marker (just a coloured wireframe box for now — proper GLTF later).
- [ ] `THREE.Points` with a `BufferGeometry` sized to `MAX_POINTS * 3`. On each WS message, update positions and call `attributes.position.needsUpdate = true`. Use `setDrawRange()` to handle variable counts.
- [ ] Dark background (`#0d0d14`), soft grid plane at z=0 for ground reference.

**Exit criterion:** Manually drive around West Coast USA, see the LiDAR cloud track buildings/road/other cars in real time at ~10 Hz. Demo-able to friends without any explanation.

**Risks to watch for:**
- LiDAR `pos` is in **world space** per docstring — if your point cloud "drifts" with the car, you forgot the ego subtraction.
- Shared memory only works when BeamNG.tech and Python are on the same Windows machine. No WSL.

---

## Phase 2 — 6-Camera Strip + Proper Ego Model (~1 week)

**Goal:** The full Tesla-style horizontal strip of 6 live camera feeds above the 3D scene, plus a real car mesh.

- [ ] Attach all 6 cameras per spec §5.1 with `is_streaming=True`, `is_using_shared_memory=True`, `is_render_colours=True`. Use `stream_raw()` to get bytes (faster than `stream()` which returns PIL Images).
- [ ] `sensor_loop` thread at 20 Hz: read each camera, JPEG-encode at quality ~60, base64-encode, store in `state.camera_frames`.
- [ ] WebSocket payload now includes `camera_frames` dict. ~3.6 MB/s at 6×20Hz×30KB is fine on localhost.
- [ ] In `index.html`: 6 `<canvas>` elements above the Three.js canvas. Update on each message. Highlight the most relevant (front_wide by default).
- [ ] Replace ego wireframe with a GLTF car model in `app/assets/models/`. A simple stylised one is fine (FSD style is intentionally minimal).

**Exit criterion:** Six live camera feeds + LiDAR cloud + ego car rendered together. Drive around manually and the world looks "seen."

**Risks:**
- 6 simultaneous high-res streaming cameras + LiDAR is the heaviest GPU load in the project. If frame rate drops, lower camera resolution to 1024×576 or drop to 15 Hz before optimising elsewhere.

---

## Phase 3 — Road & Lane Geometry (~1.5 weeks)

**Goal:** White lane lines extending into 3D perspective ahead of and behind the ego, matching the actual road.

- [ ] `road_network.py`: at startup, call `bng.scenario.get_road_network(include_edges=True, drivable_only=True)`. Returns `{road_id: {edges: [{left, middle, right}, ...], ...}}`. Reference: [`examples/access_road_network.ipynb`](https://github.com/BeamNG/BeamNGpy/blob/master/examples/access_road_network.ipynb).
- [ ] **Lane count is accessible from Python directly** — `DecalRoad` objects expose `.lanes_left` and `.lanes_right` ([`src/beamngpy/scenario/road.py`](https://github.com/BeamNG/BeamNGpy/blob/master/src/beamngpy/scenario/road.py)). The Lua DecalRoad query in the spec is a *fallback* for mod maps where Python access fails. Try Python first.
- [ ] Build `LaneGraph` (per spec §6.3): for each road edge triplet `(left, middle, right)`, divide by lane count and produce per-lane polylines in world coords.
- [ ] Send only the *visible* portion (~150 m ahead, ~50 m behind ego) over WebSocket each tick.
- [ ] In Three.js: render each lane polyline as a thin `TubeGeometry` or `Line2` ribbon. Transform world → ego on the JS side using `worldToEgo(pt, egoPos, egoHeading)`.

**Exit criterion:** Drive manually down a multi-lane highway; the visualiser shows the correct number of lanes fanning into the distance, with curves following the real road geometry.

**Risks:**
- Mod maps may have missing `lanesLeft`/`lanesRight`. Default to 1+1 (bidirectional single lane).
- Coordinate frame confusion is the #1 time sink here. Pick a convention (e.g., +Y forward, +Z up, ego at origin) and stick to it everywhere.

---

## Phase 4 — Route Display (~1 week)

**Goal:** Player clicks a destination in BeamNG's in-game map; a blue lane overlay appears in the visualiser showing the planned path.

- [ ] `lua/ge/extensions/beampilot/destination_bridge.lua`: read `core_groundMarkers.routePlanner.path` and expose `M.getDestPos()` (per spec §3).
- [ ] **Smoke-test the Lua API first** with `bng.control.queue_lua_command("return type(core_groundMarkers)", response=True)`. The spec assumes this global exists in 0.38.5.0; verify before depending on it.
- [ ] `lua_bridge_loop` thread at 5 Hz: query destination, store in state.
- [ ] `router.py`: simple A* or Dijkstra over the LaneGraph from ego's nearest lane node to destination's nearest lane node.
- [ ] Render the route as a filled blue lane ribbon (extruded along the chosen lane polyline) in Three.js.
- [ ] Status bar at the bottom of the visualiser: "Distance to destination" + "Next manoeuvre" (compute next turn from route geometry).

**Exit criterion:** Pin a destination in-game → see the blue route appear in BeamPilot, updating as you drive.

---

## Phase 5 — Traffic Light & Stop Sign Visualisation (~3–5 days)

**Goal:** Coloured spheres for traffic lights at correct map positions; stop sign markers along the route. *Visualisation only* — no compliance behaviour yet.

- [ ] Lua bridge: query `core_trafficSignals.getSignals()` for nearby signals (radius 200 m). **Defensive:** wrap in `pcall` — this Lua global is not version-stable.
- [ ] Lua bridge: at startup, scan `scenetree.findClassObjects('TSStatic')` for objects whose name contains "stop" → cache stop sign positions.
- [ ] State: `signals: [{pos, state}]`, `stop_signs: [{pos}]`.
- [ ] Three.js: spheres at signal positions, coloured by state. Octagonal red plates at stop sign positions.

**Exit criterion:** Drive past a traffic light; the corresponding sphere in the vis changes colour live. Drive past a stop sign; the marker appears in the scene at the right spot.

---

## Phase 6 — Other Vehicles in the Vis (~3–5 days)

**Goal:** All AI traffic vehicles appear as 3D bounding boxes with velocity arrows.

- [ ] At startup and periodically, enumerate scene vehicles with `bng.scenario.get_scene_vehicles()`.
- [ ] For each non-ego vehicle, poll position + velocity + heading. Store in state.
- [ ] Three.js: 3D box per vehicle, `ArrowHelper` showing velocity vector. Animate smoothly between updates (interpolate over the 50 ms inter-tick).

**Exit criterion:** Spawn traffic in BeamNG; every vehicle shows up in the visualiser with a velocity arrow. Lane-change behaviour of AI traffic is visible in the vis before it's visible out the window.

---

## 🎯 Milestone 1: "Live Perception" Demo

**At this point you have:** A complete Tesla-FSD-style real-time visualisation — point cloud, six cameras, lane lines, routed path, traffic lights, other vehicles — all updating live as the player drives **manually**. This is a publishable artefact on its own and a satisfying open-source release even if the project stopped here.

Spend 2–3 days on polish: render quality, camera angle tuning during turns (subtle tilt like Tesla FSD), the controls sidebar layout, GLTF model upgrades. **Record a short demo video.** This is your insurance — even if the autonomy phases hit unexpected walls, you have a real deliverable.

---

## Phase 7 — Basic Self-Driving (~1.5 weeks)

**Goal:** Press Engage → car drives to destination using BeamNG's built-in AI. No traffic-rule compliance yet.

- [ ] `controller.py`: on Engage, query destination via Lua bridge → find nearest waypoint → `vehicle.ai.drive_using_waypoints(waypoints, aggression=0.3, drive_in_lane=True, avoid_cars=True)`.
- [ ] **API correction:** `set_speed(speed, mode='limit')` — `mode` is a kwarg, not a separate `set_speed_mode` method. There's no standalone `set_aggression` either — pass it as a kwarg to `drive_using_waypoints`. ([`src/beamngpy/api/vehicle/ai.py`](https://github.com/BeamNG/BeamNGpy/blob/master/src/beamngpy/api/vehicle/ai.py))
- [ ] Disengage: `vehicle.ai.set_mode("disabled")`. Detect player override by polling vehicle inputs and disengaging if steering input exceeds threshold.
- [ ] Status state machine: `DISENGAGED → DRIVING → ARRIVED` (arrived when distance < 5 m).
- [ ] Controls sidebar: Engage/Disengage button, status text, distance-to-destination.

**Exit criterion:** Click destination → Engage → car drives there autonomously, stays in lane, stops at destination. Ignores traffic lights for now (that's Phase 8).

**Risks:**
- `vehicle.control()` will *fight* an active AI rather than override it cleanly. To take over, always `vehicle.ai.set_mode("disabled")` first. This matters in Phase 8.

---

## Phase 8 — Traffic Rule Compliance (~1.5 weeks)

**Goal:** Car stops at red lights, full-stops at stop signs, holds 2 seconds, proceeds.

- [ ] `traffic.py`: 10 Hz loop. For each signal/sign within 80 m on the route ahead, decide `go | slow | stop`.
- [ ] Compliance override pattern: when stopping, `set_mode("disabled")` → `vehicle.control(brake=1.0)`. When releasing, re-engage `drive_using_waypoints` with the *remaining* waypoint sequence. The hand-off is the tricky bit — get this right or autonomy will stutter every intersection.
- [ ] Stop sign: 2-second hold once speed < 0.5 m/s. Use a per-sign "already-cleared" flag so you don't stop again on the second pass.
- [ ] System statuses: `STOPPING`, `WAITING`, then back to `DRIVING`.

**Exit criterion:** Drive a route with at least 2 traffic lights and 1 stop sign. Car obeys all of them correctly.

---

## Phase 9 — LiDAR Obstacle Avoidance (~1 week)

**Goal:** Emergency-brake if something appears in the lane ahead. Reuses the existing LiDAR pipeline.

- [ ] `lidar_proc.py`: ground-plane removal (z < -0.3 m), simple clustering of remaining points in a ~3 m wide × 8 m long forward corridor.
- [ ] If any cluster within 8 m ahead and ego closing speed > 2 m/s: emergency brake (override AI, brake=1.0).
- [ ] Visualiser: highlight obstacle clusters in red within the LiDAR cloud.

**Exit criterion:** Place a static obstacle (cone, parked car) in the lane; engage autonomy heading toward it. Car brakes before contact. The braking event is visible in the visualiser (red highlights → STOPPING status).

---

## Phase 10 — CV Perception (~1.5 weeks)

**Goal:** YOLOv8 object detection on the front_wide camera, with detected vehicles overlaid on the visualiser. Lane detection from camera as a redundancy layer for lane geometry.

- [ ] `models/detector.py`: YOLOv8s exported to TensorRT FP16. Run on front_wide at 10 Hz.
- [ ] Project detections to world space using camera intrinsics (computed from `field_of_view_y` per spec §5.1) + ego pose.
- [ ] Cross-reference CV detections with scene-vehicle ground truth — use this to validate the projection math.
- [ ] `models/lane_detector.py`: CLRNet or UFLDv2 on front_wide. Draw detected lane polylines as a debug overlay.

**Exit criterion:** Driving down a road, the CV-detected vehicles match (within reason) the BeamNG ground-truth vehicles already rendered. This is for *visualisation richness*, not control — keep it that way for v0.1.

---

## Phase 11 — Polish, Integration Test, Demo Video, Release (~2 weeks)

- [ ] End-to-end test: West Coast USA, 3 different destinations, full route with lights/signs/traffic. Record each.
- [ ] Settings panel: following distance slider, speed mode (at/under/over limit).
- [ ] Disengage UX: smooth handoff feel, camera tilt during lane changes, status text animations.
- [ ] README with install instructions, GIF demo, screenshot.
- [ ] License (MIT or Apache 2.0).
- [ ] Publish the demo video — primary deliverable per project doc.

---

## Risk Register

| Risk | Phase | Mitigation |
|---|---|---|
| `core_groundMarkers` or `core_trafficSignals` API drift in 0.38.5.0 | 4, 5 | Smoke-test each Lua global before depending on it; wrap in `pcall`; graceful fallback. |
| Sensor shared memory only works same-machine + same-OS | 1, 2 | Windows-only project — no WSL ever. Document this in README. |
| 6 cameras + LiDAR at 20Hz GPU-bottlenecked | 2 | Drop camera res or framerate first; lower LiDAR density second. |
| `vehicle.control()` fights active AI | 7, 8 | Always `set_mode("disabled")` before `control()`. Re-engage with remaining waypoints on release. |
| Lane count missing on mod maps | 3 | Python `DecalRoad.lanes_left/right` first, Lua query fallback, default 1+1. |
| Coordinate-frame bugs in vis | 1, 3 | Pick a convention early. Add an axis-helper widget to the scene for debugging. |
| BeamNGpy version drift on update | all | Pin exactly to 1.35.1; CI should fail if BeamNG install version doesn't match. |

---

## Spec Doc Corrections Discovered During Research

The following items in `beampilot_technical_spec.md` need updating. Applying these fixes early prevents wasted code in Phases 1, 3, 7:

| Spec claim | Reality |
|---|---|
| LiDAR `num_layers`, `rays_per_second` | Actual params: `vertical_resolution`, `frequency`, `density` |
| LiDAR mode flags `isStatic`/`isRotate` (camelCase) | Snake-case: `is_static`, `is_rotate_mode`, `is_360_mode` |
| LiDAR Nx4 with intensity | Nx3 float32 + separate Nx3 uint8 RGB; world-space coords |
| `bng.scenario.get_road_network()` location | Correct — confirmed on `bng.scenario`, not `Scenario` |
| `OpenDriveExporter` may be hallucinated | Real: `from beamngpy.tools import OpenDriveExporter` |
| `vehicle.ai.set_speed_mode(...)` | Actual: `set_speed(speed, mode='limit')` |
| `vehicle.ai.set_aggression(...)` | Not a standalone method — kwarg of `drive_using_waypoints` |
| `vehicle.control()` overrides AI | Will fight AI — disable AI first |
| `queue_lua_command` returns JSON | Returns raw Lua return value; encode/decode JSON yourself |
| BeamNGpy version 1.28 | For BeamNG.tech 0.38.5.0 → **BeamNGpy 1.35.1** |
| Classic IMU removed | Both `IMU` (legacy) and `AdvancedIMU` exist; prefer AdvancedIMU |

Recommend folding these corrections into `beampilot_technical_spec.md` v0.2 before starting Phase 1.

---

## Timeline at a Glance

| Phase | Duration | Cumulative | Output |
|---|---|---|---|
| 0 Foundations | 3–5 d | 1 wk | Empty app + heartbeat |
| 1 360° LiDAR | 1 wk | 2 wk | **First demo-able artefact** |
| 2 Cameras + ego | 1 wk | 3 wk | Tesla-style multi-cam view |
| 3 Lane geometry | 1.5 wk | 4.5 wk | Lane lines in 3D |
| 4 Routing display | 1 wk | 5.5 wk | Blue route overlay |
| 5 Lights/signs vis | 3–5 d | 6 wk | Live signal state in vis |
| 6 Tracked vehicles | 3–5 d | 6.5 wk | **🎯 Milestone 1 demo** |
| 7 Basic autonomy | 1.5 wk | 8 wk | Car drives manually-selected routes |
| 8 Rule compliance | 1.5 wk | 9.5 wk | Stops at lights/signs |
| 9 LiDAR avoidance | 1 wk | 10.5 wk | Emergency brake |
| 10 CV perception | 1.5 wk | 12 wk | YOLO overlay |
| 11 Polish + release | 2 wk | 14 wk | **🎯 Final demo video** |

~14 weeks of focused work — comfortably inside the 4-month project window from `beampilot_project.md`, with buffer for unknowns.
