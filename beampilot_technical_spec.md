# BeamPilot — Technical Specification

**Version:** 0.1 (initial)
**Stack:** Python 3.11+ · BeamNGpy · PyQt6 · Three.js · Lua (BeamNG.tech GE/VLUA)

---

## 1. System Architecture

BeamPilot is split into three layers that communicate in a clear chain:

```
┌─────────────────────────────────────────────────────────────────────┐
│  BeamNG.tech (game process)                                         │
│                                                                     │
│  ┌──────────── GE Lua VM ───────────────────────────────────────┐   │
│  │  beampilot/destination_bridge.lua                            │   │
│  │    • Reads core_groundMarkers destination position           │   │
│  │    • Exposes it via extensions.beampilot_bridge.getDestPos() │   │
│  │    • Reads core_trafficSignals state for all nearby lights   │   │
│  └──────────────────────────────────────────────────────────────┘   │
│                              ↕ BeamNGpy TCP (port 64256)            │
└─────────────────────────────────────────────────────────────────────┘
                               ↕
┌─────────────────────────────────────────────────────────────────────┐
│  BeamPilot Python Backend (beampilot/core/)                         │
│                                                                     │
│  connection.py     BeamNGpy client, sensor lifecycle                │
│  sensors.py        6x Camera + LiDAR + AdvancedIMU polling/stream   │
│  road_network.py   Lane graph built from get_road_network() +       │
│                    DecalRoad metadata at startup                     │
│  router.py         Dijkstra/A* on lane graph, waypoint sequence     │
│  traffic.py        Traffic light & stop sign state polling           │
│  controller.py     AI mode control + vehicle.control() override     │
│  perception.py     CV inference on camera frames (lane + objects)   │
│  lidar_proc.py     Point cloud filtering, obstacle extraction        │
│  state.py          Central shared state object (thread-safe)         │
│  websocket_srv.py  Sends state JSON to the GUI at ~20 Hz            │
└──────────────────────────────────────────────────────────────────────┘
                               ↕ WebSocket (localhost:8765)
┌─────────────────────────────────────────────────────────────────────┐
│  BeamPilot Companion App (beampilot/app/)                           │
│                                                                     │
│  main.py           PyQt6 application entry point                    │
│  window.py         QMainWindow layout: controls sidebar + webview   │
│  controls.py       Engage/disengage, speed, gap, status widgets     │
│  webview.py        QWebEngineView hosting the Three.js visualiser   │
│  assets/index.html Three.js BEV scene + camera strip                │
└──────────────────────────────────────────────────────────────────────┘
```

### Communication overview

| Link | Protocol | Rate | Data |
|---|---|---|---|
| BeamNG.tech ↔ BeamNGpy | TCP (port 64256) | on-demand | control, sensor poll |
| Camera sensors → Python | Shared memory | up to 60 Hz (streaming) | raw frame bytes |
| LiDAR → Python | Shared memory | ~10 Hz (360° mode) | point cloud float array |
| Python backend → GUI | WebSocket JSON | 20 Hz | scene state |
| GUI controls → Python | WebSocket JSON | on event | engage, settings |
| Lua bridge → Python | BeamNGpy `queue_lua_command` + `poll_lua_state` | 5 Hz | destination pos, signal states |

---

## 2. Technology Stack

| Layer | Technology | Reason |
|---|---|---|
| Simulation | BeamNG.tech (latest) | Required for sensor API + BeamNGpy |
| Python API | BeamNGpy (match BeamNG.tech version) | Official API, shared memory sensors |
| Backend language | Python 3.11+ | BeamNGpy is Python; async via `asyncio` |
| GUI framework | PyQt6 | Mature, QWebEngineView for Three.js embed |
| 3D visualisation | Three.js r165+ | Lesley's existing skill set; runs in QWebEngineView |
| Async server | `websockets` library | Low-latency JSON bridge to Three.js |
| CV inference | YOLOv8 (Ultralytics) via ONNX/TensorRT | Object detection on camera frames |
| Lane detection | CLRNet or UFLDv2 (ONNX export) | Forward lane segmentation |
| Point cloud | Open3D or NumPy only | LiDAR processing, obstacle clustering |
| In-game mod | BeamNG Lua (GE + VLUA) | Destination bridge only |
| Packaging | `pyproject.toml` + `pip` | Open-source release |

**Python dependencies** (key):
```
beamngpy >= 1.28          # match installed BeamNG.tech version exactly
PyQt6 >= 6.6
PyQt6-WebEngine >= 6.6
websockets >= 12.0
numpy >= 1.26
opencv-python >= 4.9
open3d >= 0.18            # optional; numpy-only fallback available
ultralytics >= 8.2        # YOLOv8 for object detection
onnxruntime-gpu >= 1.18   # inference backend
asyncio                   # stdlib
```

---

## 3. Lua Mod — Destination Bridge

**File:** `lua/ge/extensions/beampilot/destination_bridge.lua`

This is the only in-game component. It has one job: make the player-selected destination position available to the Python backend via BeamNGpy's Lua query interface.

### What it does

- On `onExtensionLoaded`: registers the extension
- On every `onUpdate` (GFX tick): reads `core_groundMarkers.routePlanner.path` and caches the final node's world position as `M.destPos`
- Exposes `M.getDestPos()` → `{x, y, z}` table (callable from BeamNGpy via `bng.queue_lua_command`)
- Reads `core_trafficSignals` controller states for all signals within 200 m of ego, stores as `M.nearbySignals` table → also queryable from Python

### Key Lua calls (GE VM)

```lua
-- get destination position
local path = core_groundMarkers.routePlanner.path
local dest = path[#path]          -- last node in player's drawn route
M.destPos = map.getMap().nodes[dest].pos

-- get ego vehicle position (for proximity checks)
local egoVeh = be:getPlayerVehicle(0)
local egoPos = egoVeh:getPosition()

-- iterate traffic signals
local signals = core_trafficSignals.getSignals()
for id, ctrl in pairs(signals) do
    local state = ctrl:getState()  -- "green" | "yellow" | "red"
    local pos   = ctrl:getPosition()
    -- store if within radius of ego
end

-- expose to Python via queueLuaCommand return value
function M.getDestPos()
    return M.destPos
end

function M.getNearbySignals()
    return M.nearbySignals
end
```

### How Python reads it

```python
# In connection.py
dest_json = bng.queue_lua_command("return extensions.beampilot_destination_bridge.getDestPos()")
signals_json = bng.queue_lua_command("return extensions.beampilot_destination_bridge.getNearbySignals()")
```

---

## 4. BeamNGpy Connection Layer

**File:** `beampilot/core/connection.py`

```python
from beamngpy import BeamNGpy, Vehicle, Scenario

class BeamPilotConnection:
    def __init__(self, beamng_home: str):
        self.bng = BeamNGpy('localhost', 64256, home=beamng_home)

    def connect(self):
        # Connects to already-running BeamNG.tech instance
        # (player has already loaded the map and spawned a vehicle)
        self.bng.open(launch=False)

    def get_player_vehicle(self) -> Vehicle:
        # Returns Vehicle object for the currently player-controlled car
        vehicles = self.bng.scenario.get_scene_vehicles()
        return vehicles['ego']   # or whichever is the player car

    def close(self):
        self.bng.close()
```

**Key design decision:** BeamPilot does NOT launch BeamNG.tech itself. The player opens BeamNG.tech, loads a level, spawns a car, and selects a destination. Then they launch BeamPilot, which connects to the already-running instance. This is supported by BeamNGpy's `launch=False` option.

---

## 5. Sensor Setup

**File:** `beampilot/core/sensors.py`

### 5.1 Six Cameras

The Camera sensor class signature is: `Camera(name, bng, vehicle, requested_update_time, pos, dir, up, resolution, field_of_view_y, near_far_planes, is_using_shared_memory, is_render_colours, is_render_annotations, is_render_depth, is_streaming)`.

Cameras are created and attached like this: `Camera('camera1', beamng, ego, requested_update_time=0.01, is_using_shared_memory=True, pos=(-0.3, 1, 2), dir=(0, -1, 0), field_of_view_y=70, near_far_planes=(0.1, 1000), resolution=(1024, 1024), is_streaming=True, is_render_annotations=True, is_render_depth=True)`.

All 6 cameras use `is_using_shared_memory=True` and `is_streaming=True` for near-zero-copy frame delivery.

```python
from beamngpy.sensors import Camera

CAMERAS = {
    'front_wide': {
        'pos': (0.0,  2.2,  0.9),
        'dir': (0.0,  1.0,  0.0),
        'fov': 100,
        'res': (1280, 720),
    },
    'front_left': {
        'pos': (-0.9, 1.6, 1.2),
        'dir': (-0.5, 0.87, 0.0),
        'fov': 70,
        'res': (1280, 720),
    },
    'front_right': {
        'pos': ( 0.9, 1.6, 1.2),
        'dir': ( 0.5, 0.87, 0.0),
        'fov': 70,
        'res': (1280, 720),
    },
    'rear_wide': {
        'pos': (0.0, -2.2, 0.9),
        'dir': (0.0, -1.0, 0.0),
        'fov': 100,
        'res': (1280, 720),
    },
    'rear_left': {
        'pos': (-0.9, -1.6, 1.2),
        'dir': (-0.5, -0.87, 0.0),
        'fov': 70,
        'res': (1280, 720),
    },
    'rear_right': {
        'pos': ( 0.9, -1.6, 1.2),
        'dir': ( 0.5, -0.87, 0.0),
        'fov': 70,
        'res': (1280, 720),
    },
}

def attach_cameras(bng, vehicle) -> dict:
    cameras = {}
    for name, cfg in CAMERAS.items():
        cam = Camera(
            name, bng, vehicle,
            requested_update_time=0.05,    # 20 Hz target
            is_using_shared_memory=True,
            is_streaming=True,
            pos=cfg['pos'],
            dir=cfg['dir'],
            field_of_view_y=cfg['fov'],
            resolution=cfg['res'],
            near_far_planes=(0.1, 200.0),
            is_render_colours=True,
            is_render_annotations=False,   # enable for debugging
            is_render_depth=False,         # enable if depth needed
        )
        cameras[name] = cam
    return cameras
```

**Camera intrinsics** (needed for IPM and BEV projection) are computed from `field_of_view_y` and resolution:
```python
def get_intrinsics(fov_y_deg: float, width: int, height: int) -> np.ndarray:
    fy = (height / 2.0) / math.tan(math.radians(fov_y_deg / 2.0))
    fx = fy  # square pixels in BeamNG
    cx, cy = width / 2.0, height / 2.0
    return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])
```

### 5.2 LiDAR

The LiDAR sensor supports three modes: Full 360 Degrees Mode (is360=True) for comprehensive rapid updates around an 'up' vector; LFO rotate mode (isRotate=True) for low-frequency directional readings; and Static Mode for fixed angle-specific readings.

Camera, LiDAR, and Radar sensor readings can now be streamed directly to shared memory in BeamNGpy using dedicated stream() functions found in the respective sensor classes.

```python
from beamngpy.sensors import Lidar

def attach_lidar(bng, vehicle) -> Lidar:
    lidar = Lidar(
        'lidar_main', bng, vehicle,
        requested_update_time=0.1,      # 10 Hz — sufficient for obstacle avoidance
        is_using_shared_memory=True,
        is_streaming=True,
        pos=(0.0, 0.0, 1.8),           # roof mount
        dir=(0.0, 1.0, 0.0),
        up=(0.0, 0.0, 1.0),
        is360=True,                     # full surround point cloud
        max_distance=100.0,             # metres
        rays_per_second=300_000,        # density
        horizontal_angle=360,
        vertical_angle=30,              # ±15° vertical sweep
        num_layers=32,                  # 32-channel equivalent
        is_visualised=False,
    )
    return lidar
```

### 5.3 Advanced IMU

The classic IMU sensor was removed. The replacement is AdvancedIMU, updated like this: `imu = AdvancedIMU(pos=(0.73, 0.51, 0.8), debug=True)` then `vehicle.sensors.attach('imu', imu)` and `readings = vehicle.sensors.poll()['imu']`.

```python
from beamngpy.sensors import AdvancedIMU

def attach_imu(bng, vehicle) -> AdvancedIMU:
    return AdvancedIMU(
        'imu', bng, vehicle,
        pos=(0.0, 0.0, 0.5),
        is_using_shared_memory=False,
        requested_update_time=0.02,    # 50 Hz
    )
```

IMU provides ego acceleration and angular velocity for dead-reckoning between GPS polls.

---

## 6. Road Network and Lane Geometry

**File:** `beampilot/core/road_network.py`

This module runs **once at startup** and builds a lane-level map from two sources:

### 6.1 BeamNGpy Road Network

BeamNGpy can export the map road network as an `.xodr` OpenDrive file. The exported road networks contain elevation and road wideness data along with junction connectivity. BeamNGpy also includes a class to analyse the road network data directly.

The function `get_road_network()` returns a dict mapping DecalRoad IDs to their metadata and edges. The older `get_roads()` function is deprecated.

```python
# Get full road network with edges (left, center, right per node)
road_network = bng.scenario.get_road_network()

# Each road: { 'drivability': float, 'speed_limit': float, 'one_way': bool,
#              'edges': [(left_pt, center_pt, right_pt), ...] }

# Optionally export as OpenDrive for offline tooling
from beamngpy.tools import OpenDriveExporter
OpenDriveExporter.export(road_network, filepath='map.xodr')
```

### 6.2 DecalRoad Scenetree (Lane Count)

`get_road_network()` gives left/center/right edge triplets for the whole road, but **not** individual lane count. Lane count comes from the DecalRoad Lua bridge:

```python
# Via Lua query to GE VM (run once at startup)
roads_lua = bng.queue_lua_command("""
    local result = {}
    local roads = scenetree.findClassObjects('DecalRoad')
    for i = 0, roads:size() - 1 do
        local road = roads:at(i)
        local id = road:getID()
        result[id] = {
            lanesLeft  = tonumber(road:getField('lanesLeft',  '')),
            lanesRight = tonumber(road:getField('lanesRight', '')),
            oneWay     = road:getField('oneWay', '') == 'true',
            flip       = road:getField('flipDirection', '') == 'true',
        }
    end
    return result
""")
```

### 6.3 Lane Graph Construction

From these two sources, `road_network.py` builds a `LaneGraph`:

```python
class LaneGraph:
    """
    Per-road, per-lane polylines in world coordinates.
    Built once at startup, used by Router and Visualiser.
    """
    def build(self, road_network: dict, decal_meta: dict):
        for road_id, road in road_network.items():
            meta = decal_meta.get(road_id, {})
            n_left  = meta.get('lanesLeft',  1)
            n_right = meta.get('lanesRight', 1)
            n_total = n_left + n_right

            lanes = []
            for edge in road['edges']:          # (left_pt, center_pt, right_pt)
                left, center, right = edge
                road_width = distance(left, right)
                lane_width = road_width / n_total
                for i in range(n_total):
                    # offset from center: negative = left side, positive = right
                    offset = (i - n_left + 0.5) * lane_width
                    # perpendicular vector to road centerline at this node
                    lane_pt = center + perpendicular(center, left, right) * offset
                    lanes[i].append(lane_pt)

            self.roads[road_id] = {
                'lanes': lanes,
                'speed_limit': road['speed_limit'],
                'one_way': road.get('one_way', False),
                'n_left': n_left,
                'n_right': n_right,
            }
```

---

## 7. Routing and AI Control

**File:** `beampilot/core/router.py` and `beampilot/core/controller.py`

### 7.1 Routing

BeamNG.tech's own nav graph pathfinding is used via the AI API rather than reimplementing A*:

```python
# Get destination from Lua bridge (player's map pin)
dest_pos = query_lua_dest()    # returns (x, y, z)

# Find nearest waypoint name to destination position
# (BeamNG waypoints are named nodes in the nav graph)
nearest_wp = bng.scenario.find_waypoint_at(dest_pos)  # or closest navgraph node

# Hand to AI
vehicle.ai.set_mode('manual')
vehicle.ai.set_waypoint(nearest_wp)
vehicle.ai.set_speed_mode('limit')      # respect speed limit
vehicle.ai.drive_in_lane(True)          # stay in lane
vehicle.ai.set_aggression(0.3)          # conservative driving
```

For multi-waypoint routes (to chain through intersections correctly):

```python
# BeamNGpy supports driving through a list of waypoints in sequence
vehicle.ai.drive_using_waypoints([wp1, wp2, wp3, ..., dest_wp])
```

The `set_waypoint()` function sets the waypoint the AI should drive to in manual mode. The AI is automatically set to manual mode when this method is called.

### 7.2 Traffic Rule Compliance — Controller Override

The built-in AI handles lane following and routing. BeamPilot adds a **compliance layer** on top that can override the AI's throttle/brake:

```python
# vehicle.control() overrides AI inputs for the current physics step
# Called in the compliance loop when a rule requires stopping

def apply_stop(vehicle):
    vehicle.control(throttle=0.0, brake=1.0, steering=0.0)

def release_stop(vehicle):
    # Hand control back to AI by not overriding
    vehicle.control(throttle=0.0, brake=0.0)  # AI takes over again
```

### 7.3 Traffic Light Compliance

```python
# traffic.py — runs at ~5 Hz
def check_signals(lua_bridge, ego_pos) -> str:
    """Returns 'go', 'slow', or 'stop' for the next signal on route."""
    signals = lua_bridge.get_nearby_signals()
    # Find signal closest ahead on route within 80m
    for sig in signals:
        if is_ahead_on_route(sig, ego_pos) and distance(sig.pos, ego_pos) < 80:
            if sig.state == 'red':
                return 'stop'
            elif sig.state == 'yellow':
                return 'slow'
    return 'go'
```

### 7.4 Stop Sign Compliance

Stop signs are detected by querying static scene objects at startup:

```python
stop_signs = bng.queue_lua_command("""
    local signs = {}
    local objs = scenetree.findClassObjects('TSStatic')
    for i = 0, objs:size() - 1 do
        local obj = objs:at(i)
        local name = string.lower(obj:getName())
        if string.find(name, 'stop') then
            table.insert(signs, {x=obj:getPosition().x,
                                  y=obj:getPosition().y,
                                  z=obj:getPosition().z})
        end
    end
    return signs
""")
```

When the ego vehicle approaches within 15 m of a stop sign node on its route:
1. `vehicle.ai.set_speed(0)` → AI decelerates
2. `vehicle.control(brake=1.0)` until speed < 0.5 m/s
3. Hold 2.0 seconds
4. Release and hand back to AI

---

## 8. Perception Pipeline

**File:** `beampilot/core/perception.py`

The perception pipeline runs on camera frames in a background thread. It feeds the visualisation with detected objects and lane positions. It does **not** control the vehicle — the AI + compliance layer handle that. Perception is for the visualisation only (and optionally for a future learned control layer).

### 8.1 Object Detection

```python
# models/detector.py
from ultralytics import YOLO

class ObjectDetector:
    def __init__(self, model_path='yolov8s.pt'):
        self.model = YOLO(model_path)
        self.model.export(format='engine', half=True)  # TensorRT FP16 on first run

    def infer(self, frame_bgr: np.ndarray) -> list[Detection]:
        results = self.model(frame_bgr, imgsz=640, conf=0.4, verbose=False)
        return parse_detections(results)
```

Classes of interest: `car`, `truck`, `bus`, `motorcycle`, `person`, `traffic light`, `stop sign`.

**Performance target on RTX 5070 Ti:** < 5 ms per frame at 640×384 with TensorRT FP16 — well within budget for 6 cameras at 20 Hz.

### 8.2 Lane Detection

Run only on the **front_wide** camera (the most important lane view):

```python
# models/lane_detector.py
# UFLDv2 or CLRNet, exported to ONNX
import onnxruntime as ort

class LaneDetector:
    def __init__(self, model_path='ufldv2.onnx'):
        self.session = ort.InferenceSession(model_path,
            providers=['CUDAExecutionProvider'])

    def infer(self, frame_bgr: np.ndarray) -> list[LanePolyline]:
        # returns list of (u, v) pixel polylines for each detected lane
        ...
```

Lane polylines from CV are used to **augment** (not replace) the map-derived lane geometry in the visualiser, handling edge cases where the map data doesn't match visible markings (construction zones, mod maps).

### 8.3 BEV Projection (IPM)

For detected objects in camera space → world space:

```python
# Since cameras are at known positions/orientations on the vehicle,
# and ego pose is known from GPS, world position is a direct projection:

def camera_to_world(pixel: tuple, depth: float, cam_name: str, ego_pose: Pose) -> vec3:
    K = INTRINSICS[cam_name]
    R, t = EXTRINSICS[cam_name]   # vehicle-relative rotation and translation
    # unproject pixel to camera ray, scale by depth
    ray_cam = np.linalg.inv(K) @ [*pixel, 1.0] * depth
    # camera → vehicle frame
    ray_veh = R @ ray_cam + t
    # vehicle → world frame using ego pose
    return ego_pose.transform(ray_veh)
```

---

## 9. LiDAR Processing

**File:** `beampilot/core/lidar_proc.py`

```python
class LidarProcessor:
    def process(self, point_cloud: np.ndarray) -> ProcessedLidar:
        """
        Input: Nx3 float32 array of (x, y, z) in vehicle frame.
        Output: obstacle list + visualisation-ready downsampled cloud.
        """
        # 1. Ground removal: remove points with z < -0.3m (below vehicle belly)
        cloud = point_cloud[point_cloud[:, 2] > -0.3]

        # 2. Downsampling for visualisation (every 4th point)
        vis_cloud = cloud[::4]

        # 3. Obstacle clustering (DBSCAN or simple voxel grid)
        obstacles = self.cluster_obstacles(cloud)

        return ProcessedLidar(vis_cloud=vis_cloud, obstacles=obstacles)

    def cluster_obstacles(self, cloud: np.ndarray) -> list[Obstacle]:
        # Simple: group points within 0.5m radius, filter by height > 0.3m
        # Returns list of {center: vec3, size: vec3, distance: float}
        ...
```

LiDAR obstacles feed into two places:
1. **Controller**: if an obstacle is within 8 m ahead and closing, trigger emergency brake
2. **Visualiser**: rendered as coloured point cloud in the Three.js scene

---

## 10. Central State Object

**File:** `beampilot/core/state.py`

All modules write into a single thread-safe state object. The WebSocket server reads it and sends it to the GUI at 20 Hz.

```python
import threading
from dataclasses import dataclass, field

@dataclass
class BeamPilotState:
    # Ego
    ego_pos: tuple = (0, 0, 0)
    ego_heading: float = 0.0       # radians
    ego_speed_ms: float = 0.0
    ego_speed_limit_ms: float = 14.0

    # System
    engaged: bool = False
    system_status: str = 'DISENGAGED'  # DRIVING | STOPPING | WAITING | ARRIVED
    distance_to_dest_m: float = 0.0
    next_manoeuvre: str = ''

    # Route
    route_lane_polylines: list = field(default_factory=list)  # world coords

    # Traffic
    signal_state: str = 'go'  # go | slow | stop

    # Perception
    tracked_vehicles: list = field(default_factory=list)  # [{pos, heading, speed, type}]
    lidar_cloud: list = field(default_factory=list)        # downsampled for vis
    lane_detections: list = field(default_factory=list)    # from CV

    # Camera frames (as base64 JPEG for WebSocket delivery)
    camera_frames: dict = field(default_factory=dict)      # {name: base64_str}

    _lock: threading.Lock = field(default_factory=threading.Lock)

    def update(self, **kwargs):
        with self._lock:
            for k, v in kwargs.items():
                setattr(self, k, v)

    def snapshot(self) -> dict:
        with self._lock:
            return {k: v for k, v in self.__dict__.items() if not k.startswith('_')}
```

---

## 11. WebSocket Bridge

**File:** `beampilot/core/websocket_srv.py`

```python
import asyncio, json, websockets

class WebSocketServer:
    async def handler(self, websocket):
        # Incoming: control messages from GUI
        async for message in websocket:
            msg = json.loads(message)
            self.handle_control(msg)

        # Outgoing: state updates at 20 Hz
        while True:
            snapshot = state.snapshot()
            # Camera frames are large; send as separate binary message or base64
            await websocket.send(json.dumps(snapshot))
            await asyncio.sleep(0.05)

    def handle_control(self, msg: dict):
        if msg['type'] == 'engage':
            controller.engage()
        elif msg['type'] == 'disengage':
            controller.disengage()
        elif msg['type'] == 'set_speed_mode':
            controller.set_speed_mode(msg['value'])
```

---

## 12. Companion Application (PyQt6)

**File:** `beampilot/app/window.py`

```
┌───────────────────────────────────────────────────────┐
│  BeamPilot                                    [─][□][×]│
├────────────┬──────────────────────────────────────────┤
│            │                                          │
│  CONTROLS  │         Three.js WebView                 │
│            │    (BEV 3D scene + camera strip)          │
│  Status:   │                                          │
│ [DRIVING]  │                                          │
│            │                                          │
│  Speed:    │                                          │
│  47 km/h   │                                          │
│  Limit:50  │                                          │
│            │                                          │
│  [ENGAGE]  │                                          │
│            │                                          │
│  Gap: ───○ │                                          │
│  Speed:──○ │                                          │
│            │                                          │
│  Dest: 1.2k│                                          │
│  Next:     │                                          │
│  Turn R    │                                          │
│  180m      │                                          │
└────────────┴──────────────────────────────────────────┘
```

```python
from PyQt6.QtWidgets import QMainWindow, QWidget, QHBoxLayout
from PyQt6.QtWebEngineWidgets import QWebEngineView
from PyQt6.QtCore import QUrl

class BeamPilotWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('BeamPilot')
        self.setMinimumSize(1400, 800)

        central = QWidget()
        layout = QHBoxLayout(central)

        # Left: controls panel
        self.controls = ControlsPanel()
        layout.addWidget(self.controls, stretch=0)

        # Right: Three.js visualiser
        self.webview = QWebEngineView()
        self.webview.load(QUrl.fromLocalFile('assets/index.html'))
        layout.addWidget(self.webview, stretch=1)

        self.setCentralWidget(central)
```

---

## 13. Three.js Visualisation

**File:** `beampilot/app/assets/index.html` + `vis.js`

The visualiser connects to the Python WebSocket and renders the scene at 60 fps.

### 13.1 Scene Setup

```javascript
// Perspective camera behind and above ego — Tesla FSD style
const camera = new THREE.PerspectiveCamera(55, aspect, 0.1, 500);
camera.position.set(0, -18, 12);   // behind ego, elevated
camera.lookAt(0, 5, 0);            // looking forward past ego

// Dark background
renderer.setClearColor(0x0d0d14);

// Ego vehicle (static at scene origin; world moves around it)
const egoMesh = createCarMesh(0x3399ff);
scene.add(egoMesh);
```

### 13.2 Lane Lines

```javascript
// Lane polylines received from Python as arrays of {x, y, z} world coords
// Converted to ego-relative coords: subtract ego world position, rotate by -ego_heading

function updateLanes(routeLanePolylines, egoPos, egoHeading) {
    laneGroup.clear();
    for (const lane of routeLanePolylines) {
        const pts = lane.map(p => worldToEgo(p, egoPos, egoHeading));
        const curve = new THREE.CatmullRomCurve3(pts.map(p => new THREE.Vector3(...p)));
        const geo = new THREE.TubeGeometry(curve, 64, 0.1, 4, false);
        const mat = new THREE.MeshBasicMaterial({ color: 0xffffff, opacity: 0.6, transparent: true });
        laneGroup.add(new THREE.Mesh(geo, mat));
    }
}

// Route highlight (blue filled lane overlay)
function updateRouteHighlight(routePolyline, egoPos, egoHeading) {
    // Extrude a ribbon 3.5m wide (one lane) along the route centerline
    const shape = new THREE.Shape();
    // ... build ribbon geometry from offset left/right of route centerline
}
```

### 13.3 LiDAR Point Cloud

```javascript
const pointGeo = new THREE.BufferGeometry();
const positions = new Float32Array(MAX_POINTS * 3);
pointGeo.setAttribute('position', new THREE.BufferAttribute(positions, 3));

const pointMat = new THREE.PointsMaterial({
    color: 0x00ffaa,
    size: 0.15,
    sizeAttenuation: true,
    transparent: true,
    opacity: 0.7,
});
const pointCloud = new THREE.Points(pointGeo, pointMat);
scene.add(pointCloud);

function updateLidar(cloud, egoPos, egoHeading) {
    for (let i = 0; i < cloud.length; i++) {
        const p = worldToEgo(cloud[i], egoPos, egoHeading);
        positions[i * 3]     = p[0];
        positions[i * 3 + 1] = p[1];
        positions[i * 3 + 2] = p[2];
    }
    pointGeo.setDrawRange(0, cloud.length);
    pointGeo.attributes.position.needsUpdate = true;
}
```

### 13.4 Traffic Vehicles

```javascript
function updateVehicles(trackedVehicles, egoPos, egoHeading) {
    vehicleGroup.clear();
    for (const v of trackedVehicles) {
        const relPos = worldToEgo(v.pos, egoPos, egoHeading);
        const box = createVehicleBox(v.type);  // car/truck/motorcycle mesh
        box.position.set(...relPos);
        box.rotation.z = v.heading - egoHeading;
        // velocity arrow
        const arrow = new THREE.ArrowHelper(
            headingToDir(v.heading), box.position, v.speed * 0.5, 0xffff00
        );
        vehicleGroup.add(box, arrow);
    }
}
```

### 13.5 Traffic Lights

```javascript
function updateSignals(signals, egoPos, egoHeading) {
    signalGroup.clear();
    const colors = { green: 0x00ff44, yellow: 0xffcc00, red: 0xff2222 };
    for (const sig of signals) {
        const relPos = worldToEgo(sig.pos, egoPos, egoHeading);
        const sphere = new THREE.Mesh(
            new THREE.SphereGeometry(0.4),
            new THREE.MeshBasicMaterial({ color: colors[sig.state] })
        );
        sphere.position.set(...relPos);
        signalGroup.add(sphere);
    }
}
```

### 13.6 Camera Strip

Six `<canvas>` elements above the Three.js canvas, updated from base64 JPEG frames:

```javascript
const cameraOrder = ['front_left', 'front_wide', 'front_right',
                     'rear_left',  'rear_wide',  'rear_right'];

function updateCameraStrip(frames) {
    for (const name of cameraOrder) {
        const img = new Image();
        img.onload = () => {
            const ctx = document.getElementById(`cam_${name}`).getContext('2d');
            ctx.drawImage(img, 0, 0);
        };
        img.src = 'data:image/jpeg;base64,' + frames[name];
    }
}
```

### 13.7 WebSocket Client

```javascript
const ws = new WebSocket('ws://localhost:8765');
ws.onmessage = (event) => {
    const state = JSON.parse(event.data);
    updateLanes(state.route_lane_polylines, state.ego_pos, state.ego_heading);
    updateLidar(state.lidar_cloud, state.ego_pos, state.ego_heading);
    updateVehicles(state.tracked_vehicles, state.ego_pos, state.ego_heading);
    updateSignals(state.signals, state.ego_pos, state.ego_heading);
    updateCameraStrip(state.camera_frames);
    updateHUD(state);
};

// Send controls to Python
function engage() {
    ws.send(JSON.stringify({ type: 'engage' }));
}
```

---

## 14. Threading Model

BeamPilot Python backend runs the following threads/async tasks:

| Thread | Rate | Job |
|---|---|---|
| Main thread | — | PyQt6 event loop (GUI) |
| `asyncio` event loop (thread) | — | WebSocket server |
| `sensor_loop` thread | 20 Hz | Poll cameras (shared mem), write frames to state |
| `lidar_loop` thread | 10 Hz | Poll LiDAR stream, process cloud, write to state |
| `control_loop` thread | 10 Hz | Check signals, apply compliance overrides, update AI target |
| `lua_bridge_loop` thread | 5 Hz | Query destination + signals from Lua via BeamNGpy |
| `perception_loop` thread | 10 Hz | Run CV inference on latest front_wide frame |
| `state_broadcast` async task | 20 Hz | Serialize state, send via WebSocket |

All threads write to `state.update()` which is mutex-protected.

---

## 15. File / Repository Structure

```
beampilot/
├── README.md
├── pyproject.toml
├── LICENSE                          # MIT or Apache 2.0
│
├── lua/                             # BeamNG.tech mod (zip-packaged for install)
│   └── ge/
│       └── extensions/
│           └── beampilot/
│               └── destination_bridge.lua
│
├── beampilot/
│   ├── __main__.py                  # entry: python -m beampilot
│   ├── core/
│   │   ├── connection.py
│   │   ├── sensors.py
│   │   ├── road_network.py
│   │   ├── router.py
│   │   ├── traffic.py
│   │   ├── controller.py
│   │   ├── perception.py
│   │   ├── lidar_proc.py
│   │   ├── state.py
│   │   └── websocket_srv.py
│   ├── app/
│   │   ├── main.py
│   │   ├── window.py
│   │   ├── controls.py
│   │   └── assets/
│   │       ├── index.html
│   │       ├── vis.js
│   │       └── models/              # Three.js car/truck GLTF meshes
│   └── models/
│       ├── detector.py              # YOLOv8 wrapper
│       └── lane_detector.py         # CLRNet/UFLDv2 wrapper
│
├── tools/
│   └── map_scan.py                  # optional one-time aerial capture script
│
└── examples/
    └── west_coast_basic.py          # minimal working demo script
```

---

## 16. Setup and Launch Sequence

### First-time setup

```bash
pip install -e ".[dev]"             # install beampilot + deps
# Place lua/ contents into BeamNG.tech user folder as a .zip mod
```

### Every session

1. Launch BeamNG.tech, load a level (West Coast USA recommended), spawn a vehicle
2. In-game: open map, click destination
3. `python -m beampilot` → opens companion app window
4. App connects to BeamNG.tech automatically (BeamNGpy `launch=False`)
5. App reads destination from Lua bridge, builds route
6. Player presses **Engage** → system starts

### BeamNGpy version pinning

```toml
# pyproject.toml
[project]
dependencies = [
    "beamngpy==1.28",    # must match installed BeamNG.tech version
]
```

Using the latest versions of both BeamNGpy and BeamNG.tech is recommended, as they are designed to go hand in hand and kept up to date to support each other's functions.

---

## 17. Known Technical Constraints and Mitigations

| Constraint | Mitigation |
|---|---|
| Camera shared memory requires BeamNG.tech + BeamNGpy on same machine, same OS | Run everything on Windows; avoid WSL for sensor streaming |
| For sensor shared memory support, BeamNG.tech and the client must be running on the same machine and the same operating system — WSL will not work with shared memory | Confirmed: run native Windows only |
| BeamNGpy version must exactly match BeamNG.tech version | Pin version in `pyproject.toml`; update together |
| `core_trafficSignals` Lua API not version-stable | Wrap in try/catch; gracefully degrade to "go" on error |
| DecalRoad `lanesLeft`/`lanesRight` missing on some mod maps | Default to 1+1 (bidirectional single lane) when not found |
| Camera strip in QWebEngineView: base64 JPEG at 20 Hz is bandwidth-heavy | Compress to JPEG quality 60 (~30 KB per frame × 6 × 20 Hz = ~3.6 MB/s — fine on localhost) |
| AI may not stop cleanly at exact stop sign position | Use `vehicle.control(brake=1.0)` override when within 15 m of sign node |
| Three.js in QWebEngineView may have vsync issues | Set `renderer.setAnimationLoop` + `requestAnimationFrame` with manual delta capping |

---

*BeamPilot — Technical Specification v0.1 — May 2026*
*Non-commercial personal research project. BeamNG.tech license granted May 2026.*
