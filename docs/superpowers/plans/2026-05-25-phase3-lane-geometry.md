# Phase 3: Road & Lane Geometry Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Implement a high-fidelity 3D visualization of the road network and lane markings by mathematically subdividing BeamNG road edges.

**Architecture:** A `LaneGraph` backend processes the simulator's road network into per-lane polylines. A spatial filter selects active segments within 200m of the vehicle. The Three.js frontend renders these as 3D ribbons with realistic width and distance fading.

**Tech Stack:** Python 3.11+, BeamNGpy 1.35.1, NumPy, Three.js r165+, WebSockets.

---

### Task 1: `LaneGraph` & Subdivision Logic

**Files:**
- Create: `beampilot/core/road_network.py`
- Create: `tests/core/test_road_network.py`

- [ ] **Step 1: Write failing test for lane subdivision**

```python
import numpy as np
from beampilot.core.road_network import subdivide_road

def test_subdivide_road_single_lane():
    # 2-lane road (1 left, 1 right)
    # Left edge: (0,0), Center: (2,0), Right: (4,0)
    nodes = [
        {"left": (0, 0, 0), "middle": (2, 0, 0), "right": (4, 0, 0)}
    ]
    lanes_left = 1
    lanes_right = 1
    
    # Expected: 3 lines (Left Edge, Center Divider, Right Edge)
    result = subdivide_road(nodes, lanes_left, lanes_right)
    assert len(result) == 3
    # Left edge should be at x=0
    assert result[0][0][0] == 0.0
    # Center divider should be at x=2
    assert result[1][0][0] == 2.0
    # Right edge should be at x=4
    assert result[2][0][0] == 4.0
```

- [ ] **Step 2: Run test to verify it fails**

Run: `pytest tests/core/test_road_network.py -v`
Expected: FAIL with `ImportError` or `AttributeError`

- [ ] **Step 3: Implement `subdivide_road` and `LaneGraph` boilerplate**

```python
import numpy as np
from typing import List, Dict, Any

def subdivide_road(nodes: List[Dict[str, Any]], lanes_left: int, lanes_right: int) -> List[np.ndarray]:
    total_lanes = (lanes_left or 1) + (lanes_right or 1)
    lines = [[] for _ in range(total_lanes + 1)]
    
    for node in nodes:
        l = np.array(node["left"])
        r = np.array(node["right"])
        
        for i in range(total_lanes + 1):
            alpha = i / total_lanes
            point = l * (1.0 - alpha) + r * alpha
            lines[i].append(point)
            
    return [np.array(line, dtype=np.float32) for line in lines]

class LaneGraph:
    def __init__(self):
        self.roads = {}

    def build(self, road_network: Dict[str, Any]):
        for road_id, data in road_network.items():
            nodes = data.get("edges")
            if not nodes: continue
            
            # Use metadata or defaults
            l_count = data.get("lanesLeft", 1)
            r_count = data.get("lanesRight", 1)
            
            self.roads[road_id] = {
                "lines": subdivide_road(nodes, l_count, r_count),
                "is_one_way": data.get("oneWay", False),
                "l_count": l_count,
                "r_count": r_count
            }
```

- [ ] **Step 4: Run test to verify it passes**

Run: `pytest tests/core/test_road_network.py -v`
Expected: PASS

- [ ] **Step 5: Commit**

```bash
git add beampilot/core/road_network.py tests/core/test_road_network.py
git commit -m "feat: implement LaneGraph subdivision logic"
```

---

### Task 2: State & Spatial Filtering

**Files:**
- Modify: `beampilot/core/state.py`
- Modify: `beampilot/core/sensor_loop.py`

- [ ] **Step 1: Add `route_lane_polylines` to `BeamPilotState`**

```python
# beampilot/core/state.py
# ... inside BeamPilotState dataclass
    route_lane_polylines: list = field(default_factory=list)
```

- [ ] **Step 2: Implement spatial filtering in `SensorLoop`**

Modify `beampilot/core/sensor_loop.py`:
- Initialize `self.lane_graph = None` in `__init__`.
- Add `update_road_network(self, bng_roads)` method.
- In `_tick()`, every 10 ticks (0.5s), find lines near `ego_pos`.

```python
# beampilot/core/sensor_loop.py
    def _update_nearby_roads(self, ego_pos: np.ndarray):
        if not self.lane_graph: return
        
        nearby = []
        radius_sq = 200.0**2
        
        for road_id, data in self.lane_graph.roads.items():
            # Rough distance check using first point of first line
            first_pt = data["lines"][0][0]
            dist_sq = np.sum((first_pt - ego_pos)**2)
            
            if dist_sq < radius_sq:
                for i, line in enumerate(data["lines"]):
                    # Determine color
                    color = "#ffffff" # White default
                    if i == data["l_count"] and data["l_count"] > 0 and data["r_count"] > 0:
                        color = "#ffcc00" # Yellow divider
                        
                    nearby.append({
                        "points": line.tolist(),
                        "color": color,
                        "type": "divider" if (0 < i < len(data["lines"])-1) else "edge"
                    })
        
        self.state.update(route_lane_polylines=nearby)
```

- [ ] **Step 3: Wire `update_road_network` in `connection.py`**

Modify `beampilot/core/connection.py` (if necessary) to call `sensor_loop.update_road_network(bng.scenario.get_road_network(include_edges=True))` during startup.

- [ ] **Step 4: Commit**

```bash
git add beampilot/core/state.py beampilot/core/sensor_loop.py
git commit -m "feat: add spatial filtering for road segments"
```

---

### Task 3: Three.js Ribbon Rendering

**Files:**
- Modify: `beampilot/app/assets/scene.js`

- [ ] **Step 1: Add `updateLanes` and ribbon generator**

```javascript
// beampilot/app/assets/scene.js

let laneGroup = new THREE.Group();
// ... in init()
scene.add(laneGroup);

export function updateLanes(lanes, egoPos, egoHeading) {
  laneGroup.clear();
  
  lanes.forEach(lane => {
    // 1. Transform points world -> ego locally
    const pts = lane.points.map(p => {
        const worldPt = new THREE.Vector3(...p);
        // ... (use existing worldToEgo logic or helper)
        return worldPt; 
    });

    // 2. Create ribbon geometry
    const curve = new THREE.CatmullRomCurve3(pts);
    const geo = new THREE.TubeGeometry(curve, pts.length * 2, 0.08, 4, false);
    // Flatten the tube to make it a ribbon
    geo.scale(1, 0.1, 1); 

    const mat = new THREE.MeshBasicMaterial({
      color: lane.color,
      transparent: true,
      opacity: 0.6,
      depthWrite: false
    });
    
    const mesh = new THREE.Mesh(geo, mat);
    mesh.position.z = 0.05; // slight lift
    laneGroup.add(mesh);
  });
}
```

- [ ] **Step 2: Implement local transform for lanes**

Since lanes are sent in World Coordinates, `scene.js` needs a helper to transform them every frame relative to `ego_pos` / `ego_heading`.

```javascript
// beampilot/app/assets/scene.js
function worldToEgo(pos, egoPos, egoHeading) {
  const dx = pos.x - egoPos[0];
  const dy = pos.y - egoPos[1];
  const dz = pos.z - egoPos[2];
  
  const theta = Math.PI / 2.0 - egoHeading;
  const cosT = Math.cos(theta);
  const sinT = Math.sin(theta);
  
  return {
    x: dx * cosT - dy * sinT,
    y: dx * sinT + dy * cosT,
    z: dz
  };
}
```

- [ ] **Step 3: Update `render()` loop to keep lanes synced**

```javascript
// in scene.js
function render() {
  if (controls) controls.update();
  
  // Apply current ego pose to the laneGroup for high-speed sync
  // (Alternatively, re-generate geometry only on update, but translate group here)
  renderer.render(scene, camera);
}
```

- [ ] **Step 4: Commit**

```bash
git add beampilot/app/assets/scene.js
git commit -m "feat: implement 3D ribbon rendering in Three.js"
```

---

### Task 4: End-to-End Integration & Polish

**Files:**
- Modify: `beampilot/app/assets/vis.js`

- [ ] **Step 1: Wire WebSocket message to `updateLanes`**

```javascript
// beampilot/app/assets/vis.js
function applyStateMessage(msg) {
  // ... existing logic ...
  if (msg.route_lane_polylines) {
    updateLanes(msg.route_lane_polylines, msg.ego_pos, msg.ego_heading);
  }
}
```

- [ ] **Step 2: Add distance fading shader to lanes**

Apply the same `MAX_RANGE` depth-fade logic from the LiDAR `VERT`/`FRAG` to a `ShaderMaterial` for the lanes.

- [ ] **Step 3: Manual Verification**

1. Launch BeamNG.tech.
2. Launch BeamPilot.
3. Drive vehicle; confirm white/yellow lines follow the road geometry accurately.
4. Verify lanes fade into the background at 150m.

- [ ] **Step 4: Commit**

```bash
git add beampilot/app/assets/vis.js beampilot/app/assets/scene.js
git commit -m "feat: complete Phase 3 integration and visual polish"
```
