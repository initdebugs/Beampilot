# Spatial Filtering and State Integration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Implement spatial filtering for road network data in `SensorLoop` and integrate it with `BeamPilotState` to reduce GUI overhead.

**Architecture:** `SensorLoop` will maintain a `LaneGraph` of the entire level. Every tick, it will filter roads within 200m of the ego vehicle and update `state.route_lane_polylines`. `BeamPilotConnection` will fetch the full road network. `ConnectionWorker` in `main.py` will pass this data from connection to sensor loop.

**Tech Stack:** Python, BeamNGpy, NumPy, `LaneGraph` (internal)

---

### Task 1: Implement `SensorLoop.update_road_network` and `SensorLoop._update_nearby_roads`

**Files:**
- Modify: `beampilot/core/sensor_loop.py`

- [ ] **Step 1: Add imports and initialize `self.lane_graph`**

```python
from beampilot.core.road_network import LaneGraph
# ... inside __init__
self.lane_graph: Optional[LaneGraph] = None
```

- [ ] **Step 2: Implement `update_road_network`**

```python
    def update_road_network(self, bng_roads: dict[str, Any]) -> None:
        """Update the internal LaneGraph from BeamNG road data."""
        self.lane_graph = LaneGraph(bng_roads)
        logger.info("Road network updated with %d nodes", len(self.lane_graph.graph.nodes))
```

- [ ] **Step 3: Implement `_update_nearby_roads`**

```python
    def _update_nearby_roads(self, ego_pos: tuple[float, float, float]) -> None:
        """Filter roads within 200m and update state."""
        if self.lane_graph is None:
            return

        nearby_polylines = self.lane_graph.get_nearby_polylines(ego_pos, radius=200.0)
        self.state.update(route_lane_polylines=nearby_polylines)
```

- [ ] **Step 4: Call `_update_nearby_roads` in `_tick`**

```python
    def _tick(self) -> None:
        # ... poll ego pose
        self.vehicle.poll_sensors()
        veh_state = self.vehicle.state
        ego_pos = tuple(float(v) for v in veh_state["pos"])
        # Add the call here:
        self._update_nearby_roads(ego_pos)
        # ... rest of _tick
```

- [ ] **Step 5: Run the failing test to verify it now passes**

Run: `pytest tests/core/test_sensor_loop.py::test_sensor_loop_filters_nearby_roads -v`
Expected: PASS

- [ ] **Step 6: Commit**

```bash
git add beampilot/core/sensor_loop.py
git commit -m "feat: implement spatial filtering in SensorLoop"
```

### Task 2: Add `get_road_network` to `BeamPilotConnection`

**Files:**
- Modify: `beampilot/core/connection.py`

- [ ] **Step 1: Add `get_road_network` method**

```python
    def get_road_network(self) -> dict[str, Any]:
        """Fetch the current level's road network data."""
        logger.info("Fetching road network...")
        return self.bng.scenario.get_road_network(include_edges=True)
```

- [ ] **Step 2: Commit**

```bash
git add beampilot/core/connection.py
git commit -m "feat: add get_road_network to connection"
```

### Task 3: Update `Orchestrator` and `ConnectionWorker` in `main.py`

**Files:**
- Modify: `beampilot/app/main.py`

- [ ] **Step 1: Update `ConnectionWorker.finished` signal signature and `run` method**

```python
class ConnectionWorker(QObject):
    # Update to:
    finished = pyqtSignal(object, object, object, object)  # (conn, vehicle, lidar, roads)
    
    def run(self) -> None:
        # ...
        lidar = conn.attach_lidar(vehicle)
        roads = conn.get_road_network() # Add this
        self.finished.emit(conn, vehicle, lidar, roads) # Update this
```

- [ ] **Step 2: Update `Orchestrator._on_connection_ready`**

```python
    def _on_connection_ready(self, conn, vehicle, lidar, roads) -> None: # Update signature
        # ...
        self.connection = conn
        self.sensor_loop = SensorLoop(vehicle, lidar, self.state)
        self.sensor_loop.update_road_network(roads) # Add this
        self.sensor_loop.start()
```

- [ ] **Step 3: Commit**

```bash
git add beampilot/app/main.py
git commit -m "feat: wire road network data from connection to sensor loop"
```

### Task 4: Final Verification

- [ ] **Step 1: Run all core tests**

Run: `pytest tests/core/`
Expected: ALL PASS

- [ ] **Step 2: Commit any final test additions**

```bash
git add tests/core/
git commit -m "test: verify road network filtering integration"
```
