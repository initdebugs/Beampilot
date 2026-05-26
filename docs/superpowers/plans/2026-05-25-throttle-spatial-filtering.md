# Throttle Spatial Filtering to 2 Hz Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Reduce frequency of expensive `_update_nearby_roads` calls from 20 Hz to 2 Hz.

**Architecture:** Add a `_tick_count` attribute to `SensorLoop` and use modulo arithmetic in `_tick()` to trigger the update every 10 ticks.

**Tech Stack:** Python 3.10+, pytest

---

### Task 1: Prepare Throttling Test

**Files:**
- Modify: `tests/core/test_sensor_loop.py`

- [ ] **Step 1: Add a test case that verifies `_update_nearby_roads` is throttled**

```python
def test_sensor_loop_throttles_road_updates(mocker):
    from beampilot.core.sensor_loop import SensorLoop
    from beampilot.core.state import BeamPilotState
    
    state = BeamPilotState()
    # We need to mock _update_nearby_roads to count calls
    # Since we are testing SensorLoop, we'll patch it on the instance or class
    
    loop = SensorLoop(FakeVehicle(), FakeLidar(), state, interval_s=0.01)
    # Patch the private method
    spy = mocker.spy(loop, '_update_nearby_roads')
    
    # Run _tick 25 times
    for _ in range(25):
        loop._tick()
        
    # Expected calls: 
    # tick 0: yes (count=1)
    # tick 10: yes (count=2)
    # tick 20: yes (count=3)
    # total = 3
    assert spy.call_count == 3
```

- [ ] **Step 2: Run test to verify it fails**

Run: `pytest tests/core/test_sensor_loop.py -k test_sensor_loop_throttles_road_updates`
Expected: FAIL (it will likely be called 25 times)

- [ ] **Step 3: Commit (optional/test-only)**

```bash
git add tests/core/test_sensor_loop.py
git commit -m "test: add failing test for road update throttling"
```

---

### Task 2: Implement Throttling in SensorLoop

**Files:**
- Modify: `beampilot/core/sensor_loop.py`

- [ ] **Step 1: Add `_tick_count` to `__init__`**

```python
    def __init__(
        self,
        vehicle: Any,
        lidar: Any,
        state: BeamPilotState,
        *,
        interval_s: float = DEFAULT_INTERVAL_S,
        downsample_stride: int = LIDAR_DOWNSAMPLE_STRIDE,
    ) -> None:
        self.vehicle = vehicle
        self.lidar = lidar
        self.state = state
        self.interval_s = interval_s
        self.downsample_stride = downsample_stride
        self.lane_graph: Optional[LaneGraph] = None
        self._thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._tick_count = 0  # Add this
```

- [ ] **Step 2: Update `_tick` to use `_tick_count`**

```python
    def _tick(self) -> None:
        # Poll ego pose
        self.vehicle.poll_sensors()
        veh_state = self.vehicle.state
        ego_pos = tuple(float(v) for v in veh_state["pos"])
        
        # Throttled call: 2 Hz (every 10 ticks @ 20 Hz)
        if self._tick_count % 10 == 0:
            self._update_nearby_roads(ego_pos)
        self._tick_count += 1
        
        ego_dir = veh_state["dir"]
        # ... rest of method
```

- [ ] **Step 3: Run test to verify it passes**

Run: `pytest tests/core/test_sensor_loop.py -k test_sensor_loop_throttles_road_updates`
Expected: PASS

- [ ] **Step 4: Run all tests to ensure no regressions**

Run: `pytest tests/core/test_sensor_loop.py`
Expected: ALL PASS

- [ ] **Step 5: Commit**

```bash
git add beampilot/core/sensor_loop.py tests/core/test_sensor_loop.py
git commit -m "fix: throttle spatial filtering to 2 Hz"
```
