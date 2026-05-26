import math
import time

import numpy as np
import pytest

from beampilot.core.sensor_loop import SensorLoop
from beampilot.core.state import BeamPilotState
from beampilot.core.road_network import LaneGraph


class FakeVehicle:
    """Minimal stand-in for `beamngpy.Vehicle` that exposes `state` and `poll_sensors`."""

    def __init__(self, pos=(0.0, 0.0, 0.0), direction=(1.0, 0.0, 0.0), vel=(0.0, 0.0, 0.0)):
        self.state = {"pos": pos, "dir": direction, "vel": vel}
        self.poll_count = 0
        self.raise_on_poll: Exception | None = None

    def poll_sensors(self):
        self.poll_count += 1
        if self.raise_on_poll is not None:
            raise self.raise_on_poll


class FakeLidar:
    """Minimal stand-in for `beamngpy.sensors.Lidar`."""

    def __init__(self, cloud: np.ndarray | None = None):
        self._cloud = (
            cloud
            if cloud is not None
            else np.array([[1.0, 2.0, 0.5], [3.0, 4.0, 1.0]], dtype=np.float32)
        )
        self.poll_count = 0
        self.raise_on_poll: Exception | None = None

    def poll(self):
        self.poll_count += 1
        if self.raise_on_poll is not None:
            raise self.raise_on_poll
        return {"pointCloud": self._cloud, "colours": None}


def _wait_for(predicate, timeout=2.0, interval=0.02):
    """Spin until predicate() is truthy or timeout."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(interval)
    return False


def test_sensor_loop_writes_lidar_payload_to_state():
    state = BeamPilotState()
    loop = SensorLoop(FakeVehicle(), FakeLidar(), state, interval_s=0.02)
    loop.start()
    try:
        assert _wait_for(lambda: state.snapshot()["lidar_count"] > 0), "no LiDAR data after 2s"
    finally:
        loop.stop()

    snap = state.snapshot()
    assert snap["system_status"] == "IDLE"
    assert snap["lidar_count"] > 0
    assert snap["lidar_cloud_b64"] != ""
    assert snap["lidar_ts"] > 0


def test_sensor_loop_writes_ego_pose_to_state():
    state = BeamPilotState()
    veh = FakeVehicle(pos=(10.0, 20.0, 0.5), direction=(0.0, 1.0, 0.0), vel=(0.0, 5.0, 0.0))
    loop = SensorLoop(veh, FakeLidar(), state, interval_s=0.02)
    loop.start()
    try:
        assert _wait_for(lambda: state.snapshot()["lidar_count"] > 0)
    finally:
        loop.stop()

    snap = snap = state.snapshot()
    assert snap["ego_pos"] == (10.0, 20.0, 0.5)
    assert snap["ego_heading"] == pytest.approx(math.pi / 2, abs=1e-5)
    assert snap["ego_speed_ms"] == pytest.approx(5.0, abs=1e-5)


def test_sensor_loop_handles_lidar_poll_exception():
    state = BeamPilotState()
    lidar = FakeLidar()
    lidar.raise_on_poll = RuntimeError("BeamNG crashed")
    loop = SensorLoop(FakeVehicle(), lidar, state, interval_s=0.02)
    loop.start()
    try:
        assert _wait_for(lambda: state.snapshot()["system_status"] == "ERROR"), \
            f"status never became ERROR; snap={state.snapshot()}"
    finally:
        loop.stop()

    snap = state.snapshot()
    assert snap["system_status"] == "ERROR"
    assert "BeamNG crashed" in snap["last_error"]


def test_sensor_loop_stop_joins_thread():
    state = BeamPilotState()
    loop = SensorLoop(FakeVehicle(), FakeLidar(), state, interval_s=0.02)
    loop.start()
    assert loop.is_alive()
    loop.stop()
    assert not loop.is_alive()


def test_sensor_loop_status_idle_after_stop():
    state = BeamPilotState()
    loop = SensorLoop(FakeVehicle(), FakeLidar(), state, interval_s=0.02)
    loop.start()
    _wait_for(lambda: state.snapshot()["lidar_count"] > 0)
    loop.stop()
    assert state.snapshot()["system_status"] == "IDLE"


def test_sensor_loop_filters_nearby_roads():
    state = BeamPilotState()
    # Mock road network: one road far away (1000m), one road nearby (50m)
    # road_nearby: simple line from (0,0,0) to (100,0,0)
    # road_far: simple line from (1000,0,0) to (1100,0,0)
    road_network = {
        "road_nearby": {
            "edges": [
                {"left": [0, -5, 0], "right": [0, 5, 0]},
                {"left": [100, -5, 0], "right": [100, 5, 0]}
            ],
            "lanesLeft": 1,
            "lanesRight": 1
        },
        "road_far": {
            "edges": [
                {"left": [1000, -5, 0], "right": [1000, 5, 0]},
                {"left": [1100, -5, 0], "right": [1100, 5, 0]}
            ],
            "lanesLeft": 1,
            "lanesRight": 1
        }
    }
    
    veh = FakeVehicle(pos=(0, 0, 0))
    loop = SensorLoop(veh, FakeLidar(), state, interval_s=0.01)
    # If update_road_network is not yet implemented, this will fail with AttributeError
    loop.update_road_network(road_network)
    
    loop.start()
    try:
        # Wait for a few ticks to ensure _update_nearby_roads runs
        assert _wait_for(lambda: len(state.snapshot()["route_lane_polylines"]) > 0, timeout=1.0)
        snap = state.snapshot()
        polylines = snap["route_lane_polylines"]
        
        # We expect only the nearby road to be present. 
        # road_nearby should have 3 lines (1 edge, 1 divider, 1 edge)
        assert len(polylines) == 3
        
        # Verify no far road points are present
        for line in polylines:
            for p in line["points"]:
                assert p[0] < 200
    finally:
        loop.stop()


def test_sensor_loop_throttles_road_updates():
    from unittest.mock import MagicMock
    from beampilot.core.sensor_loop import SensorLoop
    from beampilot.core.state import BeamPilotState
    
    state = BeamPilotState()
    loop = SensorLoop(FakeVehicle(), FakeLidar(), state, interval_s=0.01)
    
    # Mock the private method _update_nearby_roads
    loop._update_nearby_roads = MagicMock()
    
    # Run _tick 25 times
    for _ in range(25):
        loop._tick()
        
    # Expected calls: 
    # tick 0: yes (count=1)
    # tick 10: yes (count=2)
    # tick 20: yes (count=3)
    # total = 3
    assert loop._update_nearby_roads.call_count == 3
