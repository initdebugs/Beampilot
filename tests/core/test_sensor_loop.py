import math
import time

import numpy as np
import pytest

from beampilot.core.sensor_loop import SensorLoop
from beampilot.core.state import BeamPilotState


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

    snap = state.snapshot()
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
