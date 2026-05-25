import threading

import pytest

from beampilot.core.state import BeamPilotState


def test_default_state_has_phase1_fields():
    s = BeamPilotState()
    snap = s.snapshot()
    # Phase 0 fields still present
    assert "tick" in snap
    assert snap["system_status"] == "IDLE"  # Phase 1 default (was "DISENGAGED" in Phase 0)
    # Phase 1 additions
    for key in ("ego_pos", "ego_heading", "ego_speed_ms",
                "lidar_cloud_b64", "lidar_count", "lidar_ts",
                "route_lane_polylines"):
        assert key in snap, f"missing field: {key}"


def test_default_lidar_fields_empty():
    s = BeamPilotState()
    snap = s.snapshot()
    assert snap["lidar_cloud_b64"] == ""
    assert snap["lidar_count"] == 0
    assert snap["lidar_ts"] == 0.0
    assert snap["ego_pos"] == (0.0, 0.0, 0.0)
    assert snap["ego_heading"] == 0.0
    assert snap["ego_speed_ms"] == 0.0


def test_update_lidar_fields():
    s = BeamPilotState()
    s.update(
        lidar_cloud_b64="abc",
        lidar_count=1234,
        lidar_ts=1.5,
        ego_pos=(1.0, 2.0, 3.0),
        ego_heading=0.5,
        ego_speed_ms=12.4,
        system_status="STREAMING",
    )
    snap = s.snapshot()
    assert snap["lidar_cloud_b64"] == "abc"
    assert snap["lidar_count"] == 1234
    assert snap["lidar_ts"] == 1.5
    assert snap["ego_pos"] == (1.0, 2.0, 3.0)
    assert snap["ego_heading"] == 0.5
    assert snap["ego_speed_ms"] == 12.4
    assert snap["system_status"] == "STREAMING"


def test_snapshot_does_not_leak_lock():
    s = BeamPilotState()
    snap = s.snapshot()
    assert not any(k.startswith("_") for k in snap)


def test_concurrent_updates_do_not_corrupt_state():
    """Hammer update() from many threads; final snapshot should be a valid dict with no partial keys."""
    s = BeamPilotState()
    iterations = 500
    threads = []

    def writer(tag):
        for i in range(iterations):
            s.update(lidar_count=tag * 10_000 + i, lidar_cloud_b64=f"t{tag}-i{i}")

    for t in range(4):
        th = threading.Thread(target=writer, args=(t,))
        threads.append(th)
        th.start()
    for th in threads:
        th.join()

    snap = s.snapshot()
    # If state were corrupted, snapshot might raise or return None.
    assert isinstance(snap["lidar_count"], int)
    assert isinstance(snap["lidar_cloud_b64"], str)
