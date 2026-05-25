"""20 Hz polling loop: vehicle pose + LiDAR + Road Geometry → BeamPilotState.

Runs in its own daemon thread. On any exception during poll, sets
system_status=ERROR and exits the loop. The owner (main.py) is
responsible for cleaning up the connection.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from typing import Any, Optional

import numpy as np

from beampilot.core.road_network import LaneGraph
from beampilot.core.sensors import (
    LIDAR_DOWNSAMPLE_STRIDE,
    downsample,
    encode_cloud_b64,
    world_to_ego,
)
from beampilot.core.state import BeamPilotState

logger = logging.getLogger(__name__)

DEFAULT_INTERVAL_S = 0.05  # 20 Hz


class SensorLoop:
    """Polls a vehicle and LiDAR sensor on a fixed cadence.

    The vehicle and lidar objects only need to expose the duck-typed methods
    `poll_sensors()` / `state` dict and `poll()` respectively. Pass real
    BeamNGpy objects in production; fake objects in tests.
    """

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
        self._tick_count = 0

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self.state.update(system_status="STREAMING", last_error="")
        self._thread = threading.Thread(target=self._run, name="sensor_loop", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self._thread = None
        # Only flip back to IDLE if we weren't already in an ERROR state.
        if self.state.snapshot()["system_status"] != "ERROR":
            self.state.update(system_status="IDLE")

    def is_alive(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def update_road_network(self, bng_roads: dict[str, Any]) -> None:
        """Update the internal LaneGraph from BeamNG road data."""
        self.lane_graph = LaneGraph()
        self.lane_graph.build(bng_roads)
        logger.info("Road network updated with %d roads", len(self.lane_graph.roads))

    def _update_nearby_roads(self, ego_pos: tuple[float, float, float]) -> None:
        """Filter roads within 200m and update state."""
        if self.lane_graph is None:
            return

        nearby_polylines = self.lane_graph.get_nearby_polylines(ego_pos, radius=200.0)
        self.state.update(route_lane_polylines=nearby_polylines)

    def _run(self) -> None:
        logger.info("sensor_loop starting (interval=%.3fs)", self.interval_s)
        try:
            while not self._stop_event.is_set():
                tick_start = time.monotonic()
                self._tick()
                elapsed = time.monotonic() - tick_start
                sleep_left = self.interval_s - elapsed
                if sleep_left > 0:
                    self._stop_event.wait(timeout=sleep_left)
        except Exception as e:
            logger.exception("sensor_loop crashed")
            self.state.update(system_status="ERROR", last_error=str(e))
        finally:
            logger.info("sensor_loop stopped")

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
        ego_vel = veh_state["vel"]
        ego_heading = math.atan2(float(ego_dir[1]), float(ego_dir[0]))
        ego_speed_ms = float(math.sqrt(sum(v * v for v in ego_vel)))

        # Poll LiDAR (world-space Nx3 float32)
        result = self.lidar.poll()
        cloud_world = result.get("pointCloud") if isinstance(result, dict) else None
        if cloud_world is None or len(cloud_world) == 0:
            # No data this frame; still write ego pose so the GUI keeps updating.
            self.state.update(
                ego_pos=ego_pos,
                ego_heading=ego_heading,
                ego_speed_ms=ego_speed_ms,
            )
            return

        if not isinstance(cloud_world, np.ndarray):
            cloud_world = np.asarray(cloud_world, dtype=np.float32)
        elif cloud_world.dtype != np.float32:
            cloud_world = cloud_world.astype(np.float32, copy=False)

        ego_pos_arr = np.asarray(ego_pos, dtype=np.float32)
        cloud_ego = world_to_ego(cloud_world, ego_pos_arr, ego_heading)
        cloud_ego = downsample(cloud_ego, self.downsample_stride)
        cloud_b64 = encode_cloud_b64(cloud_ego)

        self.state.update(
            ego_pos=ego_pos,
            ego_heading=ego_heading,
            ego_speed_ms=ego_speed_ms,
            lidar_cloud_b64=cloud_b64,
            lidar_count=int(cloud_ego.shape[0]),
            lidar_ts=time.time(),
        )
