"""Central thread-safe state object for BeamPilot.

Phase 1 fields cover ego pose, ego speed, and the latest LiDAR cloud
(base64-encoded Float32Array). Phase 0 only carried a heartbeat tick.
Future phases add camera frames, route geometry, etc.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from typing import Any, Tuple


@dataclass
class BeamPilotState:
    # --- Phase 0 fields ---
    started_at: float = field(default_factory=time.time)
    tick: int = 0

    # --- Phase 1: connection / system ---
    engaged: bool = False
    system_status: str = "IDLE"  # IDLE | CONNECTING | STREAMING | ERROR
    last_error: str = ""

    # --- Phase 1: ego pose ---
    ego_pos: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    ego_heading: float = 0.0           # radians
    ego_speed_ms: float = 0.0          # m/s

    # --- Phase 1: LiDAR ---
    lidar_cloud_b64: str = ""
    lidar_count: int = 0
    lidar_ts: float = 0.0

    # --- Phase 3: Road Geometry ---
    route_lane_polylines: list = field(default_factory=list)

    _lock: threading.Lock = field(default_factory=threading.Lock, repr=False, compare=False)

    def update(self, **kwargs: Any) -> None:
        with self._lock:
            for k, v in kwargs.items():
                if k.startswith("_"):
                    continue
                setattr(self, k, v)

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {k: v for k, v in self.__dict__.items() if not k.startswith("_")}
