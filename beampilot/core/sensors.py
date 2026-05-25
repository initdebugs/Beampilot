"""LiDAR sensor configuration and pure transform helpers.

Phase 1: 360° LiDAR factory + world→ego coordinate transform + downsampling +
base64 encoding for the WebSocket payload. No threading here — see
`sensor_loop.py` for the polling loop.

Ego-frame convention: +Y forward, +X right, +Z up. Matches the Three.js
scene camera setup (camera at (0,-18,12) looking toward +Y).
"""

from __future__ import annotations

import base64
import math
from typing import Any, Dict

import numpy as np

# ---- Configuration (tunable) ----

LIDAR_DOWNSAMPLE_STRIDE = 1     # 1 = keep all points
LIDAR_MAX_RANGE_M = 150.0       # raised from 100 — must match scene.js MAX_RANGE shader uniform
LIDAR_VERTICAL_RESOLUTION = 64
LIDAR_VERTICAL_ANGLE_DEG = 26.9
LIDAR_FREQUENCY_HZ = 20         # in-sim sample rate; 20 is BeamNGpy's recommended ceiling for 360° mode
LIDAR_DENSITY = 20              # BeamNGpy semantics: 1=very dense, 100=sparse. Lower => more points.
LIDAR_POLL_INTERVAL_S = 0.05    # 20 Hz BeamNGpy read cadence (matches frequency)
LIDAR_POS_VEHICLE_FRAME = (0.0, 0.0, 1.8)
LIDAR_DIR_VEHICLE_FRAME = (0.0, 1.0, 0.0)
LIDAR_UP_VEHICLE_FRAME = (0.0, 0.0, 1.0)


# ---- LiDAR factory ----

def build_lidar_kwargs() -> Dict[str, Any]:
    """Return the kwargs dict for BeamNGpy's Lidar constructor.

    The Lidar class is constructed as `Lidar(name, bng, vehicle, **kwargs)`;
    keeping the kwargs in one place makes them easy to tune from one location.
    """
    return dict(
        requested_update_time=LIDAR_POLL_INTERVAL_S,
        is_using_shared_memory=True,
        is_streaming=True,
        is_360_mode=True,
        pos=LIDAR_POS_VEHICLE_FRAME,
        dir=LIDAR_DIR_VEHICLE_FRAME,
        up=LIDAR_UP_VEHICLE_FRAME,
        vertical_resolution=LIDAR_VERTICAL_RESOLUTION,
        vertical_angle=LIDAR_VERTICAL_ANGLE_DEG,
        frequency=LIDAR_FREQUENCY_HZ,
        horizontal_angle=360,
        max_distance=LIDAR_MAX_RANGE_M,
        density=LIDAR_DENSITY,
        is_annotated=False,
        is_visualised=False,
    )


# ---- Pure transforms ----

def world_to_ego(
    cloud_xyz: np.ndarray,
    ego_pos: np.ndarray,
    ego_heading_rad: float,
) -> np.ndarray:
    """Translate then rotate Nx3 point cloud from world to ego frame.

    Convention: ego frame is +Y forward, +X right, +Z up. World heading is
    `atan2(dir_y, dir_x)` (heading=0 means ego faces world +X). The rotation
    angle applied is θ = π/2 − heading so that the ego forward direction
    aligns with +Y in the ego frame.

    Z axis is invariant — we only rotate in the XY plane.
    """
    if cloud_xyz.shape[0] == 0:
        return cloud_xyz.astype(np.float32, copy=False)

    translated = (cloud_xyz - ego_pos).astype(np.float32, copy=False)
    theta = math.pi / 2.0 - float(ego_heading_rad)
    cos_t = math.cos(theta)
    sin_t = math.sin(theta)
    x_rot = translated[:, 0] * cos_t - translated[:, 1] * sin_t
    y_rot = translated[:, 0] * sin_t + translated[:, 1] * cos_t
    return np.stack([x_rot, y_rot, translated[:, 2]], axis=1).astype(np.float32, copy=False)


def downsample(cloud_xyz: np.ndarray, stride: int = LIDAR_DOWNSAMPLE_STRIDE) -> np.ndarray:
    """Stride-sample an Nx3 cloud. `stride=1` is identity."""
    if stride <= 1:
        return cloud_xyz
    return cloud_xyz[::stride]


def encode_cloud_b64(cloud_xyz: np.ndarray) -> str:
    """Encode an Nx3 float32 cloud as a base64 string of its raw bytes.

    The wire format is a packed `Float32Array` (no separators). The JS side
    decodes with `atob → Uint8Array.buffer → Float32Array`.
    """
    if cloud_xyz.dtype != np.float32:
        raise ValueError(f"expected float32, got {cloud_xyz.dtype}")
    if cloud_xyz.size == 0:
        return ""
    return base64.b64encode(cloud_xyz.tobytes()).decode("ascii")
