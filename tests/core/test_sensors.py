import base64

import numpy as np
import pytest

from beampilot.core.sensors import (
    LIDAR_DOWNSAMPLE_STRIDE,
    downsample,
    encode_cloud_b64,
    world_to_ego,
)


# ---------- world_to_ego ----------

def test_world_to_ego_heading_pi_over_2_at_origin():
    """When ego faces +Y (heading=pi/2), world frame == ego frame for a point at origin."""
    cloud = np.array([[3.0, 4.0, 5.0]], dtype=np.float32)
    ego_pos = np.array([0.0, 0.0, 0.0], dtype=np.float32)
    out = world_to_ego(cloud, ego_pos, ego_heading_rad=np.pi / 2)
    np.testing.assert_allclose(out, cloud, atol=1e-5)


def test_world_to_ego_translation_only():
    """With heading=pi/2 and a point at ego_pos exactly, ego-frame result is the origin."""
    cloud = np.array([[10.0, 20.0, 30.0]], dtype=np.float32)
    ego_pos = np.array([10.0, 20.0, 30.0], dtype=np.float32)
    out = world_to_ego(cloud, ego_pos, ego_heading_rad=np.pi / 2)
    np.testing.assert_allclose(out, [[0.0, 0.0, 0.0]], atol=1e-5)


def test_world_to_ego_heading_zero_rotates_world_x_to_ego_y():
    """heading=0 means ego faces +X. A world point 5m east of ego should be 5m forward (+Y) in ego frame."""
    cloud = np.array([[5.0, 0.0, 0.0]], dtype=np.float32)
    ego_pos = np.array([0.0, 0.0, 0.0], dtype=np.float32)
    out = world_to_ego(cloud, ego_pos, ego_heading_rad=0.0)
    np.testing.assert_allclose(out, [[0.0, 5.0, 0.0]], atol=1e-5)


def test_world_to_ego_point_to_ego_left():
    """heading=0 (facing east); a world point 5m north is to ego's left → -X in ego frame."""
    cloud = np.array([[0.0, 5.0, 0.0]], dtype=np.float32)
    ego_pos = np.array([0.0, 0.0, 0.0], dtype=np.float32)
    out = world_to_ego(cloud, ego_pos, ego_heading_rad=0.0)
    np.testing.assert_allclose(out, [[-5.0, 0.0, 0.0]], atol=1e-5)


def test_world_to_ego_preserves_z():
    """The Z axis is invariant (no roll/pitch in this transform)."""
    cloud = np.array([[1.0, 2.0, 7.5], [3.0, 4.0, -1.5]], dtype=np.float32)
    ego_pos = np.array([0.0, 0.0, 0.0], dtype=np.float32)
    out = world_to_ego(cloud, ego_pos, ego_heading_rad=0.0)
    np.testing.assert_allclose(out[:, 2], [7.5, -1.5], atol=1e-5)


def test_world_to_ego_returns_float32():
    cloud = np.array([[1.0, 2.0, 3.0]], dtype=np.float64)
    out = world_to_ego(cloud, np.array([0.0, 0.0, 0.0], dtype=np.float64), 0.0)
    assert out.dtype == np.float32


def test_world_to_ego_empty_cloud():
    cloud = np.zeros((0, 3), dtype=np.float32)
    out = world_to_ego(cloud, np.array([1.0, 2.0, 3.0], dtype=np.float32), 0.5)
    assert out.shape == (0, 3)


# ---------- downsample ----------

def test_downsample_default_stride():
    cloud = np.arange(30, dtype=np.float32).reshape(10, 3)
    out = downsample(cloud)
    expected_count = (10 + LIDAR_DOWNSAMPLE_STRIDE - 1) // LIDAR_DOWNSAMPLE_STRIDE
    assert out.shape == (expected_count, 3)


def test_downsample_explicit_stride():
    cloud = np.arange(30, dtype=np.float32).reshape(10, 3)
    out = downsample(cloud, stride=2)
    assert out.shape == (5, 3)
    np.testing.assert_array_equal(out[0], cloud[0])
    np.testing.assert_array_equal(out[1], cloud[2])


def test_downsample_stride_one_is_identity():
    cloud = np.arange(30, dtype=np.float32).reshape(10, 3)
    out = downsample(cloud, stride=1)
    np.testing.assert_array_equal(out, cloud)


def test_downsample_empty():
    cloud = np.zeros((0, 3), dtype=np.float32)
    out = downsample(cloud, stride=4)
    assert out.shape == (0, 3)


# ---------- encode_cloud_b64 ----------

def test_encode_cloud_b64_roundtrip():
    cloud = np.array([[1.5, -2.5, 3.5], [4.0, 5.0, 6.0]], dtype=np.float32)
    encoded = encode_cloud_b64(cloud)
    assert isinstance(encoded, str)
    decoded = np.frombuffer(base64.b64decode(encoded), dtype=np.float32).reshape(-1, 3)
    np.testing.assert_array_equal(decoded, cloud)


def test_encode_cloud_b64_empty():
    cloud = np.zeros((0, 3), dtype=np.float32)
    encoded = encode_cloud_b64(cloud)
    assert encoded == ""


def test_encode_cloud_b64_requires_float32():
    cloud = np.array([[1.0, 2.0, 3.0]], dtype=np.float64)
    with pytest.raises(ValueError):
        encode_cloud_b64(cloud)


# ---------- build_lidar_kwargs ----------

def test_build_lidar_kwargs_has_critical_360_mode_keys():
    """Lock the keys that make this a 360° streaming LiDAR — they are easy to break by accident."""
    from beampilot.core.sensors import build_lidar_kwargs
    kwargs = build_lidar_kwargs()
    assert kwargs["is_360_mode"] is True
    assert kwargs["is_using_shared_memory"] is True
    assert kwargs["is_streaming"] is True
    assert kwargs["horizontal_angle"] == 360
    assert kwargs["vertical_resolution"] == 64
    assert kwargs["max_distance"] == 100.0
    assert kwargs["frequency"] == 20


def test_build_lidar_kwargs_returns_independent_copies():
    """Mutating one returned dict must not affect a subsequent call."""
    from beampilot.core.sensors import build_lidar_kwargs
    a = build_lidar_kwargs()
    a["vertical_resolution"] = 0
    b = build_lidar_kwargs()
    assert b["vertical_resolution"] == 64
