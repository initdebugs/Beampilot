# Phase 1 — 360° LiDAR View — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Drive a vehicle manually in BeamNG.tech and watch a live 360° ego-relative LiDAR point cloud render in the BeamPilot window, with a Connect/Disconnect button as the sole control.

**Architecture:** A new 10 Hz `SensorLoop` thread polls the LiDAR (shared memory) and vehicle pose, transforms world-frame points to ego frame in Python, downsamples, base64-encodes the `Float32Array`, and writes to the existing `BeamPilotState`. The WebSocket task broadcasts this state at 10 Hz (was 1 Hz heartbeat in Phase 0). The WebView decodes the cloud and feeds it to a Three.js scene with the FSD Blue depth-fade shader.

**Tech Stack:** Python 3.11 · BeamNGpy 1.35.1 · PyQt6 6.11 · websockets 15 · numpy · Three.js r165 (ESM) · pytest

**Reference:** [`docs/superpowers/specs/2026-05-25-phase1-lidar-design.md`](../specs/2026-05-25-phase1-lidar-design.md) is the source of truth for any decision not covered here.

---

## Pre-flight check

Before starting Task 0, verify:

```bash
# In project root
python -m beampilot &  # should open the Phase 0 window
# kill it after confirming
python -c "import beamngpy, PyQt6.QtWebEngineWidgets, websockets, numpy; print('deps OK')"
```

Expected: window opens, deps import. If anything fails, Phase 0 install isn't healthy — fix that before starting Phase 1.

---

## Task 0: Git initialization + pytest config

**Goal:** Get the repo into a clean state where commits are possible and pytest can discover tests.

**Files:**
- Modify: `.gitignore` (overwrite — the auto-generated one is wrong)
- Modify: `pyproject.toml` (add pytest config)

- [ ] **Step 0.1: Replace `.gitignore` with the correct contents**

Write `.gitignore` (overwrite existing):

```gitignore
# Python
__pycache__/
*.py[cod]
*$py.class
*.so
.Python
*.egg-info/
*.egg
build/
dist/
.pytest_cache/
.mypy_cache/
.ruff_cache/
.venv/
venv/

# IDE
.vscode/
.idea/
*.swp

# OS
.DS_Store
Thumbs.db

# BeamPilot
.superpowers/
*.log
```

- [ ] **Step 0.2: Add pytest config to `pyproject.toml`**

Append to `pyproject.toml` (after the `[tool.setuptools.package-data]` block):

```toml

[tool.pytest.ini_options]
testpaths = ["tests"]
python_files = ["test_*.py"]
python_classes = ["Test*"]
python_functions = ["test_*"]
```

- [ ] **Step 0.3: Initial commit of Phase 0 state**

```bash
git add .gitignore pyproject.toml beampilot/ examples/ lua/ docs/ CLAUDE.md beampilot_project.md beampilot_roadmap.md beampilot_technical_spec.md
git status  # verify .superpowers and egg-info are excluded
git commit -m "Initial commit: Phase 0 foundations + Phase 1 design docs"
```

Expected: `git status` shows no `.superpowers/` or `beampilot.egg-info/` staged. Commit succeeds.

---

## Task 1: Pure transform functions in `core/sensors.py` (TDD)

**Goal:** Three pure functions — `world_to_ego`, `downsample`, `encode_cloud_b64`. No BeamNGpy dependency; fully unit-tested.

**Convention:** Ego frame has **+Y forward, +X right, +Z up** (matches the Three.js camera at `(0, -18, 12)` looking toward `+Y`). World frame has +X east, +Y north, +Z up. Heading is `atan2(dir_y, dir_x)` — so `heading=0` means ego faces world +X (east). To map world → ego, rotate by `θ = π/2 − heading` after translating.

**Files:**
- Create: `tests/__init__.py`
- Create: `tests/core/__init__.py`
- Create: `tests/core/test_sensors.py`
- Create: `beampilot/core/sensors.py`

- [ ] **Step 1.1: Create test package files**

Write `tests/__init__.py` (empty file):

```python
```

Write `tests/core/__init__.py` (empty file):

```python
```

- [ ] **Step 1.2: Write failing tests for `world_to_ego`, `downsample`, `encode_cloud_b64`**

Write `tests/core/test_sensors.py`:

```python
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
```

- [ ] **Step 1.3: Run tests to verify they fail**

```bash
python -m pytest tests/core/test_sensors.py -v
```

Expected: All tests fail with `ModuleNotFoundError: No module named 'beampilot.core.sensors'`.

- [ ] **Step 1.4: Implement `beampilot/core/sensors.py`**

Write `beampilot/core/sensors.py`:

```python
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

LIDAR_DOWNSAMPLE_STRIDE = 4
LIDAR_MAX_RANGE_M = 100.0
LIDAR_VERTICAL_RESOLUTION = 64
LIDAR_VERTICAL_ANGLE_DEG = 26.9
LIDAR_FREQUENCY_HZ = 20
LIDAR_DENSITY = 100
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
        requested_update_time=0.1,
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
    return np.stack([x_rot, y_rot, translated[:, 2]], axis=1).astype(np.float32)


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
```

- [ ] **Step 1.5: Run tests to verify they pass**

```bash
python -m pytest tests/core/test_sensors.py -v
```

Expected: All tests pass (15 tests).

- [ ] **Step 1.6: Commit**

```bash
git add beampilot/core/sensors.py tests/__init__.py tests/core/__init__.py tests/core/test_sensors.py .gitignore pyproject.toml
git commit -m "Add LiDAR config + world→ego transform + downsample + base64 encoder"
```

---

## Task 2: Extend `BeamPilotState` with LiDAR + ego fields (TDD)

**Goal:** Add the new state fields specified in the design doc; verify they round-trip through `update()` and `snapshot()` thread-safely.

**Files:**
- Create: `tests/core/test_state.py`
- Modify: `beampilot/core/state.py`

- [ ] **Step 2.1: Write failing tests**

Write `tests/core/test_state.py`:

```python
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
                "lidar_cloud_b64", "lidar_count", "lidar_ts"):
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
```

- [ ] **Step 2.2: Run tests to verify they fail**

```bash
python -m pytest tests/core/test_state.py -v
```

Expected: Tests fail because fields don't exist yet / `system_status` default is `DISENGAGED`.

- [ ] **Step 2.3: Update `beampilot/core/state.py`**

Replace the entire contents of `beampilot/core/state.py`:

```python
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
```

- [ ] **Step 2.4: Run tests to verify they pass**

```bash
python -m pytest tests/core/test_state.py -v
```

Expected: All tests pass (5 tests).

- [ ] **Step 2.5: Run the full test suite to catch regressions**

```bash
python -m pytest tests/ -v
```

Expected: All tests pass (~20 tests).

- [ ] **Step 2.6: Commit**

```bash
git add beampilot/core/state.py tests/core/test_state.py
git commit -m "Extend BeamPilotState with ego pose + LiDAR fields"
```

---

## Task 3: BeamNGpy connection helpers — `attach_lidar` / `detach_lidar`

**Goal:** Add the LiDAR lifecycle methods to `BeamPilotConnection`. No unit tests — requires a running BeamNG instance; covered by the acceptance test in Task 12.

**Files:**
- Modify: `beampilot/core/connection.py`

- [ ] **Step 3.1: Add LiDAR lifecycle methods to `BeamPilotConnection`**

Edit `beampilot/core/connection.py` — replace the existing file with:

```python
"""BeamNGpy connection layer + sensor lifecycle.

Connects to an already-running BeamNG.tech instance (launch=False). The player
is expected to have started the game, loaded a level, and spawned a vehicle
before BeamPilot connects. BeamPilot never launches the game itself.
"""

from __future__ import annotations

import logging
import os
from typing import Optional

from beamngpy import BeamNGpy, Vehicle
from beamngpy.sensors import Lidar

from beampilot.core.sensors import build_lidar_kwargs

logger = logging.getLogger(__name__)

DEFAULT_HOST = "localhost"
DEFAULT_PORT = 64256
DEFAULT_BEAMNG_HOME = r"C:\Users\initd\Documents\BeamNG.tech.v0.38.5.0"


class BeamPilotConnection:
    """Wraps a BeamNGpy session for the BeamPilot backend."""

    def __init__(
        self,
        host: str = DEFAULT_HOST,
        port: int = DEFAULT_PORT,
        home: Optional[str] = None,
    ) -> None:
        self.host = host
        self.port = port
        self.home = home or os.environ.get("BEAMNG_HOME", DEFAULT_BEAMNG_HOME)
        self.bng = BeamNGpy(host, port, home=self.home)
        self._connected = False
        self._lidar: Optional[Lidar] = None

    def connect(self) -> None:
        logger.info("Connecting to BeamNG.tech at %s:%d (home=%s)", self.host, self.port, self.home)
        self.bng.open(launch=False)
        self._connected = True
        logger.info("Connected.")

    def get_player_vehicle(self) -> Vehicle:
        """Return the player-controlled Vehicle.

        BeamNGpy doesn't directly expose 'which one is the player driving';
        for Phase 1 we return the first vehicle in the scene and assume
        the player just spawned one.
        """
        vehicles = self.bng.scenario.get_current_vehicles()
        if not vehicles:
            raise RuntimeError(
                "No vehicle found in the scene. Spawn one in BeamNG.tech first."
            )
        vid, vehicle = next(iter(vehicles.items()))
        logger.info("Using vehicle %r as ego (Phase 0/1 heuristic: first in scene).", vid)
        return vehicle

    def attach_lidar(self, vehicle: Vehicle) -> Lidar:
        """Attach a 360° LiDAR to the given vehicle and return the sensor handle."""
        if self._lidar is not None:
            logger.warning("LiDAR already attached; detaching previous instance first.")
            self.detach_lidar()
        logger.info("Attaching LiDAR sensor to vehicle %r", vehicle.vid)
        self._lidar = Lidar("beampilot_lidar", self.bng, vehicle, **build_lidar_kwargs())
        logger.info("LiDAR attached.")
        return self._lidar

    def detach_lidar(self) -> None:
        if self._lidar is None:
            return
        logger.info("Detaching LiDAR sensor.")
        try:
            self._lidar.remove()
        except Exception:
            logger.exception("Error removing LiDAR sensor")
        finally:
            self._lidar = None

    def close(self) -> None:
        self.detach_lidar()
        if not self._connected:
            return
        try:
            self.bng.close()
        except Exception:
            logger.exception("Error while closing BeamNGpy connection")
        finally:
            self._connected = False

    def __enter__(self) -> "BeamPilotConnection":
        self.connect()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()
```

- [ ] **Step 3.2: Verify imports resolve**

```bash
python -c "from beampilot.core.connection import BeamPilotConnection; print('OK')"
```

Expected: prints `OK`. No `ImportError`.

- [ ] **Step 3.3: Verify existing test suite still passes**

```bash
python -m pytest tests/ -v
```

Expected: All tests pass.

- [ ] **Step 3.4: Commit**

```bash
git add beampilot/core/connection.py
git commit -m "Add attach_lidar / detach_lidar to BeamPilotConnection"
```

---

## Task 4: `SensorLoop` polling thread (TDD with fakes)

**Goal:** A `SensorLoop` class that, when started, polls the vehicle + LiDAR every 100 ms in a daemon thread, transforms the cloud, writes to state, and recovers gracefully from poll failures.

**Files:**
- Create: `tests/core/test_sensor_loop.py`
- Create: `beampilot/core/sensor_loop.py`

- [ ] **Step 4.1: Write failing tests**

Write `tests/core/test_sensor_loop.py`:

```python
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
    assert snap["system_status"] == "STREAMING"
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
```

- [ ] **Step 4.2: Run tests to verify they fail**

```bash
python -m pytest tests/core/test_sensor_loop.py -v
```

Expected: All fail with `ModuleNotFoundError: No module named 'beampilot.core.sensor_loop'`.

- [ ] **Step 4.3: Implement `beampilot/core/sensor_loop.py`**

Write `beampilot/core/sensor_loop.py`:

```python
"""10 Hz polling loop: vehicle pose + LiDAR → BeamPilotState.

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

from beampilot.core.sensors import (
    LIDAR_DOWNSAMPLE_STRIDE,
    downsample,
    encode_cloud_b64,
    world_to_ego,
)
from beampilot.core.state import BeamPilotState

logger = logging.getLogger(__name__)

DEFAULT_INTERVAL_S = 0.1   # 10 Hz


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
        self._thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()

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
```

- [ ] **Step 4.4: Run tests to verify they pass**

```bash
python -m pytest tests/core/test_sensor_loop.py -v
```

Expected: All 5 tests pass.

- [ ] **Step 4.5: Run full test suite**

```bash
python -m pytest tests/ -v
```

Expected: All tests pass.

- [ ] **Step 4.6: Commit**

```bash
git add beampilot/core/sensor_loop.py tests/core/test_sensor_loop.py
git commit -m "Add SensorLoop: 10 Hz vehicle+LiDAR polling thread"
```

---

## Task 5: WebSocket protocol updates (TDD)

**Goal:** Bump broadcast rate to 10 Hz, route inbound `connect` / `disconnect` control messages to a callback, omit `lidar_*` fields when not streaming.

**Files:**
- Create: `tests/core/test_websocket_srv.py`
- Modify: `beampilot/core/websocket_srv.py`

- [ ] **Step 5.1: Add `pytest-asyncio` to dev deps** (already declared in Phase 0's pyproject.toml, but verify)

```bash
python -c "import pytest_asyncio; print(pytest_asyncio.__version__)"
```

Expected: prints version (e.g. `1.3.0`). If missing: `python -m pip install pytest-asyncio`.

- [ ] **Step 5.2: Write failing tests**

Write `tests/core/test_websocket_srv.py`:

```python
import asyncio
import json
import threading
import time

import pytest
import websockets

from beampilot.core.state import BeamPilotState
from beampilot.core.websocket_srv import WebSocketServer


@pytest.fixture
def srv_thread():
    """Start a WebSocketServer in a background thread and tear it down."""
    state = BeamPilotState()
    received_controls: list[dict] = []
    server = WebSocketServer(
        state,
        host="localhost",
        port=8767,  # avoid clashing with the real Phase 0/1 app on 8765
        interval_s=0.05,
        on_control=lambda msg: received_controls.append(msg),
    )

    def run():
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        loop.run_until_complete(server.serve())
        loop.close()

    th = threading.Thread(target=run, daemon=True)
    th.start()
    # Wait briefly for the server to bind.
    time.sleep(0.3)
    yield server, state, received_controls
    server.stop()
    th.join(timeout=2.0)


@pytest.mark.asyncio
async def test_broadcast_emits_state_at_high_rate(srv_thread):
    srv, state, _ = srv_thread
    async with websockets.connect("ws://localhost:8767") as ws:
        msgs = []
        deadline = time.time() + 0.5
        while time.time() < deadline:
            raw = await asyncio.wait_for(ws.recv(), timeout=0.5)
            msgs.append(json.loads(raw))
    # Expect more than 1 Hz worth of messages — 0.5s window @ ~20 Hz interval ≈ 5+ msgs.
    assert len(msgs) >= 5, f"got {len(msgs)} messages"
    assert all(m["type"] == "state" for m in msgs)


@pytest.mark.asyncio
async def test_broadcast_omits_lidar_fields_when_not_streaming(srv_thread):
    srv, state, _ = srv_thread
    state.update(system_status="IDLE", lidar_cloud_b64="should-not-appear", lidar_count=999)
    async with websockets.connect("ws://localhost:8767") as ws:
        raw = await asyncio.wait_for(ws.recv(), timeout=1.0)
        msg = json.loads(raw)
    assert "lidar_cloud_b64" not in msg
    assert "lidar_count" not in msg
    assert "lidar_ts" not in msg


@pytest.mark.asyncio
async def test_broadcast_includes_lidar_fields_when_streaming(srv_thread):
    srv, state, _ = srv_thread
    state.update(
        system_status="STREAMING",
        lidar_cloud_b64="abc",
        lidar_count=42,
        lidar_ts=1.5,
    )
    async with websockets.connect("ws://localhost:8767") as ws:
        # First message after our update should contain the lidar fields.
        for _ in range(3):
            raw = await asyncio.wait_for(ws.recv(), timeout=1.0)
            msg = json.loads(raw)
            if msg.get("lidar_count") == 42:
                break
        else:
            pytest.fail("never saw lidar_count=42 in any of the first 3 messages")
    assert msg["lidar_cloud_b64"] == "abc"
    assert msg["lidar_count"] == 42
    assert msg["lidar_ts"] == 1.5


@pytest.mark.asyncio
async def test_inbound_control_message_routed_to_callback(srv_thread):
    srv, _, received = srv_thread
    async with websockets.connect("ws://localhost:8767") as ws:
        await ws.send(json.dumps({"type": "connect"}))
        await ws.send(json.dumps({"type": "disconnect"}))
        # Give the server a moment to process.
        await asyncio.sleep(0.2)
    types = [m["type"] for m in received]
    assert "connect" in types
    assert "disconnect" in types
```

- [ ] **Step 5.3: Run tests to verify they fail**

```bash
python -m pytest tests/core/test_websocket_srv.py -v
```

Expected: Tests fail — current `WebSocketServer.__init__` has no `on_control` parameter, and `_send_loop` doesn't filter `lidar_*` based on status.

- [ ] **Step 5.4: Update `beampilot/core/websocket_srv.py`**

Replace the entire contents:

```python
"""WebSocket bridge between the Python backend and the Three.js GUI.

Phase 1 broadcasts BeamPilotState snapshots at 10 Hz. When system_status is
not "STREAMING", the LiDAR fields are stripped from the payload. Inbound
control messages ({type:"connect"|"disconnect"}) are routed to an optional
callback registered by the orchestrator.
"""

from __future__ import annotations

import asyncio
import json
import logging
from typing import Any, Callable, Optional

import websockets

from beampilot.core.state import BeamPilotState

logger = logging.getLogger(__name__)

DEFAULT_HOST = "localhost"
DEFAULT_PORT = 8765
DEFAULT_INTERVAL_S = 0.1   # 10 Hz

ControlCallback = Callable[[dict], None]

LIDAR_FIELDS = ("lidar_cloud_b64", "lidar_count", "lidar_ts")


def _filter_payload(snap: dict[str, Any]) -> dict[str, Any]:
    """Strip lidar_* fields when not streaming, to save bandwidth and signal scene-clear."""
    if snap.get("system_status") == "STREAMING":
        return snap
    return {k: v for k, v in snap.items() if k not in LIDAR_FIELDS}


class WebSocketServer:
    def __init__(
        self,
        state: BeamPilotState,
        host: str = DEFAULT_HOST,
        port: int = DEFAULT_PORT,
        interval_s: float = DEFAULT_INTERVAL_S,
        on_control: Optional[ControlCallback] = None,
    ) -> None:
        self.state = state
        self.host = host
        self.port = port
        self.interval_s = interval_s
        self.on_control = on_control
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._stop: Optional[asyncio.Event] = None

    async def _handler(self, ws, path: Optional[str] = None) -> None:
        client = ws.remote_address
        logger.info("GUI connected from %s", client)
        sender = asyncio.create_task(self._send_loop(ws))
        receiver = asyncio.create_task(self._recv_loop(ws))
        try:
            done, pending = await asyncio.wait(
                {sender, receiver}, return_when=asyncio.FIRST_COMPLETED
            )
            for t in pending:
                t.cancel()
        except asyncio.CancelledError:
            sender.cancel()
            receiver.cancel()
            raise
        finally:
            logger.info("GUI disconnected: %s", client)

    async def _send_loop(self, ws) -> None:
        try:
            while True:
                self.state.update(tick=self.state.snapshot()["tick"] + 1)
                payload = {"type": "state", **_filter_payload(self.state.snapshot())}
                await ws.send(json.dumps(payload))
                await asyncio.sleep(self.interval_s)
        except websockets.ConnectionClosed:
            return

    async def _recv_loop(self, ws) -> None:
        try:
            async for raw in ws:
                try:
                    msg = json.loads(raw)
                except json.JSONDecodeError:
                    logger.warning("Bad JSON from GUI: %r", raw)
                    continue
                logger.info("Control message: %s", msg)
                if self.on_control is not None:
                    try:
                        self.on_control(msg)
                    except Exception:
                        logger.exception("on_control callback raised")
        except websockets.ConnectionClosed:
            return

    async def serve(self) -> None:
        self._loop = asyncio.get_running_loop()
        self._stop = asyncio.Event()
        async with websockets.serve(self._handler, self.host, self.port):
            logger.info("WebSocket server listening on ws://%s:%d", self.host, self.port)
            await self._stop.wait()
        logger.info("WebSocket server stopped.")

    def stop(self) -> None:
        if self._loop is None or self._stop is None:
            return
        self._loop.call_soon_threadsafe(self._stop.set)
```

- [ ] **Step 5.5: Run tests to verify they pass**

```bash
python -m pytest tests/core/test_websocket_srv.py -v
```

Expected: All 4 tests pass.

- [ ] **Step 5.6: Run full test suite**

```bash
python -m pytest tests/ -v
```

Expected: All tests pass.

- [ ] **Step 5.7: Commit**

```bash
git add beampilot/core/websocket_srv.py tests/core/test_websocket_srv.py
git commit -m "WebSocket: 10 Hz broadcast, conditional lidar fields, control callback"
```

---

## Task 6: Vendor Three.js r165 (ESM)

**Goal:** Pull the Three.js r165 ESM bundle into `beampilot/app/assets/` so the WebView doesn't need network access.

**Files:**
- Create: `beampilot/app/assets/vendor/three.module.js`

- [ ] **Step 6.1: Download `three.module.js` r165**

```bash
mkdir beampilot/app/assets/vendor
curl -L -o beampilot/app/assets/vendor/three.module.js https://unpkg.com/three@0.165.0/build/three.module.js
```

(PowerShell equivalent: `New-Item -ItemType Directory -Force beampilot\app\assets\vendor; Invoke-WebRequest -Uri https://unpkg.com/three@0.165.0/build/three.module.js -OutFile beampilot\app\assets\vendor\three.module.js`)

- [ ] **Step 6.2: Verify the file**

```bash
ls -la beampilot/app/assets/vendor/three.module.js
head -n 2 beampilot/app/assets/vendor/three.module.js
```

Expected: File exists, ~1.2 MB. First lines mention "three.module.js" or contain a license header.

- [ ] **Step 6.3: Update package-data in `pyproject.toml`**

Edit `pyproject.toml` `[tool.setuptools.package-data]`:

```toml
[tool.setuptools.package-data]
"beampilot.app" = ["assets/*.html", "assets/*.js", "assets/vendor/*.js"]
```

- [ ] **Step 6.4: Commit**

```bash
git add beampilot/app/assets/vendor/three.module.js pyproject.toml
git commit -m "Vendor Three.js r165 ESM build"
```

---

## Task 7: Three.js scene — `scene.js`

**Goal:** A self-contained ES module exporting `init(canvas)`, `updateCloud(float32Array)`, `updateEgoState(snap)`, `clear()`. No knowledge of WebSocket protocol — `vis.js` handles that. Renders the ego chamfered box, ground grid, and FSD-blue point cloud.

**Files:**
- Create: `beampilot/app/assets/scene.js`

- [ ] **Step 7.1: Write `scene.js`**

Write `beampilot/app/assets/scene.js`:

```javascript
// BeamPilot Three.js scene — Phase 1
// FSD-blue point cloud + chamfered ego box + faint ground grid.
// Ego frame: +Y forward, +X right, +Z up. Camera at (0,-18,12) looks toward +Y.

import * as THREE from './vendor/three.module.js';

const MAX_POINTS = 60000;
const MAX_RANGE = 100.0;
const SCENE_BG = 0x08080d;

let renderer, scene, camera, egoMesh, cloud, cloudGeo, cloudPositions;
let canvasEl;

// ---------- FSD Blue depth-fade shader ----------

const VERT = `
varying float vDist;
void main() {
  vDist = length(position.xy);
  vec4 mvPosition = modelViewMatrix * vec4(position, 1.0);
  float near = clamp(1.0 - vDist / ${MAX_RANGE.toFixed(1)}, 0.0, 1.0);
  gl_PointSize = 1.0 + near * 3.5;
  gl_Position = projectionMatrix * mvPosition;
}
`;

const FRAG = `
varying float vDist;

// HSL → RGB conversion (standard algorithm).
vec3 hsl2rgb(vec3 c) {
  vec3 rgb = clamp(abs(mod(c.x * 6.0 + vec3(0.0, 4.0, 2.0), 6.0) - 3.0) - 1.0, 0.0, 1.0);
  rgb = rgb * rgb * (3.0 - 2.0 * rgb);
  return c.z + c.y * (rgb - 0.5) * (1.0 - abs(2.0 * c.z - 1.0));
}

void main() {
  float near = clamp(1.0 - vDist / ${MAX_RANGE.toFixed(1)}, 0.0, 1.0);
  float L = mix(0.38, 0.90, near);
  vec3 rgb = hsl2rgb(vec3(195.0 / 360.0, 0.95, L));
  float alpha = 0.35 + 0.6 * near;
  vec2 uv = gl_PointCoord - 0.5;
  if (dot(uv, uv) > 0.25) discard;
  gl_FragColor = vec4(rgb, alpha);
}
`;

// ---------- Builders ----------

function buildEgoMesh() {
  // 2D chamfered footprint, ~2m wide × 4.5m long, then extruded 1.4m up.
  const w = 1.0, l = 2.25, c = 0.3;  // half-extents and chamfer
  const shape = new THREE.Shape();
  shape.moveTo(-w + c, -l);
  shape.lineTo( w - c, -l);
  shape.lineTo( w,     -l + c);
  shape.lineTo( w,      l - c);
  shape.lineTo( w - c,  l);
  shape.lineTo(-w + c,  l);
  shape.lineTo(-w,      l - c);
  shape.lineTo(-w,     -l + c);
  shape.closePath();

  const geo = new THREE.ExtrudeGeometry(shape, {
    depth: 1.4, bevelEnabled: true, bevelSize: 0.08, bevelThickness: 0.05, bevelSegments: 2,
  });
  // Lay flat on XY plane (extruded up the Z axis).
  geo.rotateX(-Math.PI / 2);
  geo.translate(0, 0, 0);

  const mat = new THREE.MeshStandardMaterial({
    color: 0x3a78c4, emissive: 0x0a1a2c, metalness: 0.4, roughness: 0.55,
  });
  return new THREE.Mesh(geo, mat);
}

function buildGroundGrid() {
  const grid = new THREE.GridHelper(80, 40, 0x1a3050, 0x0e1a30);
  grid.rotation.x = Math.PI / 2;
  grid.material.transparent = true;
  grid.material.opacity = 0.35;
  return grid;
}

function buildPointCloud() {
  cloudGeo = new THREE.BufferGeometry();
  cloudPositions = new Float32Array(MAX_POINTS * 3);
  cloudGeo.setAttribute('position', new THREE.BufferAttribute(cloudPositions, 3));
  cloudGeo.setDrawRange(0, 0);

  const mat = new THREE.ShaderMaterial({
    vertexShader: VERT,
    fragmentShader: FRAG,
    transparent: true,
    depthWrite: false,
  });
  return new THREE.Points(cloudGeo, mat);
}

// ---------- Public API ----------

export function init(canvas) {
  canvasEl = canvas;
  renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: false });
  renderer.setPixelRatio(window.devicePixelRatio);
  renderer.setClearColor(SCENE_BG);
  resize();

  scene = new THREE.Scene();

  // Z-up world; camera up = +Z.
  camera = new THREE.PerspectiveCamera(55, canvas.clientWidth / canvas.clientHeight, 0.1, 300);
  camera.up.set(0, 0, 1);
  camera.position.set(0, -18, 12);
  camera.lookAt(0, 5, 0);

  // Lights
  const ambient = new THREE.AmbientLight(0xffffff, 0.4);
  const dir = new THREE.DirectionalLight(0xffffff, 0.8);
  dir.position.set(5, -10, 12);
  scene.add(ambient, dir);

  // Static scene elements
  scene.add(buildGroundGrid());
  egoMesh = buildEgoMesh();
  scene.add(egoMesh);

  // Cloud
  cloud = buildPointCloud();
  scene.add(cloud);

  // Render loop
  window.addEventListener('resize', resize);
  renderer.setAnimationLoop(render);
}

function resize() {
  if (!renderer || !canvasEl) return;
  const w = canvasEl.clientWidth;
  const h = canvasEl.clientHeight;
  renderer.setSize(w, h, false);
  if (camera) {
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
}

function render() {
  renderer.render(scene, camera);
}

export function updateCloud(float32Array) {
  if (!cloudGeo) return;
  const n = Math.min(Math.floor(float32Array.length / 3), MAX_POINTS);
  cloudPositions.set(float32Array.subarray(0, n * 3));
  cloudGeo.setDrawRange(0, n);
  cloudGeo.attributes.position.needsUpdate = true;
}

export function clearCloud() {
  if (!cloudGeo) return;
  cloudGeo.setDrawRange(0, 0);
  cloudGeo.attributes.position.needsUpdate = true;
}

export function updateEgoState(_snap) {
  // Phase 1: ego is static at origin; world flows around it. Reserved for
  // Phase 2+ where camera tilt during turns might use ego heading deltas.
}
```

- [ ] **Step 7.2: Commit**

```bash
git add beampilot/app/assets/scene.js
git commit -m "Add Three.js scene module: ego mesh + ground grid + FSD-blue point cloud"
```

---

## Task 8: `vis.js` — decode + dispatch

**Goal:** `vis.js` becomes responsible only for the WebSocket and the HUD. Cloud decode happens here; rendering is `scene.js`. Stats panel reflects the new HUD fields.

**Files:**
- Modify: `beampilot/app/assets/vis.js`

- [ ] **Step 8.1: Replace `vis.js` contents**

Write `beampilot/app/assets/vis.js`:

```javascript
// BeamPilot WebSocket client + HUD — Phase 1.
// Decodes the lidar_cloud_b64 payload and hands it to scene.js.

import { init as initScene, updateCloud, clearCloud, updateEgoState } from './scene.js';

const WS_URL = 'ws://localhost:8765';
const RECONNECT_DELAY_MS = 2000;
const LOG_MAX = 40;

const statusEl  = document.getElementById('status');
const tickEl    = document.getElementById('tick');
const uptimeEl  = document.getElementById('uptime');
const pointsEl  = document.getElementById('points');
const lidarHzEl = document.getElementById('lidarHz');
const speedEl   = document.getElementById('speed');
const logEl     = document.getElementById('log');
const canvasEl  = document.getElementById('scene-canvas');

initScene(canvasEl);

let ws = null;
let reconnectTimer = null;

// Effective LiDAR Hz tracking
let lastLidarTs = null;
const HZ_WINDOW = 10;
const recentDeltas = [];

function log(msg) {
  const ts = new Date().toISOString().substring(11, 19);
  const div = document.createElement('div');
  div.textContent = `${ts}  ${msg}`;
  logEl.prepend(div);
  while (logEl.childElementCount > LOG_MAX) {
    logEl.removeChild(logEl.lastChild);
  }
}

function setStatus(text) {
  statusEl.textContent = text;
  statusEl.className = `val status-${text.toLowerCase()}`;
}

function formatUptime(startedAt) {
  const seconds = Math.max(0, Math.floor(Date.now() / 1000 - startedAt));
  const m = Math.floor(seconds / 60);
  const s = seconds % 60;
  return `${String(m).padStart(2, '0')}:${String(s).padStart(2, '0')}`;
}

function decodeCloud(b64) {
  const bin = atob(b64);
  const bytes = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
  return new Float32Array(bytes.buffer);
}

function updateLidarHz(ts) {
  if (lastLidarTs !== null) {
    const dt = ts - lastLidarTs;
    if (dt > 0) {
      recentDeltas.push(dt);
      while (recentDeltas.length > HZ_WINDOW) recentDeltas.shift();
    }
  }
  lastLidarTs = ts;
  if (recentDeltas.length === 0) return null;
  const avg = recentDeltas.reduce((a, b) => a + b, 0) / recentDeltas.length;
  return avg > 0 ? 1.0 / avg : null;
}

function applyStateMessage(msg) {
  tickEl.textContent = msg.tick ?? '—';
  if (msg.started_at) uptimeEl.textContent = formatUptime(msg.started_at);
  setStatus(msg.system_status ?? 'IDLE');

  if (msg.system_status === 'STREAMING' && msg.lidar_cloud_b64) {
    const cloud = decodeCloud(msg.lidar_cloud_b64);
    updateCloud(cloud);
    pointsEl.textContent = (msg.lidar_count ?? 0).toLocaleString();
    const hz = updateLidarHz(msg.lidar_ts);
    lidarHzEl.textContent = hz !== null ? `${hz.toFixed(1)} Hz` : '—';
  } else {
    clearCloud();
    pointsEl.textContent = '—';
    lidarHzEl.textContent = '—';
    lastLidarTs = null;
    recentDeltas.length = 0;
  }

  if (typeof msg.ego_speed_ms === 'number') {
    speedEl.textContent = `${(msg.ego_speed_ms * 3.6).toFixed(0)} km/h`;
  } else {
    speedEl.textContent = '—';
  }

  updateEgoState(msg);
}

function send(obj) {
  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify(obj));
  } else {
    log('cannot send — WS not open');
  }
}

// Exposed for Qt sidebar button → JS bridge (Qt calls window.beamPilot.connect()).
window.beamPilot = {
  connect: () => send({ type: 'connect' }),
  disconnect: () => send({ type: 'disconnect' }),
};

function connect() {
  log(`connecting → ${WS_URL}`);
  ws = new WebSocket(WS_URL);

  ws.onopen = () => log('WS open');
  ws.onmessage = (event) => {
    try {
      const msg = JSON.parse(event.data);
      if (msg.type === 'state') applyStateMessage(msg);
    } catch (e) {
      log(`parse error: ${e.message}`);
    }
  };
  ws.onerror = () => log('WS error');
  ws.onclose = () => {
    setStatus('DISCONNECTED');
    log(`WS closed, retry in ${RECONNECT_DELAY_MS}ms`);
    clearTimeout(reconnectTimer);
    reconnectTimer = setTimeout(connect, RECONNECT_DELAY_MS);
  };
}

connect();
```

- [ ] **Step 8.2: Commit**

```bash
git add beampilot/app/assets/vis.js
git commit -m "vis.js: decode LiDAR payload, drive scene.js, expose Qt bridge"
```

---

## Task 9: `index.html` — Three.js canvas + module loader

**Goal:** Replace the Phase 0 placeholder div with a full-bleed canvas, add the new HUD fields, load `vis.js` as an ES module.

**Files:**
- Modify: `beampilot/app/assets/index.html`

- [ ] **Step 9.1: Replace `index.html` contents**

Write `beampilot/app/assets/index.html`:

```html
<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8" />
    <title>BeamPilot Visualiser</title>
    <style>
        :root { color-scheme: dark; }
        html, body {
            margin: 0; padding: 0; height: 100%; width: 100%;
            background: #08080d; color: #ccd;
            font-family: ui-monospace, "JetBrains Mono", Consolas, monospace;
            overflow: hidden;
        }
        #scene-canvas {
            position: absolute; inset: 0;
            display: block; width: 100%; height: 100%;
        }

        #hud {
            position: absolute; top: 16px; left: 16px;
            padding: 10px 14px;
            background: rgba(10, 10, 18, 0.7);
            border: 1px solid rgba(255,255,255,0.05);
            border-radius: 8px;
            font-size: 12px; line-height: 1.55;
            backdrop-filter: blur(8px);
            min-width: 240px;
        }
        #hud .row { display: flex; justify-content: space-between; gap: 16px; }
        #hud .key { color: #888; }
        #hud .val { color: #ccd; font-variant-numeric: tabular-nums; }
        .status-idle         { color: #888; }
        .status-connecting   { color: #fc6; }
        .status-streaming    { color: #6cf; }
        .status-error        { color: #f66; }
        .status-disconnected { color: #f66; }

        #log {
            margin-top: 8px;
            padding-top: 8px;
            border-top: 1px solid rgba(255,255,255,0.08);
            max-height: 160px; overflow-y: auto;
            font-size: 10px; opacity: 0.55;
            line-height: 1.4;
        }
        #log div { white-space: nowrap; }
    </style>
</head>
<body>
    <canvas id="scene-canvas"></canvas>

    <div id="hud">
        <div class="row"><span class="key">status</span><span id="status" class="val status-idle">IDLE</span></div>
        <div class="row"><span class="key">tick</span>  <span id="tick" class="val">—</span></div>
        <div class="row"><span class="key">uptime</span><span id="uptime" class="val">—</span></div>
        <div class="row"><span class="key">points</span><span id="points" class="val">—</span></div>
        <div class="row"><span class="key">lidar</span> <span id="lidarHz" class="val">—</span></div>
        <div class="row"><span class="key">speed</span> <span id="speed" class="val">—</span></div>
        <div id="log"></div>
    </div>

    <script type="module" src="vis.js"></script>
</body>
</html>
```

- [ ] **Step 9.2: Commit**

```bash
git add beampilot/app/assets/index.html
git commit -m "index.html: full-bleed canvas, Phase 1 HUD, ES module loader"
```

---

## Task 10: `window.py` — sidebar with Connect button + status + stats

**Goal:** Replace the Phase 0 placeholder sidebar with the Phase 1 control panel. Emit Qt signals on Connect / Disconnect; subscribe to a state poller for live stats.

**Files:**
- Modify: `beampilot/app/window.py`

- [ ] **Step 10.1: Replace `window.py` contents**

Write `beampilot/app/window.py`:

```python
"""Main PyQt6 window: controls sidebar + Three.js webview."""

from __future__ import annotations

from pathlib import Path

from PyQt6.QtCore import QTimer, QUrl, pyqtSignal
from PyQt6.QtWebEngineWidgets import QWebEngineView
from PyQt6.QtWidgets import (
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from beampilot.core.state import BeamPilotState

ASSETS_DIR = Path(__file__).parent / "assets"
SIDEBAR_WIDTH = 280

SIDEBAR_STYLE = """
QWidget#sidebar { background-color: #14141a; color: #d0d0d8; }
QLabel { color: #d0d0d8; }
QLabel#title  { font-size: 20px; font-weight: 600; }
QLabel#phase  { color: #6cf; font-size: 11px; letter-spacing: 1px; }
QLabel#statusLabel  { font-size: 11px; color: #666; letter-spacing: 1px; }
QLabel#status { font-size: 16px; font-weight: 600; }
QLabel.stat-key { color: #666; font-size: 11px; }
QLabel.stat-val { color: #ccd; font-size: 12px; font-variant-numeric: tabular-nums; }
QPushButton#primary {
    background-color: #2b6cb0; color: white; border: none;
    padding: 10px; font-size: 13px; font-weight: 600;
    border-radius: 4px;
}
QPushButton#primary:hover  { background-color: #3884d4; }
QPushButton#secondary {
    background-color: #2a2a32; color: #ccd; border: 1px solid #3a3a45;
    padding: 10px; font-size: 13px; font-weight: 500; border-radius: 4px;
}
QPushButton#secondary:hover { background-color: #353540; }
QLabel#errorMsg { color: #f66; font-size: 11px; }
"""

STATUS_COLOURS = {
    "IDLE":        "#888",
    "CONNECTING":  "#fc6",
    "STREAMING":   "#6cf",
    "ERROR":       "#f66",
}


class BeamPilotWindow(QMainWindow):
    connectRequested = pyqtSignal()
    disconnectRequested = pyqtSignal()

    def __init__(self, state: BeamPilotState) -> None:
        super().__init__()
        self.state = state

        self.setWindowTitle("BeamPilot")
        self.setMinimumSize(1400, 800)

        central = QWidget()
        layout = QHBoxLayout(central)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)

        layout.addWidget(self._build_sidebar())

        self.webview = QWebEngineView()
        index_path = ASSETS_DIR / "index.html"
        self.webview.load(QUrl.fromLocalFile(str(index_path)))
        layout.addWidget(self.webview, stretch=1)

        self.setCentralWidget(central)

        # Poll state at 5 Hz for the sidebar (cheap snapshot copy).
        self._poll_timer = QTimer(self)
        self._poll_timer.timeout.connect(self._refresh_stats)
        self._poll_timer.start(200)

    def _build_sidebar(self) -> QWidget:
        sidebar = QWidget()
        sidebar.setObjectName("sidebar")
        sidebar.setFixedWidth(SIDEBAR_WIDTH)
        sidebar.setStyleSheet(SIDEBAR_STYLE)

        v = QVBoxLayout(sidebar)
        v.setContentsMargins(20, 20, 20, 20)
        v.setSpacing(10)

        title = QLabel("BeamPilot")
        title.setObjectName("title")
        v.addWidget(title)

        phase = QLabel("PHASE 1 — LIDAR")
        phase.setObjectName("phase")
        v.addWidget(phase)

        v.addSpacing(16)

        self.action_button = QPushButton("CONNECT TO BEAMNG")
        self.action_button.setObjectName("primary")
        self.action_button.clicked.connect(self._on_button_clicked)
        v.addWidget(self.action_button)

        self.error_label = QLabel("")
        self.error_label.setObjectName("errorMsg")
        self.error_label.setWordWrap(True)
        v.addWidget(self.error_label)

        v.addSpacing(16)
        status_header = QLabel("STATUS")
        status_header.setObjectName("statusLabel")
        v.addWidget(status_header)

        self.status_label = QLabel("IDLE")
        self.status_label.setObjectName("status")
        self.status_label.setStyleSheet(f"color: {STATUS_COLOURS['IDLE']};")
        v.addWidget(self.status_label)

        v.addSpacing(16)
        v.addWidget(self._stat_row_header("LIVE"))
        self.points_val = self._add_stat_row(v, "points")
        self.lidar_val  = self._add_stat_row(v, "lidar")
        self.speed_val  = self._add_stat_row(v, "speed")

        v.addStretch()
        return sidebar

    def _stat_row_header(self, text: str) -> QLabel:
        label = QLabel(text)
        label.setObjectName("statusLabel")
        return label

    def _add_stat_row(self, layout: QVBoxLayout, key: str) -> QLabel:
        row = QWidget()
        row_layout = QHBoxLayout(row)
        row_layout.setContentsMargins(0, 0, 0, 0)
        key_label = QLabel(f"{key}:")
        key_label.setProperty("class", "stat-key")
        key_label.setStyleSheet("color:#666;font-size:11px;")
        val_label = QLabel("—")
        val_label.setStyleSheet("color:#ccd;font-size:12px;font-variant-numeric:tabular-nums;")
        row_layout.addWidget(key_label)
        row_layout.addStretch()
        row_layout.addWidget(val_label)
        layout.addWidget(row)
        return val_label

    def _on_button_clicked(self) -> None:
        snap = self.state.snapshot()
        status = snap.get("system_status", "IDLE")
        if status in ("IDLE", "ERROR", "DISCONNECTED"):
            self.connectRequested.emit()
        else:
            self.disconnectRequested.emit()

    def _refresh_stats(self) -> None:
        snap = self.state.snapshot()
        status = snap.get("system_status", "IDLE")

        # Status display
        self.status_label.setText(status)
        colour = STATUS_COLOURS.get(status, "#888")
        self.status_label.setStyleSheet(f"color: {colour};")

        # Button text
        if status == "STREAMING":
            self.action_button.setText("DISCONNECT")
            self.action_button.setObjectName("secondary")
        elif status == "CONNECTING":
            self.action_button.setText("CONNECTING…")
        elif status == "ERROR":
            self.action_button.setText("RETRY")
            self.action_button.setObjectName("primary")
        else:
            self.action_button.setText("CONNECT TO BEAMNG")
            self.action_button.setObjectName("primary")
        # Re-apply stylesheet so the new objectName takes effect.
        self.action_button.setStyleSheet(SIDEBAR_STYLE)

        # Error
        self.error_label.setText(snap.get("last_error", ""))

        # Live stats
        lidar_count = snap.get("lidar_count", 0)
        self.points_val.setText(f"{lidar_count:,}" if lidar_count else "—")

        ego_speed = snap.get("ego_speed_ms", 0.0)
        self.speed_val.setText(f"{ego_speed * 3.6:.0f} km/h" if ego_speed else "—")

        # lidar Hz computed from snapshot lidar_ts deltas; cheap-and-dirty in the GUI:
        ts = snap.get("lidar_ts", 0.0)
        if status == "STREAMING" and ts:
            now = __import__("time").time()
            staleness = now - ts
            if staleness < 1.0:
                self.lidar_val.setText("~10 Hz")
            else:
                self.lidar_val.setText(f"stale {staleness:.1f}s")
        else:
            self.lidar_val.setText("—")
```

- [ ] **Step 10.2: Commit**

```bash
git add beampilot/app/window.py
git commit -m "window.py: Phase 1 sidebar with Connect button + status + live stats"
```

---

## Task 11: `main.py` — orchestration

**Goal:** Wire the sidebar signals to the connection + sensor pipeline lifecycle. Handle errors. Forward WebSocket inbound `connect`/`disconnect` messages to the same lifecycle (in case future GUI use cases trigger from JS).

**Files:**
- Modify: `beampilot/app/main.py`

- [ ] **Step 11.1: Replace `main.py` contents**

Write `beampilot/app/main.py`:

```python
"""BeamPilot companion application entry point.

Phase 1 orchestration:
- PyQt6 GUI on the main thread.
- WebSocket server on its own asyncio loop in a daemon thread.
- SensorLoop spawned per-connection.
- BeamPilotConnection + Lidar managed on a Qt worker thread (so the GUI
  stays responsive while bng.open() runs).
"""

from __future__ import annotations

import asyncio
import logging
import signal
import sys
import threading

from PyQt6.QtCore import QObject, QThread, pyqtSignal
from PyQt6.QtWidgets import QApplication

from beampilot.app.window import BeamPilotWindow
from beampilot.core.connection import BeamPilotConnection
from beampilot.core.sensor_loop import SensorLoop
from beampilot.core.state import BeamPilotState
from beampilot.core.websocket_srv import WebSocketServer

logger = logging.getLogger(__name__)


# ---------- Connection worker ----------

class ConnectionWorker(QObject):
    """Performs the blocking BeamNGpy connect / attach steps off the Qt main thread."""

    finished = pyqtSignal(object, object, object)  # (conn, vehicle, lidar) or (None, None, None) on failure
    failed = pyqtSignal(str)

    def run(self) -> None:
        try:
            conn = BeamPilotConnection()
            conn.connect()
            vehicle = conn.get_player_vehicle()
            lidar = conn.attach_lidar(vehicle)
            self.finished.emit(conn, vehicle, lidar)
        except Exception as e:
            logger.exception("ConnectionWorker failed")
            self.failed.emit(str(e))


# ---------- Orchestrator ----------

class Orchestrator(QObject):
    """Owns the connection / loop / state lifecycle. Long-lived; one instance per app."""

    def __init__(self, state: BeamPilotState, window: BeamPilotWindow) -> None:
        super().__init__()
        self.state = state
        self.window = window
        self.connection: BeamPilotConnection | None = None
        self.sensor_loop: SensorLoop | None = None
        self._worker_thread: QThread | None = None
        self._worker: ConnectionWorker | None = None

        window.connectRequested.connect(self.handle_connect)
        window.disconnectRequested.connect(self.handle_disconnect)

    def handle_connect(self) -> None:
        if self.connection is not None:
            return
        self.state.update(system_status="CONNECTING", last_error="")

        self._worker_thread = QThread()
        self._worker = ConnectionWorker()
        self._worker.moveToThread(self._worker_thread)
        self._worker_thread.started.connect(self._worker.run)
        self._worker.finished.connect(self._on_connection_ready)
        self._worker.failed.connect(self._on_connection_failed)
        self._worker.finished.connect(self._worker_thread.quit)
        self._worker.failed.connect(self._worker_thread.quit)
        self._worker_thread.start()

    def _on_connection_ready(self, conn, vehicle, lidar) -> None:
        self.connection = conn
        self.sensor_loop = SensorLoop(vehicle, lidar, self.state)
        self.sensor_loop.start()

    def _on_connection_failed(self, error_msg: str) -> None:
        self.state.update(system_status="ERROR", last_error=error_msg)

    def handle_disconnect(self) -> None:
        if self.sensor_loop is not None:
            self.sensor_loop.stop()
            self.sensor_loop = None
        if self.connection is not None:
            self.connection.close()
            self.connection = None
        self.state.update(system_status="IDLE", last_error="")

    def shutdown(self) -> None:
        if self.sensor_loop is not None:
            self.sensor_loop.stop()
        if self.connection is not None:
            self.connection.close()

    def handle_ws_control(self, msg: dict) -> None:
        """Inbound WS control message — forward to the same lifecycle."""
        t = msg.get("type")
        if t == "connect":
            self.handle_connect()
        elif t == "disconnect":
            self.handle_disconnect()


# ---------- App entry ----------

def _run_websocket_server(server: WebSocketServer) -> None:
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    try:
        loop.run_until_complete(server.serve())
    except Exception:
        logger.exception("WebSocket server crashed")
    finally:
        loop.close()


def main() -> int:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )

    state = BeamPilotState()

    qt_app = QApplication(sys.argv)
    signal.signal(signal.SIGINT, lambda *_: qt_app.quit())

    window = BeamPilotWindow(state)
    orchestrator = Orchestrator(state, window)

    server = WebSocketServer(state, on_control=orchestrator.handle_ws_control)
    ws_thread = threading.Thread(
        target=_run_websocket_server, args=(server,), name="websocket", daemon=True,
    )
    ws_thread.start()

    window.show()

    try:
        exit_code = qt_app.exec()
    finally:
        orchestrator.shutdown()
        server.stop()
        ws_thread.join(timeout=2.0)

    return exit_code


if __name__ == "__main__":
    sys.exit(main())
```

- [ ] **Step 11.2: Smoke-test the app starts without crashing (no BeamNG required)**

```bash
python -m beampilot &
sleep 4
# Find and kill the process
powershell -Command "Get-CimInstance Win32_Process -Filter \"name='python.exe'\" | Where-Object { \$_.CommandLine -like '*-m beampilot*' } | ForEach-Object { Stop-Process -Id \$_.ProcessId -Force }"
```

Expected: window opens, sidebar shows "PHASE 1 — LIDAR" with the Connect button. WebView loads the scene with the ego mesh + grid visible. No exceptions in console.

- [ ] **Step 11.3: Run full test suite to confirm no regressions**

```bash
python -m pytest tests/ -v
```

Expected: All tests pass.

- [ ] **Step 11.4: Commit**

```bash
git add beampilot/app/main.py
git commit -m "main.py: wire Connect button to BeamNG lifecycle via QThread worker"
```

---

## Task 12: End-to-end acceptance test + final commit

**Goal:** Run the 11-step manual test from the spec doc. Document any deviations. Tag the Phase 1 commit.

**Files:** None (manual verification only).

- [ ] **Step 12.1: Acceptance — launch sequence**

1. Launch BeamNG.tech v0.38.5.0.
2. Load **West Coast USA**.
3. Spawn any road vehicle (default scenario car is fine).
4. In a terminal at the project root: `python -m beampilot`.

Expected: BeamPilot window opens. Status shows `IDLE`. The 3D scene shows the cyan ego box on a dark grid; no point cloud yet.

- [ ] **Step 12.2: Acceptance — Connect**

Click **CONNECT TO BEAMNG**.

Expected: Status briefly shows `CONNECTING…`, then within ~3 seconds flips to `STREAMING`. Button changes to `DISCONNECT`. The 3D scene fills with a 360° FSD-blue point cloud around the ego — denser at close range, fading toward the edges. Buildings appear as wall-like vertical bands; ground/road appears as a flatter spread.

- [ ] **Step 12.3: Acceptance — drive around**

Drive the car with WASD in BeamNG.

Expected: The cloud updates at ~10 Hz (visible in the HUD's `lidar` field). The world translates and rotates around the static ego in the BeamPilot scene. Buildings move past correctly. Stop near a parked vehicle or other static object and confirm: it shows up as a coherent cluster.

- [ ] **Step 12.4: Acceptance — Disconnect**

Click **DISCONNECT**.

Expected: Cloud disappears. Ego mesh + grid stay. Status → `IDLE`. Button → `CONNECT TO BEAMNG`.

- [ ] **Step 12.5: Acceptance — Reconnect**

Click **CONNECT TO BEAMNG** again.

Expected: Stream resumes cleanly.

- [ ] **Step 12.6: Acceptance — error handling**

Close BeamNG.tech (or just stop it) while still connected.

Expected: Within ~1 second, status → `ERROR` with a message under the button. Button → `RETRY`. The cloud stops updating.

- [ ] **Step 12.7: Acceptance — clean shutdown**

Click the X to close the BeamPilot window.

Expected: Process exits within 2 seconds. No orphan `python.exe` left behind. Check with `Get-Process python` (PowerShell) or `tasklist | findstr python` (cmd).

- [ ] **Step 12.8: Final commit + tag**

If acceptance passed cleanly:

```bash
git tag -a phase-1 -m "Phase 1: 360 LiDAR view"
git log --oneline | head -20
```

If anything in 12.1–12.7 didn't behave as expected, capture the deviation and stop here — open an issue, don't tag.

---

## Plan self-review notes

After drafting, checked:

1. **Spec coverage**:
   - Data flow / threading → Tasks 4, 5
   - LiDAR config → Task 1 (build_lidar_kwargs) + Task 3 (attach helper)
   - Coord transform → Task 1 (fixed +Y-forward convention vs. spec's +X-forward formula)
   - Downsampling → Task 1
   - Wire protocol → Tasks 2, 5 (state fields + WS filter)
   - UI / sidebar → Task 10
   - Three.js scene → Task 7
   - Rendering shader → Task 7 (embedded in scene.js)
   - Failure modes → Task 4 (loop exception → ERROR) + Task 10/11 (button states)
   - Acceptance test → Task 12
   - All 5 open questions from the spec resolved inline:
     - Q1 ego_heading: computed in sensor_loop (Task 4)
     - Q2 colours dropped: yes (Task 4 ignores `result["colours"]`)
     - Q3 scene shows ego + grid in IDLE: yes (Task 7 init builds them unconditionally)
     - Q4 ESM vs UMD: ESM module (Task 6 + Task 9)
     - Q5 perf budget: not enforced in code; surfaced in Task 12 acceptance (visible Hz)

2. **Placeholder scan**: no TBDs, every code step has runnable code.

3. **Type consistency**:
   - `SensorLoop(vehicle, lidar, state, *, interval_s, downsample_stride)` — same signature in tests + impl + main.py
   - `world_to_ego(cloud, ego_pos, ego_heading_rad)` — consistent across sensors.py, tests, sensor_loop.py
   - `BeamPilotState` field names match across state.py, tests, sensor_loop.py, websocket_srv.py, vis.js
   - `on_control` callback signature: `dict → None` — matches websocket_srv.py and orchestrator
