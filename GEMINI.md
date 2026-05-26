# BeamPilot — Project Instructions

**Self-driving system and real-time perception visualisation for BeamNG.tech**

---

## Project Overview

BeamPilot is a mod and companion application for BeamNG.tech that provides autonomous driving capabilities and a Tesla-FSD-style 3D perception visualization. It runs as a standalone Python application that connects to BeamNG.tech via the BeamNGpy API.

### Core Architecture

The system is split into three layers:

1.  **BeamNG.tech (Game):** The simulation environment. A small Lua bridge (`lua/`) exposes destination and traffic signal states.
2.  **Python Backend (`beampilot/core/`):** Manages connection, sensors (Cameras, LiDAR, IMU), road network graph, routing, and centralized state.
3.  **Companion App (`beampilot/app/`):** A PyQt6 window with a controls sidebar and a Three.js-based 3D visualization (running in a QWebEngineView).

### Tech Stack

- **Language:** Python 3.11+
- **Simulation API:** BeamNGpy 1.35.1 (pinned to match BeamNG.tech 0.38.5.0)
- **GUI:** PyQt6, PyQt6-WebEngine
- **3D Visualization:** Three.js r165+
- **Async Communication:** websockets (JSON bridge to GUI)
- **Perception:** YOLOv8 (Ultralytics), ONNX/TensorRT (planned/WIP)

---

## Building and Running

### Prerequisites

- **OS:** Windows 10/11 (Native). **WSL is not supported** due to sensor shared-memory requirements.
- **Python:** 3.11 or newer.
- **BeamNG.tech:** Version 0.38.5.0 installed at `C:\Users\initd\Documents\BeamNG.tech.v0.38.5.0`.

### Installation

```bash
# Install the project and dependencies in editable mode
pip install -e ".[dev,perception]"
```

### Launching

1.  **Launch BeamNG.tech:** Use the provided batch file to ensure correct port binding.
    ```powershell
    .\tools\launch_beamng.bat
    ```
2.  **In-Game Setup:** Load a map (e.g., West Coast USA), spawn a vehicle, and select a destination on the map.
3.  **Launch BeamPilot:**
    ```bash
    python -m beampilot
    ```

### Testing

```bash
# Run all tests
pytest

# Run tests with verbose output
pytest -v
```

---

## Development Conventions

### General Rules

- **Shared Memory:** Always use `is_using_shared_memory=True` and `is_streaming=True` for Camera and LiDAR sensors to ensure low-latency data delivery.
- **Coordinate Frames:**
    - **World:** +X East, +Y North, +Z Up.
    - **Ego (Vehicle):** +Y Forward, +X Right, +Z Up.
    - **Heading:** 0 is facing World +X (East).
- **Threading:**
    - GUI runs on the main thread.
    - WebSocket server runs on its own `asyncio` loop in a daemon thread.
    - Sensors and Control loops run in dedicated threads.
    - All cross-thread state must go through the mutex-protected `beampilot.core.state.BeamPilotState`.

### Driving & Control

- **AI Navigation:** Use `vehicle.ai` for high-level routing and lane following.
- **Compliance Layer:** Use `vehicle.control(throttle=..., brake=...)` ONLY to override the AI for traffic-rule enforcement (red lights, stop signs).
- **Override Pattern:** Always `vehicle.ai.set_mode("disabled")` before using `vehicle.control()`. Release control to hand back to AI.

### Visualisation

- **Status Broadcast:** WebSocket state snapshots should be broadcast at 10-20 Hz.
- **Bandwidth Optimization:** Omit `lidar_*` and heavy sensor fields from the WebSocket payload when the system is not in `STREAMING` mode.

---

## Key Files and Modules

- `beampilot/core/connection.py`: Manages the BeamNGpy lifecycle.
- `beampilot/core/sensors.py`: Sensor configurations and transform helpers.
- `beampilot/core/sensor_loop.py`: The 10 Hz polling loop for ego pose and LiDAR.
- `beampilot/core/state.py`: Central thread-safe state dataclass.
- `beampilot/core/websocket_srv.py`: JSON bridge to the GUI.
- `beampilot/app/window.py`: Main PyQt6 window layout.
- `beampilot/app/assets/scene.js`: Three.js scene management.
- `lua/ge/extensions/beampilot/destination_bridge.lua`: Game-side Lua bridge.

---

## Phase 1 Status: 360° LiDAR View

The project is currently in **Phase 1**. The goal is a live 360° ego-relative LiDAR point cloud visualization.
- **Current Milestone:** Connecting to BeamNG.tech, attaching a LiDAR, and seeing the point cloud render in the Three.js view while driving manually.
- **Reference Plan:** `docs/superpowers/plans/2026-05-25-phase1-lidar.md`.
