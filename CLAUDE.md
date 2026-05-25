# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Status

This repository currently contains **only design documents** — no source code yet:

- `beampilot_project.md` — product vision (driving behaviour, visualisation, player workflow, deliverables)
- `beampilot_technical_spec.md` — full technical specification (the source of truth for implementation)

Before writing or proposing code, read the relevant section of `beampilot_technical_spec.md`. It dictates module names, file paths, sensor parameters, communication rates, and Lua interface signatures that downstream code must match.

## What BeamPilot Is

A self-driving system + 3D perception visualiser for **BeamNG.tech** (the research/academic version of BeamNG, not the consumer game). The project has **two equally-weighted halves**: autonomous driving AND a Tesla-FSD-style live visualisation. Treat changes to either side as feature work, not polish.

The companion app is a **standalone external process**, not an in-game mod. The only in-game component is a tiny Lua bridge whose sole job is exposing the player's destination pin and traffic signal states to Python via BeamNGpy.

## Architecture (three layers)

```
BeamNG.tech (game)  ──BeamNGpy TCP:64256──▶  Python backend  ──WebSocket:8765──▶  PyQt6 + Three.js GUI
       │                                          │                                       │
   Lua bridge                                core/ modules                            app/ + assets/
   (destination,                       (sensors, road graph,                      (controls panel +
    traffic signals)                    routing, perception)                       3D visualiser)
```

Planned layout (per spec §15):

```
beampilot/
├── lua/ge/extensions/beampilot/destination_bridge.lua   # the only in-game code
├── beampilot/
│   ├── __main__.py
│   ├── core/        # connection, sensors, road_network, router, traffic,
│   │                # controller, perception, lidar_proc, state, websocket_srv
│   ├── app/         # main, window, controls, assets/{index.html, vis.js}
│   └── models/      # detector (YOLOv8), lane_detector (CLRNet/UFLDv2)
├── tools/           # one-off utilities (e.g. map_scan.py)
└── examples/        # minimal demo scripts
```

## Critical Architectural Rules

These come from the spec and are non-obvious — violating them breaks the system:

- **BeamPilot does NOT launch BeamNG.tech.** Always connect with `BeamNGpy(...).open(launch=False)`. The player starts the game, loads a level, spawns a vehicle, and selects a destination *before* launching BeamPilot.
- **Sensor shared memory requires same-machine, same-OS.** Camera and LiDAR use `is_using_shared_memory=True` + `is_streaming=True`. This means **Windows-native only — no WSL**. Do not propose Linux/WSL workflows for sensor code.
- **BeamNGpy version must exactly match the installed BeamNG.tech version.** Pin in `pyproject.toml` (`beamngpy==1.28` at spec time). When upgrading one, upgrade the other.
- **Built-in AI handles routing/lane-following; BeamPilot adds a compliance layer on top.** Use `vehicle.ai.*` for navigation, and `vehicle.control(throttle=…, brake=…)` only to *override* the AI for traffic-rule enforcement (red lights, stop signs, emergency stops). Releasing the override hands control back to the AI.
- **Perception is for visualisation, not control.** CV inference (YOLOv8, lane detection) feeds the GUI scene — it does not drive the vehicle in v0.1. The control path is: BeamNG AI + map-derived geometry + Lua signal states + LiDAR proximity.
- **All cross-thread state goes through `state.BeamPilotState`** (mutex-protected dataclass). The WebSocket task snapshots it at 20 Hz; do not have other modules send to the GUI directly.
- **Lane count is NOT in `get_road_network()`.** It must be fetched separately via a Lua query against `DecalRoad` objects' `lanesLeft`/`lanesRight` fields. Default to 1+1 when missing (mod maps often omit it).

## Threading Model (spec §14)

| Thread / task           | Rate   | Responsibility                                       |
|-------------------------|--------|------------------------------------------------------|
| PyQt6 main loop         | —      | GUI                                                  |
| `asyncio` loop (thread) | —      | WebSocket server                                     |
| `sensor_loop`           | 20 Hz  | Poll cameras (shared mem) → state                    |
| `lidar_loop`            | 10 Hz  | Poll LiDAR → process cloud → state                   |
| `control_loop`          | 10 Hz  | Compliance overrides, AI target updates              |
| `lua_bridge_loop`       | 5 Hz   | Query destination + signals via `queue_lua_command`  |
| `perception_loop`       | 10 Hz  | CV inference on latest front_wide frame              |
| `state_broadcast`       | 20 Hz  | Serialize state, push over WebSocket                 |

## Local Environment

- **BeamNG.tech install:** `C:\Users\initd\Documents\BeamNG.tech.v0.38.5.0` — pass this path as the `home=` argument to `BeamNGpy(...)`. The installed version (**v0.38.5.0**) is what `beamngpy` in `pyproject.toml` must be pinned to match.

## Setup and Run (per spec §16)

```bash
pip install -e ".[dev]"      # install beampilot + dev deps
# Zip lua/ contents and place into the BeamNG.tech user mods folder
```

**Critical launch detail — BeamNG.tech does NOT open the BeamNGpy port by default.** Launching the .exe normally (Steam, Start menu, double-click) leaves port 64256 closed, and BeamPilot's Connect button fails with `BNGDisconnectedError`. Always launch BeamNG.tech with these args:

```
BeamNG.tech.x64.exe -nosteam -tcom -tport 64256
```

The repo has a one-click launcher at `tools/launch_beamng.bat` that does this. Run it instead of double-clicking the .exe.

Every session:

1. Run `tools\launch_beamng.bat` (or launch BeamNG.tech manually with `-nosteam -tcom -tport 64256`). Load a level (West Coast USA recommended). Spawn a vehicle.
2. In-game: open map → click destination.
3. `python -m beampilot` → companion app opens and connects automatically.
4. Press **Engage** in the app.

## Key Dependencies

Python 3.11+. Pinned in `pyproject.toml` when it exists:

- `beamngpy` (version-locked to BeamNG.tech install)
- `PyQt6`, `PyQt6-WebEngine`
- `websockets`, `numpy`, `opencv-python`
- `ultralytics` (YOLOv8), `onnxruntime-gpu`
- `open3d` (optional — numpy-only LiDAR fallback is acceptable)
- Three.js r165+ (loaded in `assets/index.html`)

## Target Maps and Hardware

- Reference maps: **West Coast USA** (primary) and **Italy**.
- Perception perf target: < 5 ms / frame at 640×384 with TensorRT FP16 on RTX 5070 Ti.
- License context: BeamNG.tech license granted May 2026 — **non-commercial personal research project**.
