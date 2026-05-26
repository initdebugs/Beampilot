# Ego GLTF model

Drop a `.glb` file here named **`ego.glb`** and it will load automatically as the ego car mesh in the BeamPilot scene. If the file is missing or fails to load, the scene falls back to a procedural ego (body + cabin + 4 wheels + lights) — no setup required for the default look.

## Recommended sources (CC0, no attribution required)

These are project-friendly because BeamPilot is open source. CC0 means you can use, modify, and redistribute the model with no licence restrictions.

- **Quaternius — Modular Vehicles Pack** — <https://quaternius.com/packs/modularvehicles.html>
  - Many low-poly car variants. Open the `.glb` in [Blender](https://www.blender.org/) → select one car → File → Export → glTF Binary (`.glb`) → save as `ego.glb` here.

- **Kenney — Car Kit / City Kit** — <https://kenney.nl/assets/category:Vehicles>
  - Stylised low-poly cars in `.glb` / `.gltf` format. Drop straight in.

- **Sketchfab** (CC0 filter only) — <https://sketchfab.com/3d-models?features=downloadable&licenses=72360ff1e7444495bb5d228f3f3d6b3a>
  - Only the CC0-licensed downloads — others (CC-BY, etc.) require attribution that you would need to track yourself.

## Coordinate convention

BeamPilot's scene uses **+Y forward, +X right, +Z up**. Most GLTF exporters write **+Y up** by default. The scene module compensates with a 90° rotation around X (`model.rotation.x = Math.PI / 2`). If your car appears lying on its side or facing the wrong way, edit `scene.js → loadEgo()` or fix the orientation in your source asset before exporting.

Scale: 1 GLTF unit = 1 m is the convention BeamPilot expects. Most realistic-scale car models already match. If yours looks tiny or huge, scale it in Blender before exporting.

## Sanity check

After dropping the `.glb` in, restart `python -m beampilot` and connect. The browser DevTools console (right-click in the scene → Inspect) will print one of:

- `[scene] Loaded GLTF ego from models/ego.glb` — success
- `[scene] No GLTF at models/ego.glb, using procedural ego.` — file missing or invalid
