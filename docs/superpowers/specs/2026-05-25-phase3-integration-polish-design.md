# Phase 3 Integration & Polish Design

This document covers the end-to-end integration of Phase 3 (Road & Lane Geometry) and final visual polish.

## 1. Goal
Ensure the road network data flows correctly from the Python backend to the Three.js frontend, is rendered with proper coordinate transformations (ego-relative), and follows the visual style established in Phase 1 (distance fading, FSD-like aesthetics).

## 2. Approach
- **Backend:** Verify `sensor_loop.py` correctly populates `route_lane_polylines` in the `BeamPilotState`.
- **Frontend Integration:** Ensure `vis.js` acts as the bridge, passing lane data to `scene.js` and ego pose updates to the rendering loop.
- **Rendering:** `scene.js` must transform world-coordinate lane polylines into the ego-relative frame for rendering, ensuring they align with the point cloud and move realistically as the vehicle drives.
- **Visuals:** The `LANE_FRAG` shader will implement distance-based opacity fading (fading out at 150m) to maintain scene performance and aesthetic consistency.

## 3. Implementation Details

### 3.1 Python Backend
- `road_network.py`: Minor improvement to `get_nearby_polylines` to check distance to any node of a road if necessary, or just stick to first-node if road segments are short. *Decision: segments in BeamNG road network are typically short enough that first-node check is a good approximation, but we'll ensure it handles empty nodes gracefully.*
- `sensor_loop.py`: No changes needed; it already throttles road updates to 2 Hz.

### 3.2 JavaScript Frontend
- `vis.js`: Update header to Phase 3. Ensure `updateLanes` and `updateEgoState` are called on every state message.
- `scene.js`:
    - Update header to Phase 3.
    - Ensure `LANE_VERT` and `LANE_FRAG` are correctly used.
    - Verify `render()` loop math for `laneGroup` transform (World -> Ego).
    - Resource management: Ensure `updateLanes` properly disposes of old geometries and materials.

## 4. Testing & Verification
- **Visual Verification:** Manually verify that lanes appear in the visualiser when near roads.
- **Coordinate Check:** Verify lanes move backwards when vehicle moves forward.
- **Shader Check:** Verify lanes fade out in the distance.
- **Performance Check:** Ensure no memory leak in `updateLanes` (disposal check).
