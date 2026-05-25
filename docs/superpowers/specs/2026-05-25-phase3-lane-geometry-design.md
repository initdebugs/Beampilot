# Phase 3: Road & Lane Geometry Design

**Version:** 1.0  
**Status:** Approved  
**Date:** 2026-05-25  

---

## 1. Overview
The goal of Phase 3 is to provide a high-fidelity 3D visualization of the road network and lane markings in the BeamPilot companion app. This design uses the "Mathematical Ground Truth" approach, subdividing raw road geometry from BeamNG.tech into accurate lane-level polylines.

## 2. Backend Architecture (`beampilot.core.road_network`)

### 2.1 Data Sourcing
- **Method:** `bng.scenario.get_road_network(include_edges=True)`
- **Metadata:** Accesses `lanes_left` and `lanes_right` properties from the `DecalRoad` objects.
- **Frequency:** Static scan at startup; dynamic spatial query at 2 Hz.

### 2.2 `LaneGraph` Generation
For each road segment in the network:
1. Retrieve the node sequence, where each node has `left`, `middle`, and `right` world coordinates.
2. Determine `total_lanes = lanes_left + lanes_right`.
3. Interpolate the lateral position of each lane boundary:
   - For a road width $W$, a boundary index $i$ (from 0 to $total\_lanes$) sits at $offset = (i / total\_lanes) * W$ relative to the left edge.
4. Generate polylines for:
   - Outer edges (solid white).
   - Lane dividers (dashed/faint white).
   - Center dividers (yellow if `lanes_left > 0` and `lanes_right > 0`).

### 2.3 Spatial Filtering
- To optimize WebSocket bandwidth, the backend will only transmit road segments within a **200m radius** of the vehicle's current position (`ego_pos`).
- State Field: `route_lane_polylines: List[Dict]`
  - Each dict contains `points` (List of [x,y,z]), `color` (hex), and `type` (edge|divider).

## 3. Communication

### 3.1 WebSocket Payload
```json
{
  "type": "state",
  "route_lane_polylines": [
    {
      "points": [[x1,y1,z1], [x2,y2,z2], ...],
      "color": "#ffffff",
      "width": 0.15
    }
  ]
}
```

## 4. Frontend Visualization (`vis.js` & `scene.js`)

### 4.1 Ribbon Geometry
- **Type:** `THREE.Mesh` using a custom ribbon generator or `THREE.TubeGeometry`.
- **Dimensions:** Width = 0.15m, Depth = 0.01m (flat ribbon).
- **Positioning:** Vertical offset of **+0.05m** above the road surface to prevent z-fighting with the ground or LiDAR dots.

### 4.2 Local Transformation
- The frontend receives **World Coordinates**.
- Every frame in the render loop, the `scene.js` applies the `worldToEgo` transform to the lane groups using the latest `ego_pos` and `ego_heading`.
- This ensures zero-latency alignment with the LiDAR point cloud.

### 4.3 Visual Polish
- **Opacity:** 0.6 for standard markings.
- **Distance Fade:** Lanes will use a custom shader (similar to LiDAR) to fade into the background at the 150m range limit.

## 5. Error Handling & Edge Cases
- **Missing Lane Data:** If a road object lacks lane counts, default to `lanes_left=1, lanes_right=1`.
- **Mod Maps:** If `include_edges=True` fails or returns empty data for a specific road, skip that segment gracefully.
- **Performance:** If the number of lane segments exceeds 500, the filtering radius will be dynamically reduced to 100m.

## 6. Testing Strategy
1. **Unit Tests:** Verify the interpolation math in `road_network.py` (ensure offsets correctly partition road width).
2. **Integration Test:** Verify that `state.route_lane_polylines` updates correctly as the vehicle moves in West Coast USA.
3. **Visual Verification:** Manually confirm that lane lines in the 3D scene align with the real road markings in the simulator.
