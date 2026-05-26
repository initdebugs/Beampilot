# Fix Phase 3 Spec Gaps in Filtering and Geometry Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Address spec gaps by adding lane width metadata, implementing dynamic radius throttling for performance, and refining 3D ribbon geometry.

**Architecture:** 
- Metadata: Add `width` field to road subdivision output.
- Performance: Implement two-pass radius throttling in `LaneGraph`.
- Visuals: Update Three.js rendering to use payload width and precise scaling for 0.15m x 0.01m ribbons.

**Tech Stack:** Python (NumPy), JavaScript (Three.js)

---

### Task 1: Update Road Subdivision Metadata

**Files:**
- Modify: `beampilot/core/road_network.py`

- [ ] **Step 1: Add width to subdivided road lines**

Modify `subdivide_road` to include `"width": 0.15` in the result dictionaries.

```python
<<<<
        result.append({
            "points": points.tolist(),
            "color": color,
            "type": line_type
        })
====
        result.append({
            "points": points.tolist(),
            "color": color,
            "type": line_type,
            "width": 0.15
        })
>>>>
```

- [ ] **Step 2: Commit**

```bash
git add beampilot/core/road_network.py
git commit -m "feat: add width metadata to subdivided road lines"
```

### Task 2: Implement Dynamic Radius Throttling

**Files:**
- Modify: `beampilot/core/road_network.py`

- [ ] **Step 1: Refactor get_nearby_polylines with throttling logic**

Update `get_nearby_polylines` to check the count at 200m and throttle to 100m if exceeds 500.

```python
<<<<
    def get_nearby_polylines(self, ego_pos: np.ndarray, radius: float = 200.0) -> List[Dict[str, Any]]:
        """Return lines belonging to roads whose first node is within radius of ego_pos.
        
        This is a fast approximation for road filtering.
        """
        nearby = []
        ego_pos_2d = np.array(ego_pos[:2], dtype=np.float32)
        
        for road_id, data in self.roads.items():
            lines = data["lines"]
            if not lines or len(lines) == 0:
                continue
            
            # Use the first point of the first line as a representative for the road's location
            first_line_points = np.array(lines[0]["points"], dtype=np.float32)
            if first_line_points.size == 0:
                continue
                
            road_start_2d = first_line_points[0][:2]
            dist = np.linalg.norm(road_start_2d - ego_pos_2d)
            
            if dist < radius:
                nearby.extend(lines)
                
        return nearby
====
    def _fetch_lines_in_radius(self, ego_pos_2d: np.ndarray, radius: float) -> List[Dict[str, Any]]:
        nearby = []
        for road_id, data in self.roads.items():
            lines = data["lines"]
            if not lines or len(lines) == 0:
                continue
            
            first_line_points = np.array(lines[0]["points"], dtype=np.float32)
            if first_line_points.size == 0:
                continue
                
            road_start_2d = first_line_points[0][:2]
            dist = np.linalg.norm(road_start_2d - ego_pos_2d)
            
            if dist < radius:
                nearby.extend(lines)
        return nearby

    def get_nearby_polylines(self, ego_pos: np.ndarray, radius: float = 200.0) -> List[Dict[str, Any]]:
        """Return lines belonging to roads whose first node is within radius of ego_pos.
        
        Implements dynamic radius throttling: if count at 200m > 500, reduces radius to 100m.
        """
        ego_pos_2d = np.array(ego_pos[:2], dtype=np.float32)
        
        # Initial search at 200m (or provided radius)
        search_radius = radius
        nearby = self._fetch_lines_in_radius(ego_pos_2d, search_radius)
        
        # Throttling logic
        if search_radius >= 200.0 and len(nearby) > 500:
            nearby = self._fetch_lines_in_radius(ego_pos_2d, 100.0)
                
        return nearby
>>>>
```

- [ ] **Step 2: Commit**

```bash
git add beampilot/core/road_network.py
git commit -m "perf: implement dynamic radius throttling in LaneGraph"
```

### Task 3: Refine Three.js Ribbon Geometry

**Files:**
- Modify: `beampilot/app/assets/scene.js`

- [ ] **Step 1: Update updateLanes to use width and precise scaling**

Adjust `TubeGeometry` and scaling to achieve 0.15m width and 0.01m depth.

```javascript
<<<<
    // 3. Create ribbon geometry (flattened tube)
    const geo = new THREE.TubeGeometry(curve, Math.max(2, pts.length * 2), 0.1, 4, false);
    geo.scale(1, 1, 0.1); // Flatten Z (up) to 1cm thickness

    // 4. Material with distance fade
    const mat = new THREE.ShaderMaterial({
      uniforms: {
        uColor: { value: new THREE.Color(lane.color || "#ffffff") },
        uOpacity: { value: 0.6 }
      },
      vertexShader: LANE_VERT,
      fragmentShader: LANE_FRAG,
      transparent: true,
      depthWrite: false
    });

    const mesh = new THREE.Mesh(geo, mat);
    mesh.position.z = 0.05; // Lift above road to prevent z-fighting
====
    // 3. Create ribbon geometry (flattened tube)
    const width = lane.width || 0.15;
    const radius = width / 2;
    const geo = new THREE.TubeGeometry(curve, Math.max(2, pts.length * 2), radius, 4, false);
    
    // Flatten Z (up) to 0.01m thickness. Tube diameter is 'width', so scale is 0.01 / width.
    geo.scale(1, 1, 0.01 / width);

    // 4. Material with distance fade
    const mat = new THREE.ShaderMaterial({
      uniforms: {
        uColor: { value: new THREE.Color(lane.color || "#ffffff") },
        uOpacity: { value: 0.6 }
      },
      vertexShader: LANE_VERT,
      fragmentShader: LANE_FRAG,
      transparent: true,
      depthWrite: false
    });

    const mesh = new THREE.Mesh(geo, mat);
    mesh.position.z = 0.01; // Lift above road to prevent z-fighting
>>>>
```

- [ ] **Step 2: Commit**

```bash
git add beampilot/app/assets/scene.js
git commit -m "fix: update lane geometry to match spec dimensions"
```

### Task 4: Final Verification

- [ ] **Step 1: Verify the changes by reviewing the code**

Ensure `width` is 0.15 in Python and used in JS. Check the throttling logic threshold.

- [ ] **Step 2: Final commit if needed**

```bash
git commit -m "fix: address Phase 3 spec gaps in filtering and geometry" --allow-empty
```
