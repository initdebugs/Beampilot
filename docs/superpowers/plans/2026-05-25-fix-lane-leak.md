# Fix Lane Resource Leak and Optimize Rendering Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Fix memory leak in `updateLanes` by properly disposing of Three.js geometries and materials, and optimize rendering by adding a change check.

**Architecture:** 
1. Modify `updateLanes` to iterate through existing children of `laneGroup`, calling `.dispose()` on their geometry and materials before removing them.
2. Add a `lastLanesJson` variable to track the last rendered state and avoid redundant updates.
3. Add validation for lane point lists.

**Tech Stack:** Three.js, JavaScript (ES6 Modules)

---

### Task 1: Implement Resource Disposal and Optimization

**Files:**
- Modify: `beampilot/app/assets/scene.js`

- [ ] **Step 1: Add state for change tracking**

Add `let lastLanesJson = null;` at the top of the file with other declarations.

```javascript
let currentEgoHeading = 0;
let lastLanesJson = null; // Add this
```

- [ ] **Step 2: Update `updateLanes` with disposal and optimization**

```javascript
export function updateLanes(lanes) {
  if (!laneGroup) return;
  
  // Optimization: Check if data actually changed
  const lanesJson = JSON.stringify(lanes);
  if (lanesJson === lastLanesJson) return;
  lastLanesJson = lanesJson;

  // 1. Dispose of existing resources
  while (laneGroup.children.length > 0) {
    const mesh = laneGroup.children[0];
    if (mesh.geometry) mesh.geometry.dispose();
    if (mesh.material) {
      if (Array.isArray(mesh.material)) {
        mesh.material.forEach(m => m.dispose());
      } else {
        mesh.material.dispose();
      }
    }
    laneGroup.remove(mesh);
  }

  lanes.forEach(lane => {
    if (!lane.points || lane.points.length < 2) return; // Validation
    const pts = lane.points.map(p => new THREE.Vector3(...p));

    // 1. Smooth the polyline
    const curve = new THREE.CatmullRomCurve3(pts);
    
    // 2. Create ribbon geometry (flattened tube)
    const geo = new THREE.TubeGeometry(curve, Math.max(2, pts.length * 2), 0.1, 4, false);
    geo.scale(1, 1, 0.1); 

    // 3. Material with distance fade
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
    mesh.position.z = 0.05; 
    laneGroup.add(mesh);
  });
}
```

- [ ] **Step 3: Commit changes**

```bash
git add beampilot/app/assets/scene.js
git commit -m "fix: add resource disposal and optimize lane rendering"
```
