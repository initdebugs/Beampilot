# Phase 3 Integration & Polish Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Complete the end-to-end integration and visual polish for Phase 3.

**Architecture:** Update the frontend bridge (`vis.js`) and scene manager (`scene.js`) to handle lane data and ego-relative transformations. Perform code cleanup.

**Tech Stack:** Three.js, JavaScript, Python.

---

### Task 1: Update Frontend Bridge (vis.js)

**Files:**
- Modify: `beampilot/app/assets/vis.js`

- [ ] **Step 1: Update header and ensure lane data flow**

Update the header comment to Phase 3 and verify that `updateLanes` and `updateEgoState` are called correctly.

```javascript
// BeamPilot WebSocket client + HUD — Phase 3.
// ...
  if (msg.route_lane_polylines) {
    updateLanes(msg.route_lane_polylines);
  } else {
    updateLanes([]);
  }

  updateEgoState(msg);
```

### Task 2: Refine Scene Rendering (scene.js)

**Files:**
- Modify: `beampilot/app/assets/scene.js`

- [ ] **Step 1: Update header and verify shaders**

Update the header to Phase 3 and ensure `LANE_VERT` and `LANE_FRAG` are fully functional.

- [ ] **Step 2: Verify World-to-Ego transformation in render loop**

Double-check the math for `laneGroup` positioning and rotation.

```javascript
function render() {
  const theta = Math.PI / 2.0 - currentEgoHeading;
  laneGroup.rotation.z = theta;

  _tempPos.set(-currentEgoPos[0], -currentEgoPos[1], -currentEgoPos[2]);
  _tempPos.applyAxisAngle(_up, theta);
  laneGroup.position.copy(_tempPos);

  renderer.render(scene, camera);
}
```

### Task 3: Backend Cleanup & Polish

**Files:**
- Modify: `beampilot/core/road_network.py`
- Modify: `beampilot/core/websocket_srv.py`

- [ ] **Step 1: Polish road_network.py**

Ensure `get_nearby_polylines` handles edge cases gracefully.

- [ ] **Step 2: Update websocket_srv.py docstrings**

Update to reflect Phase 3 and 20 Hz cadence.

### Task 4: Final Validation and Commit

- [ ] **Step 1: Verify all changes**
- [ ] **Step 2: Commit changes**

```bash
git add beampilot/app/assets/vis.js beampilot/app/assets/scene.js beampilot/core/road_network.py beampilot/core/websocket_srv.py
git commit -m "feat: complete Phase 3 integration and visual polish"
```
