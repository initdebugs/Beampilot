# Design: Throttle Spatial Filtering to 2 Hz

## Context
The `SensorLoop` runs at 20 Hz (every 50ms) to provide high-frequency LiDAR and ego pose updates to the GUI and other consumers. However, updating the nearby road network (`_update_nearby_roads`) is a relatively expensive operation that doesn't need to happen every frame. The specification requires this to run at 2 Hz (every 500ms).

## Proposed Changes

### 1. `beampilot.core.sensor_loop.SensorLoop`
- Add `self._tick_count: int = 0` to `__init__`.
- Modify `_tick()` to increment `self._tick_count`.
- Wrap the call to `self._update_nearby_roads(ego_pos)` in a conditional check:
  ```python
  if self._tick_count % 10 == 0:
      self._update_nearby_roads(ego_pos)
  ```

### 2. Testing Strategy
- Add a test case to `tests/core/test_sensor_loop.py` that mocks `_update_nearby_roads` and verifies it is called exactly 1 time for every 10 ticks of `_tick()`.
- Ensure existing tests still pass.

## Success Criteria
- LiDAR and ego pose continue to update at 20 Hz.
- `_update_nearby_roads` (and thus `route_lane_polylines` in state) updates at 2 Hz.
