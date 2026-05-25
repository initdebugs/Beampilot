import numpy as np
from beampilot.core.road_network import subdivide_road

def test_subdivide_road_single_lane():
    # 2-lane road (1 left, 1 right)
    # Left edge: (0,0), Center: (2,0), Right: (4,0)
    nodes = [
        {"left": (0, 0, 0), "middle": (2, 0, 0), "right": (4, 0, 0)}
    ]
    lanes_left = 1
    lanes_right = 1
    
    # Expected: 3 lines (Left Edge, Center Divider, Right Edge)
    result = subdivide_road(nodes, lanes_left, lanes_right)
    assert len(result) == 3
    # Left edge should be at x=0
    assert result[0][0][0] == 0.0
    # Center divider should be at x=2
    assert result[1][0][0] == 2.0
    # Right edge should be at x=4
    assert result[2][0][0] == 4.0
