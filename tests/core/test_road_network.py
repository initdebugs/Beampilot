import numpy as np
import pytest
from beampilot.core.road_network import subdivide_road

def test_subdivide_road_return_structure():
    nodes = [{"left": (0, 0, 0), "right": (4, 0, 0)}]
    result = subdivide_road(nodes, 1, 1)
    
    assert isinstance(result, list)
    assert len(result) == 3
    assert isinstance(result[0], dict)
    assert "points" in result[0]
    assert "color" in result[0]
    assert "type" in result[0]

def test_subdivide_road_one_way():
    # One-way road: 0 left, 2 right
    nodes = [{"left": (0, 0, 0), "right": (4, 0, 0)}]
    result = subdivide_road(nodes, 0, 2)
    
    # 0+2 lanes = 3 lines
    assert len(result) == 3
    # All dividers should be white (no center divider in one-way)
    for line in result:
        assert line["color"] == "#ffffff"
    
    # Check types
    assert result[0]["type"] == "edge"
    assert result[1]["type"] == "divider"
    assert result[2]["type"] == "edge"

def test_subdivide_road_string_counts():
    """Verify that subdivide_road handles string-based lane counts from BeamNG metadata."""
    nodes = [{"left": (0,0,0), "middle": (2,0,0), "right": (4,0,0)}]
    # Simulate strings from JSON
    result = subdivide_road(nodes, "1", "1")
    assert len(result) == 3
    assert result[1]["color"] == "#ffff00"  # Yellow divider correctly identified
    # Two-way road: 1 left, 1 right
    nodes = [{"left": (0, 0, 0), "right": (4, 0, 0)}]
    result = subdivide_road(nodes, 1, 1)
    
    # Center divider at index 1 should be yellow
    assert result[1]["color"] == "#ffff00"
    assert result[1]["type"] == "divider"
    
    # Edges should be white
    assert result[0]["color"] == "#ffffff"
    assert result[0]["type"] == "edge"
    assert result[2]["color"] == "#ffffff"
    assert result[2]["type"] == "edge"

def test_subdivide_road_defaults():
    nodes = [{"left": (0, 0, 0), "right": (4, 0, 0)}]
    # Both None -> 1+1
    result = subdivide_road(nodes, None, None)
    assert len(result) == 3
    assert result[1]["color"] == "#ffff00"

def test_subdivide_road_single_lane_legacy():
    # Keep original test but adapt to new return structure
    nodes = [
        {"left": (0, 0, 0), "middle": (2, 0, 0), "right": (4, 0, 0)}
    ]
    lanes_left = 1
    lanes_right = 1
    
    result = subdivide_road(nodes, lanes_left, lanes_right)
    assert len(result) == 3
    assert result[0]["points"][0][0] == 0.0
    assert result[1]["points"][0][0] == 2.0
    assert result[2]["points"][0][0] == 4.0

def test_lane_graph_filtering_long_road():
    from beampilot.core.road_network import LaneGraph
    lg = LaneGraph()
    # A long road from (300, 0) to (-300, 0) passing through (0, 0)
    # Ego at (0, 0). Start is 300m away.
    road_network = {
        "long_road": {
            "edges": [
                {"left": [300, -5, 0], "right": [300, 5, 0]},
                {"left": [0, -5, 0], "right": [0, 5, 0]},
                {"left": [-300, -5, 0], "right": [-300, 5, 0]}
            ],
            "lanesLeft": 1,
            "lanesRight": 1
        }
    }
    lg.build(road_network)
    
    # Ego at (0, 0), radius 200m
    nearby = lg.get_nearby_polylines(np.array([0, 0, 0]), radius=200.0)
    # Should be included because (0,0) is within 200m
    assert len(nearby) == 3
