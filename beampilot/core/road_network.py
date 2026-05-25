import numpy as np
from typing import List, Dict, Any

def subdivide_road(nodes: List[Dict[str, Any]], lanes_left: int, lanes_right: int) -> List[Dict[str, Any]]:
    # Default None to 1, but allow 0 to stay 0
    l_count = lanes_left if lanes_left is not None else 1
    r_count = lanes_right if lanes_right is not None else 1
    
    total_lanes = l_count + r_count
    
    if total_lanes == 0:
        return []

    lines_points = [[] for _ in range(total_lanes + 1)]
    
    for node in nodes:
        l = np.array(node["left"])
        r = np.array(node["right"])
        
        for i in range(total_lanes + 1):
            alpha = i / total_lanes
            point = l * (1.0 - alpha) + r * alpha
            lines_points[i].append(point)
            
    result = []
    for i in range(total_lanes + 1):
        points = np.array(lines_points[i], dtype=np.float32)
        
        # Determine type
        line_type = "edge" if (i == 0 or i == total_lanes) else "divider"
        
        # Determine color
        color = "white"
        if l_count > 0 and r_count > 0 and i == l_count:
            color = "yellow"
            
        result.append({
            "points": points,
            "color": color,
            "type": line_type
        })
            
    return result

class LaneGraph:
    def __init__(self):
        self.roads = {}

    def build(self, road_network: Dict[str, Any]):
        for road_id, data in road_network.items():
            nodes = data.get("edges")
            if not nodes: continue
            
            # Use metadata or defaults
            l_count = data.get("lanesLeft")
            r_count = data.get("lanesRight")
            
            self.roads[road_id] = {
                "lines": subdivide_road(nodes, l_count, r_count),
                "is_one_way": data.get("oneWay", False),
                "l_count": l_count if l_count is not None else 1,
                "r_count": r_count if r_count is not None else 1
            }
