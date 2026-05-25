import numpy as np
from typing import List, Dict, Any

def subdivide_road(nodes: List[Dict[str, Any]], lanes_left: int, lanes_right: int) -> List[np.ndarray]:
    total_lanes = (lanes_left or 1) + (lanes_right or 1)
    lines = [[] for _ in range(total_lanes + 1)]
    
    for node in nodes:
        l = np.array(node["left"])
        r = np.array(node["right"])
        
        for i in range(total_lanes + 1):
            alpha = i / total_lanes
            point = l * (1.0 - alpha) + r * alpha
            lines[i].append(point)
            
    return [np.array(line, dtype=np.float32) for line in lines]

class LaneGraph:
    def __init__(self):
        self.roads = {}

    def build(self, road_network: Dict[str, Any]):
        for road_id, data in road_network.items():
            nodes = data.get("edges")
            if not nodes: continue
            
            # Use metadata or defaults
            l_count = data.get("lanesLeft", 1)
            r_count = data.get("lanesRight", 1)
            
            self.roads[road_id] = {
                "lines": subdivide_road(nodes, l_count, r_count),
                "is_one_way": data.get("oneWay", False),
                "l_count": l_count,
                "r_count": r_count
            }
