import numpy as np
from typing import List, Dict, Any

def subdivide_road(nodes: List[Dict[str, Any]], lanes_left: Any, lanes_right: Any) -> List[Dict[str, Any]]:
    # Metadata from BeamNG can come as strings (e.g. "1") or None.
    # We must cast to int explicitly to avoid TypeError in math ops.
    try:
        l_count = int(lanes_left) if lanes_left is not None else 1
    except (ValueError, TypeError):
        l_count = 1
        
    try:
        r_count = int(lanes_right) if lanes_right is not None else 1
    except (ValueError, TypeError):
        r_count = 1
    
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
        color = "#ffffff"
        if l_count > 0 and r_count > 0 and i == l_count:
            color = "#ffff00"
            
        result.append({
            "points": points.tolist(),
            "color": color,
            "type": line_type,
            "width": 0.15
        })
            
    return result

class LaneGraph:
    def __init__(self):
        self.roads = {}

    def build(self, road_network: Dict[str, Any]):
        import logging
        logger = logging.getLogger(__name__)
        logger.info("Building LaneGraph from %d raw road objects", len(road_network))
        
        valid_count = 0
        for road_id, data in road_network.items():
            nodes = data.get("edges")
            if not nodes:
                continue
            
            valid_count += 1
            # Use metadata or defaults. Note: BeamNG metadata fields can be strings.
            try:
                l_count = int(data.get("lanesLeft")) if data.get("lanesLeft") is not None else 1
            except (ValueError, TypeError):
                l_count = 1
                
            try:
                r_count = int(data.get("lanesRight")) if data.get("lanesRight") is not None else 1
            except (ValueError, TypeError):
                r_count = 1
            
            self.roads[road_id] = {
                "lines": subdivide_road(nodes, l_count, r_count),
                "is_one_way": data.get("oneWay", False),
                "l_count": l_count,
                "r_count": r_count
            }
        logger.info("LaneGraph built with %d valid road segments (others had no 'edges' data)", valid_count)

    def _fetch_lines_in_radius(self, ego_pos_2d: np.ndarray, radius: float) -> List[Dict[str, Any]]:
        nearby = []
        for road_id, data in self.roads.items():
            lines = data["lines"]
            if not lines or len(lines) == 0:
                continue
            
            # Use the first line (usually an edge) to check proximity.
            # Check distance to ALL points in the line using NumPy for robustness.
            points = np.array(lines[0]["points"], dtype=np.float32)
            if points.size == 0:
                continue
                
            points_2d = points[:, :2]
            dists = np.linalg.norm(points_2d - ego_pos_2d, axis=1)
            
            if np.any(dists < radius):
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
        
        import logging
        logger = logging.getLogger(__name__)
        logger.debug("Nearby roads search at %s (r=%0.1f): found %d lines", ego_pos_2d, search_radius, len(nearby))
        
        # Throttling logic
        if search_radius >= 200.0 and len(nearby) > 500:
            nearby = self._fetch_lines_in_radius(ego_pos_2d, 100.0)
            logger.debug("Throttled search (r=100.0): found %d lines", len(nearby))
                
        return nearby
