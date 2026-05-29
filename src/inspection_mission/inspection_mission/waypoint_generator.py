import math
from typing import List, Tuple


def generate_orbit_waypoints(
    center_x: float,
    center_y: float,
    tank_radius: float,
    altitude: float = 11.0,
    n_waypoints: int = 12,
    standoff: float = 4.0,
) -> List[Tuple[float, float, float]]:
    orbit_radius = tank_radius + standoff
    waypoints = []
    for i in range(n_waypoints):
        angle = 2 * math.pi * i / n_waypoints
        x = center_x + orbit_radius * math.cos(angle)
        y = center_y + orbit_radius * math.sin(angle)
        waypoints.append((y, x, -altitude))
    return waypoints