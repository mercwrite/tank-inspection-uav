import math
from typing import List, Tuple


def generate_orbit_waypoints(
    center_x: float,
    center_y: float,
    tank_radius: float,
    altitude: float = 11.0,
    n_waypoints: int = 12,
    standoff: float = 6.0,
    altitude_layers: int = 1,
    altitude_step: float = 3.0,
) -> List[Tuple[float, float, float]]:
    """Generate orbital waypoints around a tank at one or more altitudes.

    Each layer descends by altitude_step from the starting altitude so the
    drone scans the full tank height top-to-bottom.
    """
    orbit_radius = tank_radius + standoff
    waypoints = []
    for layer in range(altitude_layers):
        layer_altitude = altitude - layer * altitude_step
        for i in range(n_waypoints):
            angle = 2 * math.pi * i / n_waypoints
            x = center_x + orbit_radius * math.cos(angle)
            y = center_y + orbit_radius * math.sin(angle)
            # PX4 NED: altitude is negative Z (positive = up)
            waypoints.append((y, x, -layer_altitude))
    return waypoints