import math
import pytest
from inspection_mission.waypoint_generator import generate_orbit_waypoints


def test_generates_12_waypoints():
    wps = generate_orbit_waypoints(0.0, 0.0, 5.0)
    assert len(wps) == 12


def test_waypoints_at_correct_orbital_radius():
    center_x, center_y, tank_radius = 10.0, 5.0, 3.0
    wps = generate_orbit_waypoints(center_x, center_y, tank_radius)
    expected_radius = tank_radius + 2.0
    for x, y, _ in wps:
        dist = math.sqrt((x - center_x) ** 2 + (y - center_y) ** 2)
        assert abs(dist - expected_radius) < 1e-6


def test_waypoints_at_specified_altitude():
    wps = generate_orbit_waypoints(0.0, 0.0, 5.0, altitude=7.0)
    assert all(z == 7.0 for _, _, z in wps)


def test_default_altitude_is_5m():
    wps = generate_orbit_waypoints(0.0, 0.0, 5.0)
    assert all(z == 5.0 for _, _, z in wps)


def test_waypoints_evenly_spaced():
    wps = generate_orbit_waypoints(0.0, 0.0, 5.0)
    radius = 7.0  # 5 + 2 standoff
    expected_chord = 2 * radius * math.sin(math.pi / 12)
    for i in range(len(wps)):
        x1, y1, _ = wps[i]
        x2, y2, _ = wps[(i + 1) % len(wps)]
        chord = math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)
        assert abs(chord - expected_chord) < 1e-5


def test_custom_n_waypoints():
    wps = generate_orbit_waypoints(0.0, 0.0, 5.0, n_waypoints=8)
    assert len(wps) == 8