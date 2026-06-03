import numpy as np
import pytest
from perception_3d.geometric_detector import (
    compute_normal_deviations,
    cluster_anomaly_points,
)


def _flat_plane(n=200):
    """200 points on a flat Z=0 plane — no deformation."""
    xs = np.random.uniform(-1, 1, n)
    ys = np.random.uniform(-1, 1, n)
    zs = np.zeros(n)
    return np.column_stack([xs, ys, zs])


def _plane_with_bump(n=200, bump_height=0.5):
    """Flat plane with a small spherical bump — deformation present."""
    points = _flat_plane(n)
    bump_center = np.array([0.0, 0.0])
    bump_radius = 0.2
    dists = np.linalg.norm(points[:, :2] - bump_center, axis=1)
    bump_mask = dists < bump_radius
    points[bump_mask, 2] += bump_height * (1 - dists[bump_mask] / bump_radius)
    return points


def test_flat_plane_has_low_normal_deviation():
    points = _flat_plane(300)
    deviations = compute_normal_deviations(points, search_radius=0.3)
    # Flat plane: almost all normal deviations should be < 10 degrees
    assert np.percentile(deviations, 95) < 10.0


def test_bumped_plane_has_high_deviation_at_bump():
    points = _plane_with_bump(400)
    deviations = compute_normal_deviations(points, search_radius=0.3)
    # At least some points should have high deviation (the bump region)
    assert np.max(deviations) > 20.0


def test_cluster_anomaly_points_finds_bump_centroid():
    points = _plane_with_bump(2000)
    deviations = compute_normal_deviations(points, search_radius=0.3)
    anomaly_mask = deviations > 20.0
    centroids = cluster_anomaly_points(points[anomaly_mask], eps=0.15, min_points=5)
    # Should find at least one cluster near (0, 0)
    assert len(centroids) >= 1
    nearest = min(centroids, key=lambda c: np.linalg.norm(c[:2]))
    assert np.linalg.norm(nearest[:2]) < 0.3


def test_cluster_returns_empty_for_sparse_anomalies():
    # Only 3 anomaly points — below min_points, should form no cluster
    points = np.random.rand(3, 3)
    centroids = cluster_anomaly_points(points, eps=0.15, min_points=5)
    assert len(centroids) == 0