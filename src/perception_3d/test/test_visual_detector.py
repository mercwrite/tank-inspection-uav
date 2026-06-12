import numpy as np
import pytest
from perception_3d.visual_detector import (
    mask_to_3d_point,
    build_camera_matrix,
)


def test_mask_to_3d_projects_center_pixel():
    # Camera intrinsics: fx=fy=500, cx=320, cy=240
    K = build_camera_matrix(fx=500.0, fy=500.0, cx=320.0, cy=240.0)
    # Mask: single pixel at image center (row=240, col=320), depth=2.0m
    mask = np.zeros((480, 640), dtype=bool)
    mask[240, 320] = True
    depth = np.full((480, 640), 2.0, dtype=np.float32)

    point = mask_to_3d_point(mask, depth, K)

    # At image center, X and Y should be ~0, Z should be depth
    assert point is not None
    assert abs(point[0]) < 1e-6  # X ≈ 0
    assert abs(point[1]) < 1e-6  # Y ≈ 0
    assert abs(point[2] - 2.0) < 1e-6  # Z = depth


def test_mask_to_3d_projects_off_center_pixel():
    K = build_camera_matrix(fx=500.0, fy=500.0, cx=320.0, cy=240.0)
    mask = np.zeros((480, 640), dtype=bool)
    mask[240, 420] = True  # 100px right of center
    depth = np.full((480, 640), 1.0, dtype=np.float32)

    point = mask_to_3d_point(mask, depth, K)

    # X = (col - cx) * Z / fx = (420 - 320) * 1.0 / 500 = 0.2
    assert point is not None
    assert abs(point[0] - 0.2) < 1e-5
    assert abs(point[2] - 1.0) < 1e-5


def test_mask_to_3d_returns_none_for_invalid_depth():
    K = build_camera_matrix(fx=500.0, fy=500.0, cx=320.0, cy=240.0)
    mask = np.zeros((480, 640), dtype=bool)
    mask[240, 320] = True
    depth = np.zeros((480, 640), dtype=np.float32)  # zero depth = invalid

    point = mask_to_3d_point(mask, depth, K)
    assert point is None


def test_mask_to_3d_returns_none_for_empty_mask():
    K = build_camera_matrix(fx=500.0, fy=500.0, cx=320.0, cy=240.0)
    mask = np.zeros((480, 640), dtype=bool)
    depth = np.full((480, 640), 2.0, dtype=np.float32)

    point = mask_to_3d_point(mask, depth, K)
    assert point is None


def test_build_camera_matrix_shape():
    K = build_camera_matrix(fx=600.0, fy=600.0, cx=320.0, cy=240.0)
    assert K.shape == (3, 3)
    assert K[0, 0] == 600.0
    assert K[1, 1] == 600.0
    assert K[0, 2] == 320.0
    assert K[1, 2] == 240.0