import numpy as np

from pupil_labs_wrapper.gaze_projection import (
    distort_pixel,
    intersect_plane,
    pixel_to_ray,
    rotation_x_to,
    undistort_normalized,
)

K = np.array([[890.0, 0.0, 800.0], [0.0, 890.0, 600.0], [0.0, 0.0, 1.0]])
DIST = [-0.13, 0.11, 0.0002, -0.0003, 0.0, 0.17, 0.02, 0.03]


def test_undistort_inverts_distort():
    for x, y in [(0.0, 0.0), (0.3, -0.2), (-0.6, 0.45)]:
        u, v = distort_pixel(x, y, K, DIST)
        xu, yu = undistort_normalized(u, v, K, DIST)
        assert abs(xu - x) < 1e-6 and abs(yu - y) < 1e-6


def test_principal_point_looks_down_the_optical_axis():
    assert np.allclose(pixel_to_ray(800.0, 600.0, K, DIST), [0.0, 0.0, 1.0])


def test_floor_hit():
    origin = np.array([0.0, 0.0, 1.2])
    direction = np.array([1.0, 0.0, -1.0]) / np.sqrt(2)
    hit = intersect_plane(origin, direction, np.array([0.0, 0.0, 1.0]), 0.0, 10.0)
    assert np.allclose(hit, [1.2, 0.0, 0.0])
    assert intersect_plane(origin, -direction, np.array([0.0, 0.0, 1.0]), 0.0, 10.0) is None
    assert intersect_plane(origin, direction, np.array([0.0, 0.0, 1.0]), 0.0, 1.0) is None


def test_rotation_x_to():
    for d in [[1, 0, 0], [0, 1, 0], [-1, 0, 0], [0.3, -0.4, 0.8]]:
        d = np.array(d, float) / np.linalg.norm(d)
        R = rotation_x_to(d)
        assert np.allclose(R @ [1, 0, 0], d)
        assert np.allclose(R.T @ R, np.eye(3))
