# Turn a gaze pixel in the scene image into a ray, and the ray into a point.

import numpy as np


def undistort_normalized(u, v, K, dist, iterations=20):
    """Return the undistorted normalised image point for pixel (u, v).

    dist follows OpenCV order (k1, k2, p1, p2, k3, k4, k5, k6); shorter vectors are padded
    with zeros, so the plain 5-term model works too. Neon uses the 8-term rational model.
    """
    d = np.zeros(8)
    d[: len(dist)] = np.asarray(dist, dtype=float)[:8]
    k1, k2, p1, p2, k3, k4, k5, k6 = d
    xd = (u - K[0, 2]) / K[0, 0]
    yd = (v - K[1, 2]) / K[1, 1]
    x, y = xd, yd
    for _ in range(iterations):
        r2 = x * x + y * y
        radial = (1 + k1 * r2 + k2 * r2**2 + k3 * r2**3) / (1 + k4 * r2 + k5 * r2**2 + k6 * r2**3)
        dx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        dy = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
        x = (xd - dx) / radial
        y = (yd - dy) / radial
    return x, y


def distort_pixel(x, y, K, dist):
    """Project a normalised point to pixels (the inverse of undistort_normalized)."""
    d = np.zeros(8)
    d[: len(dist)] = np.asarray(dist, dtype=float)[:8]
    k1, k2, p1, p2, k3, k4, k5, k6 = d
    r2 = x * x + y * y
    radial = (1 + k1 * r2 + k2 * r2**2 + k3 * r2**3) / (1 + k4 * r2 + k5 * r2**2 + k6 * r2**3)
    xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return K[0, 0] * xd + K[0, 2], K[1, 1] * yd + K[1, 2]


def pixel_to_ray(u, v, K, dist):
    """Return the unit gaze direction in the camera optical frame (z forward, y down)."""
    x, y = undistort_normalized(u, v, K, dist)
    ray = np.array([x, y, 1.0])
    return ray / np.linalg.norm(ray)


def intersect_plane(origin, direction, normal, offset, max_range):
    """Return where the ray hits the plane normal . p = offset, or None.

    The hit must be in front of the eye and within max_range metres.
    """
    denom = float(np.dot(normal, direction))
    if abs(denom) < 1e-6:
        return None
    t = (offset - float(np.dot(normal, origin))) / denom
    if t <= 0.0 or t > max_range:
        return None
    return origin + t * direction


def rotation_x_to(direction):
    """Return the smallest rotation that takes the x axis onto direction."""
    x_axis = np.array([1.0, 0.0, 0.0])
    d = np.asarray(direction, dtype=float)
    d = d / np.linalg.norm(d)
    axis = np.cross(x_axis, d)
    s = np.linalg.norm(axis)
    c = float(np.dot(x_axis, d))
    if s < 1e-9:
        return np.eye(3) if c > 0 else np.diag([-1.0, -1.0, 1.0])
    k = axis / s
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + s * K + (1.0 - c) * K @ K
