# Per-user head calibration.
#
# During calibration the chair is parked facing the wall board. Both the ZED on the chair and
# the glasses' scene camera see the board, which gives the scene camera pose in base_link many
# times a second while the user slowly turns their head. From those samples we solve:
#
#   1. The neck pivot. Each sample i gives the camera orientation R_i and position p_i in
#      base_link. A head rotating about a fixed pivot satisfies p_i = pivot + R_i @ offset,
#      which is linear in pivot (base_link) and offset (camera frame). The pivot is what
#      changes with the user's height and seating position.
#   2. The IMU to camera rotation R_ci, by matching the gyro to the angular velocity seen in
#      successive board poses (centred Kabsch, so a constant gyro bias drops out).
#   3. The rest pose: the mean orientation while the user looks straight at the board.
#   4. Optionally, the yaw offset between the glasses' and the ZED's IMU world frames, so
#      their orientation estimates can be compared later (the heading update).

import datetime
import os
from dataclasses import dataclass, field

import numpy as np
import yaml

from pupil_labs_wrapper.rotations import mean_rotation, so3_log


class CalibrationError(Exception):
    pass


@dataclass
class HeadCalibration:
    user_id: str
    pivot: np.ndarray  # neck pivot in base_link, m
    offset: np.ndarray  # pivot to scene camera, in the camera frame, m
    R_ci: np.ndarray  # glasses IMU frame to scene camera frame
    R_rest: np.ndarray  # scene camera orientation in base_link while looking straight ahead
    R_world_offset: np.ndarray = None  # ZED IMU world <- glasses IMU world, if solved
    stats: dict = field(default_factory=dict)

    def to_dict(self):
        def as_list(a):
            return None if a is None else np.asarray(a).round(6).tolist()

        return {
            'user_id': self.user_id,
            'created': datetime.datetime.now().isoformat(timespec='seconds'),
            'pivot': as_list(self.pivot),
            'offset': as_list(self.offset),
            'R_ci': as_list(self.R_ci),
            'R_rest': as_list(self.R_rest),
            'R_world_offset': as_list(self.R_world_offset),
            'stats': {k: float(v) for k, v in self.stats.items()},
        }

    @classmethod
    def from_dict(cls, d):
        def as_array(key):
            return None if d.get(key) is None else np.array(d[key], dtype=float)

        return cls(
            user_id=d['user_id'],
            pivot=as_array('pivot'),
            offset=as_array('offset'),
            R_ci=as_array('R_ci'),
            R_rest=as_array('R_rest'),
            R_world_offset=as_array('R_world_offset'),
            stats=d.get('stats', {}),
        )

    def save(self, directory):
        os.makedirs(directory, exist_ok=True)
        path = os.path.join(directory, f'{self.user_id}.yaml')
        with open(path, 'w') as f:
            yaml.safe_dump(self.to_dict(), f, sort_keys=False)
        return path

    @classmethod
    def load(cls, directory, user_id):
        path = os.path.join(directory, f'{user_id}.yaml')
        if not os.path.exists(path):
            return None
        with open(path) as f:
            return cls.from_dict(yaml.safe_load(f))


def rotation_spread_deg(rotations):
    """Return the RMS angle (deg) of each rotation about the mean, per principal axis."""
    R_mean = mean_rotation(rotations)
    vecs = np.array([so3_log(R_mean.T @ R) for R in rotations])
    singular = np.linalg.svd(vecs - vecs.mean(axis=0), compute_uv=False)
    return np.degrees(singular / np.sqrt(len(rotations)))


def fit_pivot(rotations, positions):
    """Solve p_i = pivot + R_i @ offset for pivot and offset by least squares."""
    n = len(rotations)
    A = np.zeros((3 * n, 6))
    b = np.zeros(3 * n)
    for k, (R, p) in enumerate(zip(rotations, positions)):
        A[3 * k : 3 * k + 3, 0:3] = np.eye(3)
        A[3 * k : 3 * k + 3, 3:6] = R
        b[3 * k : 3 * k + 3] = p
    x, *_ = np.linalg.lstsq(A, b, rcond=None)
    residual = A @ x - b
    rms = float(np.sqrt(np.mean(residual.reshape(-1, 3) ** 2) * 3))
    return x[0:3], x[3:6], rms


def fit_rotation(a, b):
    """Return R minimising sum |(b_i - mean b) - R (a_i - mean a)|^2 (centred Kabsch)."""
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    a0 = a - a.mean(axis=0)
    b0 = b - b.mean(axis=0)
    U, s, Vt = np.linalg.svd(b0.T @ a0)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))])
    R = U @ D @ Vt
    rms = float(np.sqrt(np.mean(np.sum((b0 - a0 @ R.T) ** 2, axis=1))))
    return R, rms, s


def camera_rates(times, rotations, min_dt=0.1):
    """Angular velocity of the camera (camera frame) between board poses min_dt apart."""
    out = []
    j = 0
    for k in range(len(times)):
        while j < len(times) and times[j] - times[k] < min_dt:
            j += 1
        if j >= len(times):
            break
        dt = times[j] - times[k]
        if dt > 3 * min_dt:
            continue  # a gap in tag sightings
        omega = so3_log(rotations[k].T @ rotations[j]) / dt
        out.append((times[k], times[j], omega))
    return out


def mean_gyro(imu_times, imu_gyro, t0, t1):
    mask = (imu_times >= t0) & (imu_times <= t1)
    if mask.sum() < 2:
        return None
    return imu_gyro[mask].mean(axis=0)


def solve_calibration(
    user_id,
    pose_samples,
    imu_samples,
    heading_samples=(),
    R_ci_fallback=None,
    min_rotation_deg=8.0,
    min_rate=0.3,
    rest_seconds=3.0,
):
    """Solve a HeadCalibration from samples collected while the chair was parked.

    pose_samples: list of (t, R_bc, p_bc) scene camera poses in base_link from the board.
    imu_samples: list of (t, gyro_imu) glasses gyro samples in rad/s.
    heading_samples: list of (R_bc, R_w_glasses, R_w_zed_in_base) for the world offset, where
        R_w_glasses = R_wi (glasses IMU orientation) and R_w_zed_in_base = R_wz @ R_bz.T.
    """
    if len(pose_samples) < 30:
        raise CalibrationError(
            f'Only {len(pose_samples)} board sightings; check both cameras can see the board'
        )
    times = np.array([s[0] for s in pose_samples])
    rotations = np.array([s[1] for s in pose_samples])
    positions = np.array([s[2] for s in pose_samples])

    spread = rotation_spread_deg(rotations)
    if spread[1] < min_rotation_deg:
        raise CalibrationError(
            f'Head barely moved (spread {spread[0]:.1f} and {spread[1]:.1f} deg); '
            'ask the user to look left, right, up and down while keeping the board in view'
        )
    pivot, offset, pivot_rms = fit_pivot(rotations, positions)

    # IMU to camera rotation
    stats = {
        'board_sightings': len(pose_samples),
        'rotation_spread_deg_major': spread[0],
        'rotation_spread_deg_minor': spread[1],
        'pivot_rms_m': pivot_rms,
    }
    R_ci = None
    if imu_samples:
        imu_times = np.array([s[0] for s in imu_samples])
        imu_gyro = np.array([s[1] for s in imu_samples])
        pairs_cam, pairs_imu = [], []
        for t0, t1, omega_cam in camera_rates(times, rotations):
            if np.linalg.norm(omega_cam) < min_rate:
                continue
            omega_imu = mean_gyro(imu_times, imu_gyro, t0, t1)
            if omega_imu is not None:
                pairs_cam.append(omega_cam)
                pairs_imu.append(omega_imu)
        if len(pairs_cam) >= 10:
            R_fit, rate_rms, singular = fit_rotation(pairs_imu, pairs_cam)
            # Needs motion about at least two axes to pin down the rotation. The singular
            # values scale with rate squared, so compare their square roots.
            if np.sqrt(singular[1] / singular[0]) > 0.15:
                R_ci = R_fit
                stats['imu_rate_rms'] = rate_rms
                stats['imu_pairs'] = len(pairs_cam)
    if R_ci is None:
        if R_ci_fallback is None:
            raise CalibrationError(
                'Not enough head rotation to align the glasses IMU with the scene camera'
            )
        R_ci = np.asarray(R_ci_fallback, dtype=float)
        stats['imu_from_config'] = 1

    rest_mask = times <= times[0] + rest_seconds
    R_rest = mean_rotation(rotations[rest_mask])

    R_world_offset = None
    if len(heading_samples) >= 10:
        offsets = [R_wzb @ R_bc @ R_ci @ R_wi.T for R_bc, R_wi, R_wzb in heading_samples]
        R_world_offset = mean_rotation(offsets)
        spread_deg = np.degrees(
            np.sqrt(np.mean([np.sum(so3_log(R_world_offset.T @ R) ** 2) for R in offsets]))
        )
        stats['world_offset_rms_deg'] = spread_deg

    return HeadCalibration(
        user_id=user_id,
        pivot=pivot,
        offset=offset,
        R_ci=R_ci,
        R_rest=R_rest,
        R_world_offset=R_world_offset,
        stats=stats,
    )
