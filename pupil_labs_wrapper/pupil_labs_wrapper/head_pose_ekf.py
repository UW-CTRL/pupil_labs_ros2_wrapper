# Error-state EKF for the pose of the glasses' scene camera relative to the wheelchair.
#
# Frames: b = wheelchair base_link, c = scene camera (optical), i = glasses IMU.
#
# Nominal state
#   R      R_bc, scene camera orientation in base_link
#   bias   gyro bias, rad/s, expressed in the camera frame
#   pivot  neck pivot c in base_link, metres; it moves slowly when the user shifts in the seat
# The camera position is pivot + R @ offset, where offset (pivot to camera, camera frame) and
# R_ci (IMU to camera rotation) come from the per-user calibration and are held fixed here.
#
# Error state (9): dtheta (right-multiplicative, R = R_hat @ exp(dtheta)), dbias, dpivot.
#
# The glasses gyro measures the head's rotation in the world, so the chair's own rotation
# (from the ZED IMU, or /odom as a fallback) is subtracted in the predict step.

from collections import deque
from dataclasses import dataclass

import numpy as np

from pupil_labs_wrapper.rotations import skew, so3_exp, so3_log

# 99.9% chi-squared gates
CHI2_GATE_3DOF = 16.27
CHI2_GATE_6DOF = 22.46

STANDARD_GRAVITY = 9.80665


@dataclass
class EkfParams:
    gyro_noise: float = 0.005  # rad/s/sqrt(Hz), white noise on the gyro
    gyro_bias_walk: float = 0.0002  # rad/s^2/sqrt(Hz)
    pivot_walk: float = 0.002  # m/sqrt(s), how fast the neck pivot can drift
    init_rot_sigma: float = 0.05  # rad
    init_bias_sigma: float = 0.02  # rad/s
    init_pivot_sigma: float = 0.03  # m
    max_predict_dt: float = 0.2  # s, longer gaps skip integration but grow covariance
    history_seconds: float = 0.5  # how far back delayed measurements may reach
    max_rejections: int = 10  # consecutive rejected tag poses before re-initialising


class HeadPoseEKF:
    def __init__(self, R_ci=None, offset=None, params=None):
        self.params = params or EkfParams()
        self.R_ci = np.eye(3) if R_ci is None else np.asarray(R_ci, dtype=float)
        self.offset = np.array([0.0, 0.0, 0.1]) if offset is None else np.asarray(offset, float)
        self.initialized = False
        self.t = None
        self.R = np.eye(3)
        self.bias = np.zeros(3)
        self.pivot = np.zeros(3)
        self.P = np.eye(9)
        self.history = deque()
        self.rejections = 0

    # ----- state access -------------------------------------------------------------------

    def position(self):
        return self.pivot + self.R @ self.offset

    def pose_covariance(self):
        """Covariance of (x, y, z, rot_x, rot_y, rot_z) in base_link, as ROS expects."""
        J = np.zeros((6, 9))
        J[0:3, 0:3] = -self.R @ skew(self.offset)
        J[0:3, 6:9] = np.eye(3)
        J[3:6, 0:3] = self.R
        return J @ self.P @ J.T

    def set_calibration(self, R_ci, offset):
        self.R_ci = np.asarray(R_ci, dtype=float)
        self.offset = np.asarray(offset, dtype=float)
        self.initialized = False

    # ----- initialisation -----------------------------------------------------------------

    def initialize(self, t, R_bc, p_bc):
        p = self.params
        self.R = np.asarray(R_bc, dtype=float).copy()
        self.pivot = np.asarray(p_bc, dtype=float) - self.R @ self.offset
        self.bias = np.zeros(3)
        self.P = np.diag(
            [p.init_rot_sigma**2] * 3 + [p.init_bias_sigma**2] * 3 + [p.init_pivot_sigma**2] * 3
        )
        self.t = t
        self.history.clear()
        self.history.append((t, self.R.copy()))
        self.initialized = True
        self.rejections = 0

    # ----- predict ------------------------------------------------------------------------

    def predict(self, t, gyro_imu, chair_rate_base=None):
        """Integrate one glasses gyro sample (rad/s, IMU frame) up to time t."""
        if not self.initialized:
            return
        dt = t - self.t
        if dt <= 0.0:
            return
        p = self.params
        if dt > p.max_predict_dt:
            # A gap in the IMU stream: don't integrate a stale rate, just grow uncertainty
            self.P[0:3, 0:3] += np.eye(3) * (p.gyro_noise**2 + (0.5 * dt) ** 2) * dt
            self.t = t
            return
        chair = np.zeros(3) if chair_rate_base is None else np.asarray(chair_rate_base)
        omega = self.R_ci @ np.asarray(gyro_imu, dtype=float) - self.bias - self.R.T @ chair
        dR = so3_exp(omega * dt)
        self.R = self.R @ dR

        F = np.eye(9)
        F[0:3, 0:3] = dR.T
        F[0:3, 3:6] = -np.eye(3) * dt
        Q = np.diag(
            [p.gyro_noise**2 * dt] * 3
            + [p.gyro_bias_walk**2 * dt] * 3
            + [p.pivot_walk**2 * dt] * 3
        )
        self.P = F @ self.P @ F.T + Q
        self.t = t
        self._remember(t)

    def _remember(self, t):
        self.history.append((t, self.R.copy()))
        while self.history and self.history[0][0] < t - self.params.history_seconds:
            self.history.popleft()

    def _orientation_at(self, t):
        """Return the nominal orientation at a past time t, from the predict history."""
        best = None
        for stamp, R in self.history:
            if stamp > t:
                break
            best = R
        if best is None:
            best = self.history[0][1] if self.history else self.R
        return best

    # ----- updates ------------------------------------------------------------------------

    def update_pose(self, t, R_bc, p_bc, rot_sigma, pos_sigma):
        """Correct with a camera pose measured at time t (for example from the wall tags)."""
        if not self.initialized:
            self.initialize(t, R_bc, p_bc)
            return True
        R_then = self._orientation_at(t)
        dR = R_then.T @ self.R  # rotation since the measurement was taken
        r_rot = dR.T @ so3_log(R_then.T @ np.asarray(R_bc))
        r_pos = np.asarray(p_bc) - (self.pivot + R_then @ self.offset)
        H = np.zeros((6, 9))
        H[0:3, 0:3] = np.eye(3)
        H[3:6, 0:3] = -R_then @ skew(self.offset) @ dR
        H[3:6, 6:9] = np.eye(3)
        noise = np.diag([rot_sigma**2] * 3 + [pos_sigma**2] * 3)
        accepted = self._correct(np.concatenate([r_rot, r_pos]), H, noise, CHI2_GATE_6DOF)
        if accepted:
            self.rejections = 0
        else:
            self.rejections += 1
            if self.rejections >= self.params.max_rejections:
                # The tags keep disagreeing with the filter, so trust the tags
                self.initialize(t, R_bc, p_bc)
                return True
        return accepted

    def update_rotation(self, t, R_bc, rot_sigma):
        """Correct with a camera orientation measured at time t (the IMU heading update)."""
        if not self.initialized:
            return False
        R_then = self._orientation_at(t)
        dR = R_then.T @ self.R
        r = dR.T @ so3_log(R_then.T @ np.asarray(R_bc))
        H = np.zeros((3, 9))
        H[:, 0:3] = np.eye(3)
        return self._correct(r, H, np.eye(3) * rot_sigma**2, CHI2_GATE_3DOF)

    def update_gravity(self, accel_imu, accel_chair_base, sigma, magnitude_tolerance=0.5):
        """Correct roll and pitch with the specific force seen by the glasses and the chair.

        accel_imu is the glasses accelerometer (m/s^2, IMU frame) and accel_chair_base the
        chair accelerometer rotated into base_link. When the head is not accelerating
        relative to the chair, both feel the same force, so R_bc maps one onto the other.
        This also holds while the chair accelerates or sits on a slope.
        """
        if not self.initialized:
            return False
        a_c = self.R_ci @ np.asarray(accel_imu, dtype=float)
        a_b = np.asarray(accel_chair_base, dtype=float)
        n_c, n_b = np.linalg.norm(a_c), np.linalg.norm(a_b)
        if n_c < 1e-3 or n_b < 1e-3 or abs(n_c - n_b) > magnitude_tolerance:
            return False
        u_c, u_b = a_c / n_c, a_b / n_b
        r = u_b - self.R @ u_c
        H = np.zeros((3, 9))
        H[:, 0:3] = -self.R @ skew(u_c)
        return self._correct(r, H, np.eye(3) * sigma**2, CHI2_GATE_3DOF)

    def _correct(self, residual, H, noise, gate):
        S = H @ self.P @ H.T + noise
        S_inv = np.linalg.inv(S)
        if residual @ S_inv @ residual > gate:
            return False
        K = self.P @ H.T @ S_inv
        dx = K @ residual
        self.R = self.R @ so3_exp(dx[0:3])
        self.bias = self.bias + dx[3:6]
        self.pivot = self.pivot + dx[6:9]
        IKH = np.eye(9) - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ noise @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        return True
