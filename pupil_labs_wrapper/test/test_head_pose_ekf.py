import numpy as np

from pupil_labs_wrapper.head_pose_ekf import HeadPoseEKF
from pupil_labs_wrapper.rotations import so3_exp, so3_log
import sim_head as sim


def angle_deg(R_a, R_b):
    return np.degrees(np.linalg.norm(so3_log(R_a.T @ R_b)))


def run(duration, tag_times, chair=0.0, seed=0, gravity=False):
    rng = np.random.default_rng(seed)
    ekf = HeadPoseEKF(R_ci=sim.R_CI, offset=sim.OFFSET)
    ekf.initialize(0.0, sim.head_rotation(0.0), sim.camera_position(0.0))
    dt = 1.0 / 200.0
    for k in range(1, int(duration / dt) + 1):
        t = k * dt
        chair_rate = sim.chair_rate(t, chair)
        ekf.predict(t, sim.glasses_gyro(t, chair, rng, 0.003), chair_rate)
        if gravity:
            R = sim.head_rotation(t)
            g_base = np.array([0.0, 0.0, 9.81])
            ekf.update_gravity(sim.R_CI.T @ R.T @ g_base + rng.normal(0, 0.05, 3), g_base, 0.05)
        if any(abs(t - s) < dt / 2 for s in tag_times):
            R_meas = sim.head_rotation(t) @ so3_exp(rng.normal(0, 0.005, 3))
            p_meas = sim.camera_position(t) + rng.normal(0, 0.005, 3)
            ekf.update_pose(t, R_meas, p_meas, 0.01, 0.01)
    return ekf, t


def test_tracks_head_and_bias_with_tags():
    tags = np.arange(0.0, 20.0, 1.0 / 15.0)
    ekf, t = run(20.0, tags)
    assert angle_deg(ekf.R, sim.head_rotation(t)) < 1.0
    assert np.linalg.norm(ekf.position() - sim.camera_position(t)) < 0.01
    assert np.linalg.norm(ekf.bias - sim.R_CI @ sim.BIAS_IMU) < 0.005


def test_coasts_through_a_tag_gap_while_the_chair_turns():
    tags = np.arange(0.0, 15.0, 1.0 / 15.0)
    ekf, t = run(25.0, tags, chair=0.3)
    # 10 s without tags while the chair turns: the chair rotation must not leak into the head
    assert angle_deg(ekf.R, sim.head_rotation(t)) < 3.0


def test_gravity_holds_roll_and_pitch():
    tags = np.arange(0.0, 15.0, 1.0 / 15.0)
    ekf, t = run(40.0, tags, gravity=True)
    up_true = sim.head_rotation(t).T @ np.array([0.0, 0.0, 1.0])
    up_est = ekf.R.T @ np.array([0.0, 0.0, 1.0])
    assert np.degrees(np.arccos(np.clip(up_true @ up_est, -1, 1))) < 1.5


def test_rejects_an_outlier_pose_and_recovers_after_repeated_disagreement():
    ekf = HeadPoseEKF(R_ci=sim.R_CI, offset=sim.OFFSET)
    ekf.initialize(0.0, sim.head_rotation(0.0), sim.camera_position(0.0))
    for k in range(1, 21):
        ekf.predict(k * 0.005, sim.glasses_gyro(k * 0.005), None)
    wrong = sim.head_rotation(0.1) @ so3_exp([0.0, 0.5, 0.0])
    assert not ekf.update_pose(0.1, wrong, sim.camera_position(0.1), 0.01, 0.01)
    for _ in range(ekf.params.max_rejections):
        ekf.update_pose(0.1, wrong, sim.camera_position(0.1), 0.01, 0.01)
    assert angle_deg(ekf.R, wrong) < 0.1


def test_delayed_tag_measurement_is_applied_at_its_own_time():
    rng = np.random.default_rng(1)
    ekf = HeadPoseEKF(R_ci=sim.R_CI, offset=sim.OFFSET)
    ekf.initialize(
        0.0, sim.head_rotation(0.0) @ so3_exp([0.03, -0.03, 0.02]), sim.camera_position(0.0)
    )
    dt = 0.005
    for k in range(1, 2001):
        t = k * dt
        ekf.predict(t, sim.glasses_gyro(t, 0.0, rng, 0.003), None)
        if k % 7 == 0 and t > 0.06:
            t_img = t - 0.05  # the image is 50 ms old when its detection arrives
            ekf.update_pose(
                t_img, sim.head_rotation(t_img), sim.camera_position(t_img), 0.01, 0.01
            )
    assert angle_deg(ekf.R, sim.head_rotation(t)) < 1.0


def test_pose_covariance_is_symmetric_positive():
    ekf = HeadPoseEKF(R_ci=sim.R_CI, offset=sim.OFFSET)
    ekf.initialize(0.0, sim.head_rotation(0.0), sim.camera_position(0.0))
    cov = ekf.pose_covariance()
    assert np.allclose(cov, cov.T)
    assert np.all(np.linalg.eigvalsh(cov) > 0)
