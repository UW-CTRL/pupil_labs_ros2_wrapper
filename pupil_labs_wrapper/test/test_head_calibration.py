import numpy as np
import pytest

from pupil_labs_wrapper.head_calibration import (
    CalibrationError,
    HeadCalibration,
    fit_pivot,
    solve_calibration,
)
from pupil_labs_wrapper.rotations import rpy_to_rot, so3_exp, so3_log
import sim_head as sim


def samples(duration=25.0, amplitude=1.0, seed=0):
    rng = np.random.default_rng(seed)
    poses = []
    for t in np.arange(0.0, duration, 1.0 / 30.0):
        R = sim.head_rotation(t, amplitude) if amplitude else sim.head_rotation(0.0, 0.0)
        p = sim.PIVOT + R @ sim.OFFSET
        poses.append((t, R @ so3_exp(rng.normal(0, 0.004, 3)), p + rng.normal(0, 0.003, 3)))
    imu = [(t, sim.glasses_gyro(t, 0.0, rng, 0.01)) for t in np.arange(0.0, duration, 0.005)]
    return poses, imu


def test_fit_pivot_exact():
    rotations = [rpy_to_rot(*a) for a in np.random.default_rng(2).normal(0, 0.4, (20, 3))]
    positions = [sim.PIVOT + R @ sim.OFFSET for R in rotations]
    pivot, offset, rms = fit_pivot(rotations, positions)
    assert np.allclose(pivot, sim.PIVOT, atol=1e-9)
    assert np.allclose(offset, sim.OFFSET, atol=1e-9)
    assert rms < 1e-9


def test_solve_recovers_pivot_offset_and_imu_rotation(tmp_path):
    poses, imu = samples()
    calib = solve_calibration('p01', poses, imu)
    assert np.linalg.norm(calib.pivot - sim.PIVOT) < 0.01
    assert np.linalg.norm(calib.offset - sim.OFFSET) < 0.01
    assert np.degrees(np.linalg.norm(so3_log(calib.R_ci.T @ sim.R_CI))) < 1.5

    calib.save(str(tmp_path))
    loaded = HeadCalibration.load(str(tmp_path), 'p01')
    assert np.allclose(loaded.pivot, calib.pivot, atol=1e-6)
    assert np.allclose(loaded.R_ci, calib.R_ci, atol=1e-6)
    assert HeadCalibration.load(str(tmp_path), 'nobody') is None


def test_solve_refuses_a_still_head():
    poses, imu = samples(amplitude=0.0)
    with pytest.raises(CalibrationError):
        solve_calibration('p01', poses, imu)


def test_world_offset_between_imus():
    poses, imu = samples(duration=12.0)
    R_offset = so3_exp([0.0, 0.0, 1.0])  # the two IMUs disagree on north by about 57 deg
    R_wzb = so3_exp([0.0, 0.0, -0.4])  # ZED world <- base_link
    heading = []
    for _, R_bc, _ in poses[::10]:
        R_wi = R_offset.T @ R_wzb @ R_bc @ sim.R_CI
        heading.append((R_bc, R_wi, R_wzb))
    calib = solve_calibration('p01', poses, imu, heading_samples=heading)
    assert np.degrees(np.linalg.norm(so3_log(calib.R_world_offset.T @ R_offset))) < 2.0
