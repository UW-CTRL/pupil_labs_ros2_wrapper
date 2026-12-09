import numpy as np
import pytest

from pupil_labs_wrapper.rotations import so3_exp, so3_log

cv2 = pytest.importorskip('cv2')
from pupil_labs_wrapper.aruco_board import ArucoBoard, BoardDetector, render_board  # noqa: E402

BOARD = {
    'dictionary': 'DICT_4X4_50',
    'grid': {'rows': 2, 'cols': 3, 'tag_size': 0.15, 'spacing': 0.05},
}
K = np.array([[900.0, 0.0, 800.0], [0.0, 900.0, 600.0], [0.0, 0.0, 1.0]])


def view_board(board, R_cb, t_cb):
    """Render the board as the camera at pose (R_cb, t_cb) would see it."""
    ppm = 2000.0
    sheet = render_board(board, ppm, margin_m=0.02)
    pts = np.concatenate(list(board.corners.values()))
    lo_x = pts[:, 0].min() - 0.02
    hi_y = pts[:, 1].max() + 0.02
    h, w = sheet.shape
    sheet_px = np.array([[0, 0], [w, 0], [w, h], [0, h]], np.float32)
    board_xy = np.array([[lo_x + u / ppm, hi_y - v / ppm, 0.0] for u, v in sheet_px], np.float64)
    rvec, _ = cv2.Rodrigues(R_cb)
    image_px, _ = cv2.projectPoints(board_xy, rvec, t_cb, K, None)
    H = cv2.getPerspectiveTransform(sheet_px, image_px.reshape(4, 2).astype(np.float32))
    return cv2.warpPerspective(sheet, H, (1600, 1200), borderValue=200)


def test_grid_layout():
    board = ArucoBoard.from_dict(BOARD)
    assert sorted(board.corners) == [0, 1, 2, 3, 4, 5]
    assert board.planar
    assert np.allclose(board.corners[1][0], [0.2 - 0.075, 0.075, 0.0])


def test_pose_from_rendered_view():
    board = ArucoBoard.from_dict(BOARD)
    # Camera 1.5 m in front of the board, turned a little
    R_cb = so3_exp([0.15, -0.25, 0.05]) @ np.diag([1.0, -1.0, -1.0])
    t_cb = np.array([-0.2, 0.05, 1.5])
    image = view_board(board, R_cb, t_cb)
    result = BoardDetector(board, min_tags=2).estimate_pose(image, K, np.zeros(5))
    assert result is not None
    R, t, count, rms = result
    assert count == 6
    assert np.degrees(np.linalg.norm(so3_log(R.T @ R_cb))) < 0.5
    assert np.linalg.norm(t - t_cb) < 0.01
    assert rms < 1.0
