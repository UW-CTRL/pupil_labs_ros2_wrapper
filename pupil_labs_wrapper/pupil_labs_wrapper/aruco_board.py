# Wall board of ArUco tags: layout, detection and camera pose.
#
# The board frame is defined by the YAML layout. Each tag's own frame has x to the right,
# y up and z out of the tag towards the viewer, with its corners in OpenCV ArUco order
# (top-left, top-right, bottom-right, bottom-left).
#
# Works with both the OpenCV 4.5 ArUco API (Ubuntu 22.04 / Humble) and the 4.7+ API.

import argparse

import cv2
import numpy as np
import yaml

from pupil_labs_wrapper.rotations import rpy_to_rot


class ArucoBoard:
    def __init__(self, dictionary_name, tags):
        """Build a board from {tag id: (size_m, R_board_tag, t_board_tag)}."""
        self.dictionary_name = dictionary_name
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))
        self.tags = tags
        self.corners = {}
        for tag_id, (size, R, t) in tags.items():
            h = size / 2.0
            local = np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])
            self.corners[tag_id] = local @ R.T + t
        all_corners = np.concatenate(list(self.corners.values()))
        centred = all_corners - all_corners.mean(axis=0)
        self.planar = np.linalg.svd(centred, compute_uv=False)[2] < 1e-6

    @classmethod
    def from_dict(cls, config):
        tags = {}
        grid = config.get('grid')
        if grid:
            # A rows x cols grid in the board's x-y plane, ids counting left to right from
            # the top-left tag, which sits at the origin
            size = float(grid['tag_size'])
            pitch = size + float(grid['spacing'])
            for row in range(int(grid['rows'])):
                for col in range(int(grid['cols'])):
                    tag_id = int(grid.get('first_id', 0)) + row * int(grid['cols']) + col
                    tags[tag_id] = (size, np.eye(3), np.array([col * pitch, -row * pitch, 0.0]))
        for tag in config.get('tags', []):
            R = rpy_to_rot(*tag.get('rpy', [0.0, 0.0, 0.0]))
            tags[int(tag['id'])] = (float(tag['size']), R, np.array(tag['position'], float))
        if not tags:
            raise ValueError('Board config needs a grid or a list of tags')
        return cls(config.get('dictionary', 'DICT_4X4_50'), tags)

    @classmethod
    def from_yaml(cls, path):
        with open(path) as f:
            return cls.from_dict(yaml.safe_load(f))


def _detector_parameters():
    if hasattr(cv2.aruco, 'DetectorParameters_create'):
        params = cv2.aruco.DetectorParameters_create()
    else:
        params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return params


class BoardDetector:
    def __init__(self, board, min_tags=1, max_reprojection_px=3.0):
        self.board = board
        self.min_tags = min_tags
        self.max_reprojection_px = max_reprojection_px
        params = _detector_parameters()
        if hasattr(cv2.aruco, 'ArucoDetector'):
            detector = cv2.aruco.ArucoDetector(board.dictionary, params)
            self._detect = detector.detectMarkers
        else:
            self._detect = lambda image: cv2.aruco.detectMarkers(
                image, board.dictionary, parameters=params
            )

    def detect(self, gray):
        corners, ids, _ = self._detect(gray)
        if ids is None:
            return {}
        return {
            int(i): c.reshape(4, 2)
            for i, c in zip(ids.flatten(), corners)
            if int(i) in self.board.corners
        }

    def estimate_pose(self, gray, K, dist):
        """Return (R_cam_board, t_cam_board, tag count, RMS reprojection px), or None."""
        found = self.detect(gray)
        if len(found) < self.min_tags:
            return None
        object_points = np.concatenate([self.board.corners[i] for i in found])
        image_points = np.concatenate([found[i] for i in found]).astype(np.float64)
        K = np.asarray(K, dtype=np.float64)
        dist = np.asarray(dist, dtype=np.float64)
        flag = cv2.SOLVEPNP_IPPE if self.board.planar else cv2.SOLVEPNP_SQPNP
        ok, rvec, tvec = cv2.solvePnP(object_points, image_points, K, dist, flags=flag)
        if not ok:
            return None
        rvec, tvec = cv2.solvePnPRefineLM(object_points, image_points, K, dist, rvec, tvec)
        projected, _ = cv2.projectPoints(object_points, rvec, tvec, K, dist)
        rms = float(np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - image_points) ** 2, 1))))
        if rms > self.max_reprojection_px or tvec[2, 0] <= 0:
            return None
        R, _ = cv2.Rodrigues(rvec)
        return R, tvec.reshape(3), len(found), rms


def render_board(board, pixels_per_metre, margin_m=0.02):
    """Draw a planar board in its x-y plane as a printable grayscale image."""
    if not board.planar:
        raise ValueError('Only planar boards can be printed as one sheet')
    pts = np.concatenate(list(board.corners.values()))
    lo = pts[:, :2].min(axis=0) - margin_m
    hi = pts[:, :2].max(axis=0) + margin_m
    width, height = np.ceil((hi - lo) * pixels_per_metre).astype(int)
    image = np.full((height, width), 255, np.uint8)
    for tag_id, (size, _, _) in board.tags.items():
        side = int(round(size * pixels_per_metre))
        if hasattr(cv2.aruco, 'generateImageMarker'):
            marker = cv2.aruco.generateImageMarker(board.dictionary, tag_id, side)
        else:
            marker = cv2.aruco.drawMarker(board.dictionary, tag_id, side)
        top_left = board.corners[tag_id][0]
        col = int(round((top_left[0] - lo[0]) * pixels_per_metre))
        row = int(round((hi[1] - top_left[1]) * pixels_per_metre))
        image[row : row + side, col : col + side] = marker
    return image


def make_wall_board_main(args=None):
    parser = argparse.ArgumentParser(description='Render the wall board layout as a PNG')
    parser.add_argument('config', help='board YAML, e.g. config/wall_board.yaml')
    parser.add_argument('output', help='PNG file to write')
    parser.add_argument('--dpi', type=float, default=300.0)
    parsed = parser.parse_args(args)
    board = ArucoBoard.from_yaml(parsed.config)
    image = render_board(board, parsed.dpi / 0.0254)
    cv2.imwrite(parsed.output, image)
    print(
        f'Wrote {parsed.output}. Print it at {parsed.dpi:.0f} dpi with no scaling, '
        'then check one tag side with a ruler.'
    )
