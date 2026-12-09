# Track the user's head relative to the wheelchair and publish their gaze in base_link.
#
# Inputs
#   pupil_labs/scene_img, pupil_labs/scene_camera_info   glasses scene camera
#   pupil_labs/imu                                        glasses IMU
#   pupil_labs/gaze                                       gaze pixel in the scene image
#   ZED left image, camera info and IMU                   camera fixed to the chair
#   /odom                                                 chair turn rate, if the ZED IMU is absent
#
# How it works
#   A wall board of ArUco tags is seen by both the ZED (whose pose on the chair is in TF) and
#   the glasses. Chaining the two gives the scene camera pose in base_link. An EKF integrates
#   the glasses gyro minus the chair's rotation between board sightings, and corrects roll and
#   pitch with gravity and, optionally, yaw with the two IMUs' headings.
#   Call ~/calibrate with the chair parked facing the board to fit the user's neck pivot and
#   the IMU mounting; the result is saved per user_id and loaded at start.
#
# OpenCV here must be the system one. Run this node without the realtime API's virtualenv on
# PYTHONPATH: that venv's NumPy 2 breaks the system OpenCV.

import os
import threading
import time

from ament_index_python.packages import get_package_share_directory
import cv2
from egocentric_msg.msg import GazeData
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformBroadcaster, TransformListener
from visualization_msgs.msg import Marker

from pupil_labs_wrapper.aruco_board import ArucoBoard, BoardDetector
from pupil_labs_wrapper.gaze_projection import intersect_plane, pixel_to_ray, rotation_x_to
from pupil_labs_wrapper.head_calibration import (
    CalibrationError,
    HeadCalibration,
    solve_calibration,
)
from pupil_labs_wrapper.head_pose_ekf import STANDARD_GRAVITY, EkfParams, HeadPoseEKF
from pupil_labs_wrapper.rotations import (
    invert_transform,
    make_transform,
    quat_to_rot,
    rot_to_quat,
    rpy_to_rot,
    so3_exp,
    so3_log,
)

GRAY_CONVERSIONS = {
    'bgr8': cv2.COLOR_BGR2GRAY,
    'rgb8': cv2.COLOR_RGB2GRAY,
    'bgra8': cv2.COLOR_BGRA2GRAY,
    'rgba8': cv2.COLOR_RGBA2GRAY,
}
CHANNELS = {'mono8': 1, 'bgr8': 3, 'rgb8': 3, 'bgra8': 4, 'rgba8': 4}


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def image_to_gray(msg):
    channels = CHANNELS.get(msg.encoding)
    if channels is None:
        raise ValueError(f'Unsupported image encoding {msg.encoding}')
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    pixels = rows[:, : msg.width * channels].reshape(msg.height, msg.width, channels)
    if channels == 1:
        return pixels[:, :, 0]
    return cv2.cvtColor(pixels, GRAY_CONVERSIONS[msg.encoding])


def transform_to_matrix(transform):
    t = transform.translation
    q = transform.rotation
    return make_transform(quat_to_rot([q.x, q.y, q.z, q.w]), [t.x, t.y, t.z])


def fill_transform(msg, R, t):
    msg.translation.x, msg.translation.y, msg.translation.z = (float(v) for v in t)
    q = rot_to_quat(R)
    msg.rotation.x, msg.rotation.y, msg.rotation.z, msg.rotation.w = (float(v) for v in q)


class Latest:
    """The most recent value of a stream and when it arrived."""

    def __init__(self):
        self.stamp = None
        self.value = None

    def set(self, stamp, value):
        self.stamp = stamp
        self.value = value

    def fresh(self, now, max_age):
        return self.stamp is not None and abs(now - self.stamp) <= max_age


class GazeTracker(Node):
    def __init__(self):
        super().__init__('gaze_tracker')
        share = get_package_share_directory('pupil_labs_wrapper')
        p = self.declare_parameters(
            '',
            [
                ('base_frame', 'base_link'),
                ('board_config', os.path.join(share, 'config', 'wall_board.yaml')),
                ('min_tags', 2),
                ('user_id', 'default'),
                ('calibration_dir', os.path.expanduser('~/.ros/pupil_gaze')),
                ('calibration_duration', 30.0),
                ('scene_image_topic', 'pupil_labs/scene_img'),
                ('scene_camera_info_topic', 'pupil_labs/scene_camera_info'),
                ('glasses_imu_topic', 'pupil_labs/imu'),
                ('gaze_topic', 'pupil_labs/gaze'),
                ('zed_image_topic', '/zed/zed_node/left/image_rect_color'),
                ('zed_camera_info_topic', '/zed/zed_node/left/camera_info'),
                ('zed_imu_topic', '/zed/zed_node/imu/data'),
                ('odom_topic', '/odom'),
                ('max_sync_dt', 0.05),
                ('tag_rot_sigma', 0.02),
                ('tag_pos_sigma', 0.02),
                ('gravity_sigma', 0.05),
                ('use_heading_update', True),
                ('heading_sigma', 0.15),
                ('imu_to_camera_rpy', [0.0, 0.0, 0.0]),
                ('pivot_to_camera', [0.0, -0.08, 0.10]),
                ('floor_height', 0.0),
                ('max_gaze_range', 10.0),
                ('tf_rate', 50.0),
            ],
        )
        self.params = {param.name: param.value for param in p}
        self.params['calibration_dir'] = os.path.expanduser(self.params['calibration_dir'])
        self.base_frame = self.params['base_frame']
        self.scene_frame = 'pupil_scene'

        board = ArucoBoard.from_yaml(self.params['board_config'])
        self.glasses_detector = BoardDetector(board, min_tags=self.params['min_tags'])
        self.zed_detector = BoardDetector(board, min_tags=self.params['min_tags'])

        self.lock = threading.Lock()
        self.ekf = HeadPoseEKF(params=EkfParams())
        self.calibration = None
        self.R_ci_fallback = rpy_to_rot(*self.params['imu_to_camera_rpy'])
        self.ekf.set_calibration(self.R_ci_fallback, self.params['pivot_to_camera'])
        self.load_calibration()

        self.scene_info = None
        self.zed_info = None
        self.zed_board = Latest()  # T_base_board seen by the ZED
        self.zed_imu = Latest()  # (gyro_base, accel_base, R_world_zed @ R_base_zed.T)
        self.odom_rate = Latest()
        self.glasses_orientation = Latest()  # R_world_glassesimu
        self.imu_count = 0

        self.calibrating = False
        self.calibration_start = None
        self.calib_poses, self.calib_imu, self.calib_heading = [], [], []
        self.calib_chair_moved = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_rotations = {}

        self.pub_head_pose = self.create_publisher(PoseWithCovarianceStamped, '~/head_pose', 10)
        self.pub_gaze_point = self.create_publisher(PointStamped, '~/gaze_point', 10)
        self.pub_gaze_marker = self.create_publisher(Marker, '~/gaze_marker', 10)

        # Detection is slow, so each camera gets its own thread and the IMU is never starved
        imu_group = MutuallyExclusiveCallbackGroup()
        scene_group = MutuallyExclusiveCallbackGroup()
        zed_group = MutuallyExclusiveCallbackGroup()
        sensor_qos = qos_profile_sensor_data
        self.create_subscription(
            Image,
            self.params['scene_image_topic'],
            self.on_scene_image,
            1,
            callback_group=scene_group,
        )
        self.create_subscription(
            CameraInfo, self.params['scene_camera_info_topic'], self.on_scene_info, 1
        )
        self.create_subscription(
            Image,
            self.params['zed_image_topic'],
            self.on_zed_image,
            sensor_qos,
            callback_group=zed_group,
        )
        self.create_subscription(
            CameraInfo, self.params['zed_camera_info_topic'], self.on_zed_info, sensor_qos
        )
        self.create_subscription(
            Imu,
            self.params['glasses_imu_topic'],
            self.on_glasses_imu,
            50,
            callback_group=imu_group,
        )
        self.create_subscription(
            Imu,
            self.params['zed_imu_topic'],
            self.on_zed_imu,
            sensor_qos,
            callback_group=imu_group,
        )
        self.create_subscription(
            Odometry, self.params['odom_topic'], self.on_odom, 10, callback_group=imu_group
        )
        self.create_subscription(GazeData, self.params['gaze_topic'], self.on_gaze, 10)
        self.create_service(Trigger, '~/calibrate', self.on_calibrate)
        self.create_timer(1.0 / self.params['tf_rate'], self.on_timer)

    # ----- calibration ---------------------------------------------------------------------

    def load_calibration(self):
        calib = HeadCalibration.load(self.params['calibration_dir'], self.params['user_id'])
        if calib is None:
            user = self.params['user_id']
            self.get_logger().warn(
                f'No calibration for user "{user}". Park the chair facing '
                'the wall board and call ~/calibrate. Using defaults until then.'
            )
            return
        self.apply_calibration(calib)
        self.get_logger().info(f'Loaded calibration for user "{calib.user_id}"')

    def apply_calibration(self, calib):
        with self.lock:
            self.calibration = calib
            self.ekf.set_calibration(calib.R_ci, calib.offset)

    def on_calibrate(self, request, response):
        with self.lock:
            self.calibrating = True
            self.calibration_start = time.monotonic()
            self.calib_poses, self.calib_imu, self.calib_heading = [], [], []
            self.calib_chair_moved = False
        duration = self.params['calibration_duration']
        user = self.params['user_id']
        self.get_logger().info(
            f'Calibrating user "{user}" for {duration:.0f} s. Keep the chair '
            'still. Look straight at the board for 3 s, then slowly look left, right, up and '
            'down while keeping the board in view.'
        )
        response.success = True
        response.message = f'Calibration started for {duration:.0f} s'
        return response

    def finish_calibration(self):
        with self.lock:
            self.calibrating = False
            poses, imu, heading = self.calib_poses, self.calib_imu, self.calib_heading
            chair_moved = self.calib_chair_moved
        if chair_moved:
            self.get_logger().warn('The chair moved during calibration; moving samples dropped')
        try:
            calib = solve_calibration(
                self.params['user_id'], poses, imu, heading, R_ci_fallback=self.R_ci_fallback
            )
        except CalibrationError as e:
            self.get_logger().error(f'Calibration failed: {e}')
            return
        path = calib.save(self.params['calibration_dir'])
        self.apply_calibration(calib)
        stats = ', '.join(f'{k}={v:.3g}' for k, v in calib.stats.items())
        self.get_logger().info(
            f'Calibration saved to {path}. Neck pivot in {self.base_frame}: '
            f'{np.round(calib.pivot, 3).tolist()} m. {stats}'
        )

    # ----- cameras -------------------------------------------------------------------------

    def on_scene_info(self, msg):
        self.scene_info = (np.array(msg.k).reshape(3, 3), np.array(msg.d))

    def on_zed_info(self, msg):
        self.zed_info = (np.array(msg.k).reshape(3, 3), np.array(msg.d))

    def lookup(self, frame):
        """Return T_base_frame for a frame fixed to the chair, cached after the first lookup."""
        if frame not in self.static_rotations:
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, frame, Time())
            except Exception as e:
                self.get_logger().warn(
                    f'No TF from {self.base_frame} to {frame} yet: {e}', throttle_duration_sec=5.0
                )
                return None
            self.static_rotations[frame] = transform_to_matrix(tf.transform)
        return self.static_rotations[frame]

    def on_zed_image(self, msg):
        if self.zed_info is None:
            return
        T_base_zed = self.lookup(msg.header.frame_id)
        if T_base_zed is None:
            return
        result = self.zed_detector.estimate_pose(image_to_gray(msg), *self.zed_info)
        if result is None:
            return
        R, t, _, _ = result
        with self.lock:
            self.zed_board.set(stamp_seconds(msg.header.stamp), T_base_zed @ make_transform(R, t))

    def on_scene_image(self, msg):
        if self.scene_info is None:
            return
        self.scene_frame = msg.header.frame_id or self.scene_frame
        result = self.glasses_detector.estimate_pose(image_to_gray(msg), *self.scene_info)
        if result is None:
            return
        R, t, _, _ = result
        stamp = stamp_seconds(msg.header.stamp)
        with self.lock:
            if not self.zed_board.fresh(stamp, self.params['max_sync_dt']):
                return
            T_base_cam = self.zed_board.value @ invert_transform(make_transform(R, t))
            R_bc, p_bc = T_base_cam[:3, :3], T_base_cam[:3, 3]
            if self.calibrating:
                self.collect_calibration_pose(stamp, R_bc, p_bc)
            accepted = self.ekf.update_pose(
                stamp, R_bc, p_bc, self.params['tag_rot_sigma'], self.params['tag_pos_sigma']
            )
            if accepted:
                self.refine_world_offset(stamp, R_bc)

    def collect_calibration_pose(self, stamp, R_bc, p_bc):
        if self.zed_imu.value is not None and np.linalg.norm(self.zed_imu.value[0]) > 0.05:
            self.calib_chair_moved = True
            return
        self.calib_poses.append((stamp, R_bc, p_bc))
        if self.glasses_orientation.fresh(stamp, 0.05) and self.zed_imu.fresh(stamp, 0.05):
            self.calib_heading.append(
                (R_bc, self.glasses_orientation.value, self.zed_imu.value[2])
            )

    def refine_world_offset(self, stamp, R_bc, rate=0.02):
        # The two IMUs' headings drift apart slowly; re-learn their offset at each board sighting
        calib = self.calibration
        if calib is None or calib.R_world_offset is None:
            return
        if not (self.glasses_orientation.fresh(stamp, 0.05) and self.zed_imu.fresh(stamp, 0.05)):
            return
        R_new = self.zed_imu.value[2] @ R_bc @ calib.R_ci @ self.glasses_orientation.value.T
        error = so3_log(calib.R_world_offset.T @ R_new)
        calib.R_world_offset = calib.R_world_offset @ so3_exp(rate * error)

    # ----- IMUs ----------------------------------------------------------------------------

    def on_zed_imu(self, msg):
        T = self.lookup(msg.header.frame_id)
        if T is None:
            return
        R_bz = T[:3, :3]
        w, a, q = msg.angular_velocity, msg.linear_acceleration, msg.orientation
        R_wz = quat_to_rot([q.x, q.y, q.z, q.w])
        with self.lock:
            self.zed_imu.set(
                stamp_seconds(msg.header.stamp),
                (R_bz @ [w.x, w.y, w.z], R_bz @ [a.x, a.y, a.z], R_wz @ R_bz.T),
            )

    def on_odom(self, msg):
        with self.lock:
            self.odom_rate.set(
                stamp_seconds(msg.header.stamp), np.array([0.0, 0.0, msg.twist.twist.angular.z])
            )

    def on_glasses_imu(self, msg):
        t = stamp_seconds(msg.header.stamp)
        w, a, q = msg.angular_velocity, msg.linear_acceleration, msg.orientation
        gyro = np.array([w.x, w.y, w.z])
        accel = np.array([a.x, a.y, a.z])
        with self.lock:
            self.imu_count += 1
            self.glasses_orientation.set(t, quat_to_rot([q.x, q.y, q.z, q.w]))
            if self.calibrating:
                self.calib_imu.append((t, gyro))

            zed_fresh = self.zed_imu.fresh(t, 0.2)
            if zed_fresh:
                chair_rate = self.zed_imu.value[0]
            elif self.odom_rate.fresh(t, 0.2):
                chair_rate = self.odom_rate.value
            else:
                chair_rate = None
            self.ekf.predict(t, gyro, chair_rate)

            # Without the ZED, assume the chair is level and not accelerating
            chair_accel = self.zed_imu.value[1] if zed_fresh else [0, 0, STANDARD_GRAVITY]
            self.ekf.update_gravity(accel, chair_accel, self.params['gravity_sigma'])

            calib = self.calibration
            if (
                self.params['use_heading_update']
                and zed_fresh
                and calib is not None
                and calib.R_world_offset is not None
                and self.imu_count % 4 == 0
            ):
                R_bc = (
                    self.zed_imu.value[2].T
                    @ calib.R_world_offset
                    @ self.glasses_orientation.value
                    @ calib.R_ci.T
                )
                self.ekf.update_rotation(t, R_bc, self.params['heading_sigma'])

    # ----- outputs -------------------------------------------------------------------------

    def on_timer(self):
        if self.calibrating and (
            time.monotonic() - self.calibration_start > self.params['calibration_duration']
        ):
            self.finish_calibration()
        with self.lock:
            if not self.ekf.initialized:
                return
            R, p = self.ekf.R.copy(), self.ekf.position()
            cov = self.ekf.pose_covariance()
            R_ci = self.ekf.R_ci.copy()
        now = self.get_clock().now().to_msg()

        head = TransformStamped()
        head.header.stamp = now
        head.header.frame_id = self.base_frame
        head.child_frame_id = self.scene_frame
        fill_transform(head.transform, R, p)
        imu = TransformStamped()
        imu.header.stamp = now
        imu.header.frame_id = self.scene_frame
        imu.child_frame_id = 'pupil_imu'
        fill_transform(imu.transform, R_ci, np.zeros(3))
        self.tf_broadcaster.sendTransform([head, imu])

        pose = PoseWithCovarianceStamped()
        pose.header = head.header
        pose.pose.pose.position.x, pose.pose.pose.position.y, pose.pose.pose.position.z = (
            float(v) for v in p
        )
        pose.pose.pose.orientation = head.transform.rotation
        pose.pose.covariance = cov.flatten().tolist()
        self.pub_head_pose.publish(pose)

    def on_gaze(self, msg):
        if not msg.worn or self.scene_info is None:
            return
        with self.lock:
            if not self.ekf.initialized:
                return
            R, origin = self.ekf.R.copy(), self.ekf.position()
        ray_cam = pixel_to_ray(msg.x, msg.y, *self.scene_info)
        ray_base = R @ ray_cam
        now = self.get_clock().now().to_msg()

        gaze_tf = TransformStamped()
        gaze_tf.header.stamp = now
        gaze_tf.header.frame_id = self.scene_frame
        gaze_tf.child_frame_id = 'pupil_gaze'
        fill_transform(gaze_tf.transform, rotation_x_to(ray_cam), np.zeros(3))
        self.tf_broadcaster.sendTransform(gaze_tf)

        hit = intersect_plane(
            origin,
            ray_base,
            np.array([0.0, 0.0, 1.0]),
            self.params['floor_height'],
            self.params['max_gaze_range'],
        )
        if hit is not None:
            point = PointStamped()
            point.header.stamp = now
            point.header.frame_id = self.base_frame
            point.point.x, point.point.y, point.point.z = (float(v) for v in hit)
            self.pub_gaze_point.publish(point)

        end = hit if hit is not None else origin + 2.0 * ray_base
        marker = Marker()
        marker.header.stamp = now
        marker.header.frame_id = self.base_frame
        marker.ns = 'gaze'
        marker.type = Marker.ARROW
        marker.scale.x, marker.scale.y, marker.scale.z = 0.01, 0.03, 0.05
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.1, 0.8, 0.3, 0.9
        for v in (origin, end):
            point = PointStamped().point
            point.x, point.y, point.z = (float(x) for x in v)
            marker.points.append(point)
        self.pub_gaze_marker.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = GazeTracker()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
