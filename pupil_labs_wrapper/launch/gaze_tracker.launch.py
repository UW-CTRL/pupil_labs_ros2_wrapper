# Launch the gaze tracker and, optionally, the ZED's mounting on the chair.
#
# ros2 launch pupil_labs_wrapper gaze_tracker.launch.py user_id:=p01
#
# The ZED mount is base_link -> zed_camera_link. The values below are placeholders:
# measure the ZED on your chair and pass them as zed_x:=... etc, or set
# publish_zed_mount:=false if something else already publishes that transform.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MOUNT_ARGS = {
    'zed_x': '0.0',
    'zed_y': '0.0',
    'zed_z': '0.0',
    'zed_roll': '0.0',
    'zed_pitch': '0.0',
    'zed_yaw': '0.0',
}


def generate_launch_description():
    share = get_package_share_directory('pupil_labs_wrapper')
    args = [
        DeclareLaunchArgument('user_id', default_value='default'),
        DeclareLaunchArgument(
            'board_config', default_value=os.path.join(share, 'config', 'wall_board.yaml')
        ),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(share, 'config', 'gaze_tracker.yaml')
        ),
        DeclareLaunchArgument('publish_zed_mount', default_value='true'),
        DeclareLaunchArgument('zed_frame', default_value='zed_camera_link'),
    ] + [DeclareLaunchArgument(name, default_value=value) for name, value in MOUNT_ARGS.items()]

    zed_mount = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='zed_mount_tf',
        arguments=[
            '--x',
            LaunchConfiguration('zed_x'),
            '--y',
            LaunchConfiguration('zed_y'),
            '--z',
            LaunchConfiguration('zed_z'),
            '--roll',
            LaunchConfiguration('zed_roll'),
            '--pitch',
            LaunchConfiguration('zed_pitch'),
            '--yaw',
            LaunchConfiguration('zed_yaw'),
            '--frame-id',
            'base_link',
            '--child-frame-id',
            LaunchConfiguration('zed_frame'),
        ],
        condition=IfCondition(LaunchConfiguration('publish_zed_mount')),
    )
    tracker = Node(
        package='pupil_labs_wrapper',
        executable='gaze_tracker',
        name='gaze_tracker',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'user_id': LaunchConfiguration('user_id'),
                'board_config': LaunchConfiguration('board_config'),
            },
        ],
    )
    return LaunchDescription(args + [zed_mount, tracker])
