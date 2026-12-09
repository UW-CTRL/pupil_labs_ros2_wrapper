# The Pupil Labs wrapper for ROS2

## Dependencies
You will want to make sure that you have the most recent version of ros2 but any version should work. Additionally you will want make sure you install the pupil_labs_realtimeapi.

### Follow the steps on these pages 
[ROS2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html)

[Pupil Labs API](https://docs.pupil-labs.com/neon/real-time-api/tutorials/)
## The Wrapper
In order to run this wrapper you must clone the directory into your ros2 workspace and then build the workspace. 

```git clone https://github.com/UW-CTRL/pupil_labs_ros2_wrapper.git```

```colcon build```

## The Setup 
Now in order to get the wrapper up and running, you must create a python virtual enviornment and then enter it:

```python -m venv /path/to/virtual/environment```

```source path/to/virtual/environment/bin/activate```

then you must export the path to your pupil labs api:

```export PYTHONPATH=$VIRTUAL_ENV/lib/python3.12/site-packages:$PYTHONPATH```
## Done 

Now you can build one more time and then run the wrapper and see the published messages for the eye_img, scene_img, and gaze:

```colcon build```

```ros2 run pupil_labs_wrapper wrapper```



## Gaze in the wheelchair frame

The `gaze_tracker` node tracks the wearer's head relative to the wheelchair and publishes
where they are looking in `base_link`. A board of ArUco tags on a wall is seen by both the
ZED on the chair and the glasses' scene camera, which ties the head to the chair. Between
sightings, an EKF follows the head with the glasses' gyro minus the chair's own rotation
(from the ZED IMU, or `/odom` if the ZED IMU is missing), and corrects roll and pitch with
gravity.

The wrapper now also publishes `pupil_labs/imu` (`sensor_msgs/Imu`, frame `pupil_imu`) and
`pupil_labs/scene_camera_info`, which the tracker needs.

### One-time setup

1. Print the board: `ros2 run pupil_labs_wrapper make_wall_board config/wall_board.yaml board.png --dpi 300`.
   Print without scaling, measure one tag, and make `tag_size` in `config/wall_board.yaml`
   match. Mount it flat on a wall at about seated eye height.
2. Measure where the ZED sits on the chair (`base_link` to `zed_camera_link`) and pass it to
   the launch file (`zed_x:=... zed_yaw:=...`). The defaults are zeros, which is wrong for
   any real chair. If the ZED wrapper publishes its own odometry TF to `zed_camera_link`,
   turn that off (`pos_tracking.publish_tf:=false`) so the frame has one parent.

### Run

```
ros2 run pupil_labs_wrapper wrapper
ros2 launch pupil_labs_wrapper gaze_tracker.launch.py user_id:=p01 zed_x:=... zed_z:=...
```

Run `gaze_tracker` without the realtime API's virtualenv on `PYTHONPATH`. That venv brings
NumPy 2, which breaks the system OpenCV the tracker uses for ArUco.

### Calibrate each user

Park the chair 1.5 to 3 m from the board, facing it, then:

```
ros2 service call /gaze_tracker/calibrate std_srvs/srv/Trigger
```

For 30 s the user looks straight at the board for 3 s, then slowly looks left, right, up and
down while keeping the board in view. The node fits the user's neck pivot (which captures
their height and seating position) and how the IMU sits in the glasses, and saves it to
`~/.ros/pupil_gaze/<user_id>.yaml`. It is loaded automatically next time with the same
`user_id`.

### Outputs

| Output | Type | Notes |
| --- | --- | --- |
| TF `base_link` → `pupil_scene` | head pose | scene camera, optical frame |
| TF `pupil_scene` → `pupil_gaze` | gaze ray | x axis points along the gaze |
| TF `pupil_scene` → `pupil_imu` | IMU mounting | from calibration |
| `/gaze_tracker/head_pose` | `PoseWithCovarianceStamped` | in `base_link` |
| `/gaze_tracker/gaze_point` | `PointStamped` | where the gaze hits the floor, within `max_gaze_range` |
| `/gaze_tracker/gaze_marker` | `Marker` | arrow for rviz |

Nothing is published until the board has been seen once by both cameras.

### Tests

The filter, calibration, projection and board code are plain NumPy/OpenCV and are tested on
simulated head motion: `python3 -m pytest pupil_labs_wrapper/test`.
