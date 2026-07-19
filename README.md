# 2DLIW-SLAM for ROS 2 Humble (`lvio_2d`)

This package is a ROS 2 Humble port of [LittleDang/2DLIW-SLAM](https://github.com/LittleDang/2DLIW-SLAM), a tightly coupled 2D LiDAR, IMU, and wheel-odometry SLAM system with optional camera support. The algorithmic source is preserved from upstream; this port changes the middleware, configuration, build, launch, and visualization layers. The package is distributed under the Apache-2.0 license. The placeholder maintainer in `package.xml` must be replaced by whoever adopts the package.

## What changed from ROS 1 to ROS 2

- Catkin was replaced by `ament_cmake`, C++17 targets, and scoped target dependencies.
- ROS 1 node handles, publishers, subscribers, messages, logging, time, TF, and image transport were migrated to ROS 2 APIs.
- Flat upstream YAML is loaded directly through yaml-cpp from the declared `config_file` ROS parameter, with required-key, type, and fixed-length validation.
- XML launch files became Python launch files. RViz is opt-in and uses an RViz2 configuration.
- Backend, dispatcher, and visualization workers are stopped and joined during shutdown.

## Dependencies

Install ROS 2 Humble and the package dependencies: `rclcpp`, `sensor_msgs`, `nav_msgs`, `geometry_msgs`, `visualization_msgs`, `std_msgs`, `builtin_interfaces`, `cv_bridge`, `image_transport`, `tf2_ros`, `tf2_geometry_msgs`, `launch`, `launch_ros`, `ament_index_python`, and `rviz2`. System dependencies are Eigen3, OpenCV 4 or newer, Ceres 2 or newer, yaml-cpp, and pthreads.

From the workspace root, install declared dependencies with rosdep:

```bash
source /opt/ros/${ROS_DISTRO}/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

## Build

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws
source /opt/ros/${ROS_DISTRO}/setup.bash
colcon build --packages-select lvio_2d
source install/setup.bash
```

## Run

The default launch uses `config/params.yaml` and does not start RViz:

```bash
ros2 launch lvio_2d lvio_2d.launch.py
```

Available data-profile launches are:

```bash
ros2 launch lvio_2d lvio_2d_office.launch.py
ros2 launch lvio_2d lvio_2d_cafe.launch.py
ros2 launch lvio_2d lvio_2d_corridor.launch.py
```

Enable RViz2 with `rviz:=true`, or choose a YAML file explicitly:

```bash
ros2 launch lvio_2d lvio_2d.launch.py rviz:=true
ros2 launch lvio_2d lvio_2d.launch.py config_file:=$(ros2 pkg prefix --share lvio_2d)/config/office.yaml
```

The topics in YAML are inputs to the algorithm, not individually declared ROS parameters. When running the executable directly, override them with ROS 2 remapping syntax, for example:

```bash
ros2 run lvio_2d lvio_2d_node --ros-args \
  -p config_file:=$(ros2 pkg prefix --share lvio_2d)/config/params.yaml \
  -r /scan:=/your_scan -r /odom:=/your_odom
```

## Parameters and configuration

| Location | Key(s) | Meaning / required shape |
|---|---|---|
| ROS parameter | `config_file` | Required path to a flat upstream-style YAML configuration. |
| YAML topics | `laser_topic`, `wheel_odom_topic`, `imu_topic`, `camera_topic` | Input topic names; remap at runtime when needed. |
| YAML sensors | `enable_camera`, `enable_laser`, `enable_camera_vis`, `enable_laser_vis` | Sensor and visualization switches. Camera and laser cannot both be disabled. |
| YAML extrinsics | `T_imu_to_wheel`, `T_imu_to_camera`, `T_imu_to_laser` | Row-major 4×4 transforms, exactly 16 numbers each. |
| YAML camera | `camera_K`, `camera_sigma`, `max_camera_reproject_error`, `max_camera_feature_dis`, `max_feature_num`, `feature_min_dis`, `FPS` | Intrinsics are exactly 9 numbers; sigma is exactly 2. |
| YAML IMU/wheel | `g`, `imu_noise_acc_sigma`, `imu_bias_acc_sigma`, `imu_noise_gyro_sigma`, `imu_bias_gyro_sigma`, `wheel_sigma` | Each noise/sigma vector is exactly 3 numbers. |
| YAML manifold/window | `manifold_p_sigma`, `manifold_q_sigma`, `slide_window_size`, `p_motion_threshold`, `q_motion_threshold` | Solver manifold and initialization/window controls. |
| YAML laser | `w_laser_each_scan`, `h_laser_each_scan`, `laser_resolution`, `line_continuous_threshold`, `line_max_tolerance_angle`, `line_min_len`, `line_max_dis`, `line_to_line_sigma` | Scan grid and extracted-line controls. |
| YAML keyframes | `key_frame_p_motion_threshold`, `key_frame_q_motion_threshold` | Keyframe motion thresholds. |
| YAML loop/backend | `a_res`, `d_res`, `submap_count`, `laser_loop_min_match_threshold`, `loop_detect_min_interval`, `verify_loop_rate`, `loop_max_dis`, `loop_edge_k`, `loop_max_tf_p`, `loop_max_tf_q`, `use_ground_p_factor`, `use_ground_q_factor` | Loop detection and backend controls. |
| YAML loop noise | `loop_sigma_p`, `loop_sigma_q` | Exactly 3 numbers each. |
| YAML frontend | `ref_motion_filter_p`, `ref_motion_filter_q`, `ref_n_accumulation`, `fast_mode` | Reference submap accumulation and filtering. |
| YAML output | `output_tum`, `output_dir` | Optional TUM-format output switch and directory. |

All listed keys are required. Missing files, missing keys, invalid scalar types, and incorrect sequence lengths cause a fatal diagnostic and a nonzero process exit.

The sample `config/*.yaml` files are copied unchanged from upstream. Some contain disabled host-specific output paths such as `/home/ubuntu/...` for `output_tum`; edit `output_dir` before enabling those outputs.

## Dataset note

Upstream demonstrates the system with the OpenLORIS-Scene datasets. Dataset acquisition and bag playback are outside this package. OpenLORIS publishes IMU components on separate topics in some recordings; use the OpenLORIS `merge_imu_topics.py` tool before feeding such data to this node, as noted by upstream.
